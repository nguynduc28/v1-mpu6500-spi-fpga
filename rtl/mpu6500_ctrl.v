//------------------------------------------------------------------------------
// Module: mpu6500_ctrl
// Description: MPU-6500 initialization and periodic 14-byte burst reader over
//              SPI Mode 0. Outputs signed 16-bit accel/temp/gyro and WHO_AM_I.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module mpu6500_ctrl #(
    parameter integer CLK_DIV            = 50,
    parameter integer STARTUP_DELAY_CLKS = 10_000_000, // 100 ms @ 100 MHz
    parameter integer RESET_DELAY_CLKS   = 10_000_000, // 100 ms @ 100 MHz
    parameter integer SAMPLE_PERIOD_CLKS = 1_000_000   // 10 ms = 100 Hz @ 100 MHz
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        reinit,
    output reg  [7:0]  who_am_i,
    output reg         who_am_i_ok,
    output reg         init_done,
    output reg         spi_err,
    output reg signed [15:0] accel_x,
    output reg signed [15:0] accel_y,
    output reg signed [15:0] accel_z,
    output reg signed [15:0] temp_raw,
    output reg signed [15:0] gyro_x,
    output reg signed [15:0] gyro_y,
    output reg signed [15:0] gyro_z,
    output reg         data_valid,
    output wire        spi_sclk,
    output wire        spi_mosi,
    input  wire        spi_miso,
    output wire        spi_cs_n
);

    localparam [3:0] ST_STARTUP_WAIT  = 4'd0,
                     ST_INIT_ADDR     = 4'd1,
                     ST_INIT_ADDR_W   = 4'd2,
                     ST_INIT_DATA     = 4'd3,
                     ST_INIT_DATA_W   = 4'd4,
                     ST_INIT_POSTWAIT = 4'd5,
                     ST_IDLE          = 4'd6,
                     ST_BURST_ADDR    = 4'd7,
                     ST_BURST_ADDR_W  = 4'd8,
                     ST_BURST_DATA    = 4'd9,
                     ST_BURST_DATA_W  = 4'd10,
                     ST_BURST_WAIT_CS = 4'd11;

    reg [3:0]  state;
    reg [3:0]  init_step;
    reg [3:0]  byte_idx;
    reg [31:0] wait_cnt;
    reg [31:0] sample_cnt;
    reg [7:0]  rx_buf [0:13];

    reg        spi_start;
    reg        spi_cs_hold;
    reg [7:0]  spi_tx_data;
    wire [7:0] spi_rx_data;
    wire       spi_rx_valid;
    wire       spi_busy;

    reg [7:0]  cfg_addr;
    reg [7:0]  cfg_val;
    reg        cfg_is_read;
    reg [31:0] cfg_post_wait;

    spi_master #(
        .CLK_DIV(CLK_DIV),
        .CPOL(1'b0),
        .CPHA(1'b0)
    ) u_spi_master (
        .clk      (clk),
        .rst_n    (rst_n),
        .start    (spi_start),
        .cs_hold  (spi_cs_hold),
        .tx_data  (spi_tx_data),
        .rx_data  (spi_rx_data),
        .rx_valid (spi_rx_valid),
        .busy     (spi_busy),
        .spi_sclk (spi_sclk),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_miso),
        .spi_cs_n (spi_cs_n)
    );

    // Initialization sequence ROM
    always @(*) begin
        cfg_addr      = 8'h00;
        cfg_val       = 8'h00;
        cfg_is_read   = 1'b0;
        cfg_post_wait = 32'd0;
        case (init_step)
            4'd0: begin // PWR_MGMT_1 = 0x80 (Device Reset)
                cfg_addr      = 8'h6B;
                cfg_val       = 8'h80;
                cfg_post_wait = RESET_DELAY_CLKS;
            end
            4'd1: begin // SIGNAL_PATH_RESET = 0x07
                cfg_addr      = 8'h68;
                cfg_val       = 8'h07;
                cfg_post_wait = RESET_DELAY_CLKS;
            end
            4'd2: begin // PWR_MGMT_1 = 0x01 (Auto clock, wake up)
                cfg_addr      = 8'h6B;
                cfg_val       = 8'h01;
                cfg_post_wait = 32'd100;
            end
            4'd3: begin // USER_CTRL = 0x10 (I2C_IF_DIS = 1)
                cfg_addr      = 8'h6A;
                cfg_val       = 8'h10;
                cfg_post_wait = 32'd100;
            end
            4'd4: begin // CONFIG = 0x03 (DLPF 41 Hz)
                cfg_addr      = 8'h1A;
                cfg_val       = 8'h03;
                cfg_post_wait = 32'd100;
            end
            4'd5: begin // SMPLRT_DIV = 0x09 (100 Hz)
                cfg_addr      = 8'h19;
                cfg_val       = 8'h09;
                cfg_post_wait = 32'd100;
            end
            4'd6: begin // GYRO_CONFIG = 0x00 (+/-250 dps)
                cfg_addr      = 8'h1B;
                cfg_val       = 8'h00;
                cfg_post_wait = 32'd100;
            end
            4'd7: begin // ACCEL_CONFIG = 0x00 (+/-2g)
                cfg_addr      = 8'h1C;
                cfg_val       = 8'h00;
                cfg_post_wait = 32'd100;
            end
            4'd8: begin // Read WHO_AM_I (0x75 | 0x80 = 0xF5)
                cfg_addr      = 8'hF5;
                cfg_val       = 8'h00;
                cfg_is_read   = 1'b1;
                cfg_post_wait = 32'd100;
            end
            default: begin
                cfg_addr      = 8'hF5;
                cfg_val       = 8'h00;
                cfg_is_read   = 1'b1;
                cfg_post_wait = 32'd100;
            end
        endcase
    end

    integer k;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_STARTUP_WAIT;
            init_step   <= 4'd0;
            byte_idx    <= 4'd0;
            wait_cnt    <= 32'd0;
            sample_cnt  <= 32'd0;
            who_am_i    <= 8'h00;
            who_am_i_ok <= 1'b0;
            init_done   <= 1'b0;
            spi_err     <= 1'b0;
            accel_x     <= 16'sd0;
            accel_y     <= 16'sd0;
            accel_z     <= 16'sd0;
            temp_raw    <= 16'sd0;
            gyro_x      <= 16'sd0;
            gyro_y      <= 16'sd0;
            gyro_z      <= 16'sd0;
            data_valid  <= 1'b0;
            spi_start   <= 1'b0;
            spi_cs_hold <= 1'b0;
            spi_tx_data <= 8'h00;
            for (k = 0; k < 14; k = k + 1) begin
                rx_buf[k] <= 8'h00;
            end
        end else begin
            spi_start  <= 1'b0;
            data_valid <= 1'b0;

            // Periodic sample timer runs once init is complete
            if (init_done) begin
                if (sample_cnt >= SAMPLE_PERIOD_CLKS - 1) begin
                    sample_cnt <= 32'd0;
                end else begin
                    sample_cnt <= sample_cnt + 32'd1;
                end
            end else begin
                sample_cnt <= 32'd0;
            end

            case (state)
                ST_STARTUP_WAIT: begin
                    spi_cs_hold <= 1'b0;
                    if (wait_cnt >= STARTUP_DELAY_CLKS - 1) begin
                        wait_cnt  <= 32'd0;
                        init_step <= 4'd0;
                        state     <= ST_INIT_ADDR;
                    end else begin
                        wait_cnt <= wait_cnt + 32'd1;
                    end
                end

                ST_INIT_ADDR: begin
                    if (!spi_busy) begin
                        spi_tx_data <= cfg_addr;
                        spi_cs_hold <= 1'b1;
                        spi_start   <= 1'b1;
                        state       <= ST_INIT_ADDR_W;
                    end
                end

                ST_INIT_ADDR_W: begin
                    if (spi_rx_valid) begin
                        state <= ST_INIT_DATA;
                    end
                end

                ST_INIT_DATA: begin
                    spi_tx_data <= cfg_val;
                    spi_cs_hold <= 1'b0; // Release CS after second byte
                    spi_start   <= 1'b1;
                    state       <= ST_INIT_DATA_W;
                end

                ST_INIT_DATA_W: begin
                    if (spi_rx_valid) begin
                        if (cfg_is_read) begin
                            who_am_i    <= spi_rx_data;
                            who_am_i_ok <= (spi_rx_data == 8'h70) ||
                                           (spi_rx_data == 8'h71) ||
                                           (spi_rx_data == 8'h73);
                            spi_err     <= (spi_rx_data == 8'h00) ||
                                           (spi_rx_data == 8'hFF);
                        end
                        wait_cnt <= 32'd0;
                        state    <= ST_INIT_POSTWAIT;
                    end
                end

                ST_INIT_POSTWAIT: begin
                    if (!spi_busy) begin
                        if (wait_cnt >= cfg_post_wait) begin
                            wait_cnt <= 32'd0;
                            if (init_step == 4'd8) begin
                                init_done  <= 1'b1;
                                sample_cnt <= SAMPLE_PERIOD_CLKS - 1; // Trigger first read immediately
                                state      <= ST_IDLE;
                            end else begin
                                init_step <= init_step + 4'd1;
                                state     <= ST_INIT_ADDR;
                            end
                        end else begin
                            wait_cnt <= wait_cnt + 32'd1;
                        end
                    end
                end

                ST_IDLE: begin
                    spi_cs_hold <= 1'b0;
                    if (reinit) begin
                        init_done <= 1'b0;
                        wait_cnt  <= 32'd0;
                        init_step <= 4'd0;
                        state     <= ST_STARTUP_WAIT;
                    end else if ((sample_cnt >= SAMPLE_PERIOD_CLKS - 1) && !spi_busy) begin
                        state <= ST_BURST_ADDR;
                    end
                end

                ST_BURST_ADDR: begin
                    if (!spi_busy) begin
                        spi_tx_data <= 8'hBB; // ACCEL_XOUT_H (0x3B) | READ (0x80)
                        spi_cs_hold <= 1'b1;
                        spi_start   <= 1'b1;
                        byte_idx    <= 4'd0;
                        state       <= ST_BURST_ADDR_W;
                    end
                end

                ST_BURST_ADDR_W: begin
                    if (spi_rx_valid) begin
                        state <= ST_BURST_DATA;
                    end
                end

                ST_BURST_DATA: begin
                    spi_tx_data <= 8'h00;
                    spi_cs_hold <= (byte_idx < 4'd13) ? 1'b1 : 1'b0;
                    spi_start   <= 1'b1;
                    state       <= ST_BURST_DATA_W;
                end

                ST_BURST_DATA_W: begin
                    if (spi_rx_valid) begin
                        rx_buf[byte_idx] <= spi_rx_data;
                        if (byte_idx == 4'd13) begin
                            // Assemble 14 bytes (rx_buf[0..12] + current spi_rx_data)
                            accel_x    <= $signed({rx_buf[0],  rx_buf[1]});
                            accel_y    <= $signed({rx_buf[2],  rx_buf[3]});
                            accel_z    <= $signed({rx_buf[4],  rx_buf[5]});
                            temp_raw   <= $signed({rx_buf[6],  rx_buf[7]});
                            gyro_x     <= $signed({rx_buf[8],  rx_buf[9]});
                            gyro_y     <= $signed({rx_buf[10], rx_buf[11]});
                            gyro_z     <= $signed({rx_buf[12], spi_rx_data});
                            data_valid <= 1'b1;
                            state      <= ST_BURST_WAIT_CS;
                        end else begin
                            byte_idx <= byte_idx + 4'd1;
                            state    <= ST_BURST_DATA;
                        end
                    end
                end

                ST_BURST_WAIT_CS: begin
                    if (!spi_busy) begin
                        state <= ST_IDLE;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
