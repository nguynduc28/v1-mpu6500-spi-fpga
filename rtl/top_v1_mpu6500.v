//------------------------------------------------------------------------------
// Module: top_v1_mpu6500
// Description: Top-level design for Topic V1 (IP SPI Master + MPU-6500 +
//              CORDIC/Complementary Filter tilt estimator + UART + ILA/VIO)
//              targeting Digilent Arty A7-35T (100 MHz system clock).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module top_v1_mpu6500 #(
    parameter integer CLK_DIV            = 50,
    parameter integer STARTUP_DELAY_CLKS = 10_000_000,
    parameter integer RESET_DELAY_CLKS   = 10_000_000,
    parameter integer SAMPLE_PERIOD_CLKS = 1_000_000,
    parameter integer BAUD_DIV           = 868,
    parameter integer REPORT_DIV         = 10,
    parameter integer CAL_EN             = 1,
    parameter integer CAL_SHIFT          = 8
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire [3:0]  sw,
    input  wire [0:0]  btn,
    output wire [3:0]  led,
    output wire [11:0] rgb_led,
    output wire        uart_tx,
    output wire       spi_sclk,
    output wire       spi_mosi,
    input  wire       spi_miso,
    output wire       spi_cs_n
);

    // 2-FF Reset Synchronizer
    reg rst_sync1, rst_sync2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_sync1 <= 1'b0;
            rst_sync2 <= 1'b0;
        end else begin
            rst_sync1 <= 1'b1;
            rst_sync2 <= rst_sync1;
        end
    end

    // Synchronize switches and button
    reg [3:0] sw_s1, sw_s2;
    reg       btn_s1, btn_s2, btn_prev;
    always @(posedge clk or negedge rst_sync2) begin
        if (!rst_sync2) begin
            sw_s1    <= 4'd0;
            sw_s2    <= 4'd0;
            btn_s1   <= 1'b0;
            btn_s2   <= 1'b0;
            btn_prev <= 1'b0;
        end else begin
            sw_s1    <= sw;
            sw_s2    <= sw_s1;
            btn_s1   <= btn[0];
            btn_s2   <= btn_s1;
            btn_prev <= btn_s2;
        end
    end
    wire btn_rise = btn_s2 & ~btn_prev;

    // Control signals (VIO overrides when sw_s2[2] == 1)
    wire       vio_reinit;
    wire       vio_filter_en;
    wire [1:0] vio_alpha_sel;
    wire       vio_soft_rst_n;

`ifndef SIMULATION
    wire eff_rst_n     = rst_sync2 & (sw_s2[2] ? vio_soft_rst_n : 1'b1);
    wire eff_reinit    = btn_rise | (sw_s2[2] & vio_reinit);
    wire eff_filter_en = sw_s2[2] ? vio_filter_en : ~sw_s2[0]; // sw[0]=0 => filter ON (default)
    wire [1:0] eff_alpha_sel = sw_s2[2] ? vio_alpha_sel : {1'b0, sw_s2[1]} + 2'b01; // 01 (31/32) or 10 (63/64)
`else
    assign vio_reinit     = 1'b0;
    assign vio_filter_en  = 1'b1;
    assign vio_alpha_sel  = 2'b01;
    assign vio_soft_rst_n = 1'b1;
    wire eff_rst_n     = rst_sync2;
    wire eff_reinit    = btn_rise;
    wire eff_filter_en = ~sw_s2[0];
    wire [1:0] eff_alpha_sel = sw_s2[1] ? 2'b10 : 2'b01;
`endif

    // MPU-6500 SPI Controller signals
    wire [7:0]         who_am_i;
    wire               who_am_i_ok;
    wire               init_done;
    wire               spi_err;
    wire signed [15:0] accel_x, accel_y, accel_z, temp_raw;
    wire signed [15:0] gyro_x, gyro_y, gyro_z;
    wire               data_valid;

    mpu6500_ctrl #(
        .CLK_DIV            (CLK_DIV),
        .STARTUP_DELAY_CLKS (STARTUP_DELAY_CLKS),
        .RESET_DELAY_CLKS   (RESET_DELAY_CLKS),
        .SAMPLE_PERIOD_CLKS (SAMPLE_PERIOD_CLKS)
    ) u_mpu6500_ctrl (
        .clk         (clk),
        .rst_n       (eff_rst_n),
        .reinit      (eff_reinit),
        .who_am_i    (who_am_i),
        .who_am_i_ok (who_am_i_ok),
        .init_done   (init_done),
        .spi_err     (spi_err),
        .accel_x     (accel_x),
        .accel_y     (accel_y),
        .accel_z     (accel_z),
        .temp_raw    (temp_raw),
        .gyro_x      (gyro_x),
        .gyro_y      (gyro_y),
        .gyro_z      (gyro_z),
        .data_valid  (data_valid),
        .spi_sclk    (spi_sclk),
        .spi_mosi    (spi_mosi),
        .spi_miso    (spi_miso),
        .spi_cs_n    (spi_cs_n)
    );

    // Tilt Estimator signals
    wire signed [15:0] roll_q9_7, pitch_q9_7;
    wire signed [15:0] roll_acc_q9_7, pitch_acc_q9_7;
    wire               cal_done;
    wire               angle_valid;

    tilt_estimator #(
        .CAL_EN         (CAL_EN),
        .CAL_SHIFT      (CAL_SHIFT)
    ) u_tilt_estimator (
        .clk            (clk),
        .rst_n          (eff_rst_n),
        .cal_restart    (eff_reinit),
        .data_valid     (data_valid),
        .accel_x        (accel_x),
        .accel_y        (accel_y),
        .accel_z        (accel_z),
        .gyro_x         (gyro_x),
        .gyro_y         (gyro_y),
        .filter_en      (eff_filter_en),
        .alpha_sel      (eff_alpha_sel),
        .roll_q9_7      (roll_q9_7),
        .pitch_q9_7     (pitch_q9_7),
        .roll_acc_q9_7  (roll_acc_q9_7),
        .pitch_acc_q9_7 (pitch_acc_q9_7),
        .cal_done       (cal_done),
        .angle_valid    (angle_valid)
    );

    // UART Telemetry
    wire uart_busy;
    uart_telemetry #(
        .BAUD_DIV   (BAUD_DIV),
        .REPORT_DIV (REPORT_DIV)
    ) u_uart_telemetry (
        .clk            (clk),
        .rst_n          (eff_rst_n),
        .angle_valid    (angle_valid),
        .who_am_i       (who_am_i),
        .roll_acc_q9_7  (roll_acc_q9_7),
        .roll_q9_7      (roll_q9_7),
        .pitch_acc_q9_7 (pitch_acc_q9_7),
        .pitch_q9_7     (pitch_q9_7),
        .uart_tx_pin    (uart_tx),
        .tx_busy        (uart_busy)
    );

    // Heartbeat & Tilt Indicator LEDs
    reg [25:0] hb_cnt;
    always @(posedge clk or negedge eff_rst_n) begin
        if (!eff_rst_n) begin
            hb_cnt <= 26'd0;
        end else begin
            hb_cnt <= hb_cnt + 26'd1;
        end
    end

    // |angle| > 15 deg => |angle_q9_7| > 15 * 128 = 1920
    wire [15:0] roll_abs  = roll_q9_7[15]  ? (~roll_q9_7 + 16'd1)  : roll_q9_7;
    wire [15:0] pitch_abs = pitch_q9_7[15] ? (~pitch_q9_7 + 16'd1) : pitch_q9_7;

    // RGB LED status color encoding: {R, G, B} matching Arty A7-35T pin triplet [B, G, R]
    function [2:0] angle_to_rgb;
        input        calibrated;
        input [15:0] abs_q9_7;
        begin
            if (!calibrated) begin
                angle_to_rgb = 3'b001; // Blue: 256-sample gyro bias calibration active
            end else if (abs_q9_7 > 16'd1920) begin
                angle_to_rgb = 3'b100; // Red: |angle| > 15 deg
            end else if (abs_q9_7 > 16'd640) begin
                angle_to_rgb = 3'b110; // Yellow: 5 < |angle| <= 15 deg
            end else begin
                angle_to_rgb = 3'b010; // Green: |angle| <= 5 deg
            end
        end
    endfunction

    // ~9.4% PWM brightness at ~1.53 kHz (100 MHz / 65536) for camera-friendly colors
    wire       pwm_on    = (hb_cnt[15:8] < 8'd24);
    wire [2:0] roll_rgb  = pwm_on ? angle_to_rgb(cal_done, roll_abs)  : 3'b000;
    wire [2:0] pitch_rgb = pwm_on ? angle_to_rgb(cal_done, pitch_abs) : 3'b000;

    assign led[0]  = hb_cnt[25];
    assign led[1]  = who_am_i_ok;
    assign led[2]  = (roll_abs  > 16'd1920);
    assign led[3]  = (pitch_abs > 16'd1920);
    assign rgb_led = {pitch_rgb, pitch_rgb, roll_rgb, roll_rgb};

`ifndef SIMULATION
    // VIO & ILA Debug Cores for Vivado Hardware Verification
    vio_0 u_vio_0 (
        .clk        (clk),
        .probe_in0  (who_am_i),
        .probe_in1  (init_done),
        .probe_in2  (who_am_i_ok),
        .probe_in3  (spi_err),
        .probe_in4  (roll_q9_7),
        .probe_in5  (pitch_q9_7),
        .probe_in6  (accel_x),
        .probe_in7  (accel_y),
        .probe_in8  (accel_z),
        .probe_out0 (vio_soft_rst_n),
        .probe_out1 (vio_reinit),
        .probe_out2 (vio_filter_en),
        .probe_out3 (vio_alpha_sel)
    );

    ila_0 u_ila_0 (
        .clk    (clk),
        .probe0 (spi_cs_n),
        .probe1 (spi_sclk),
        .probe2 (spi_mosi),
        .probe3 (spi_miso),
        .probe4 (data_valid),
        .probe5 (angle_valid),
        .probe6 (who_am_i),
        .probe7 (accel_x),
        .probe8 (accel_y),
        .probe9 (accel_z),
        .probe10(gyro_x),
        .probe11(gyro_y),
        .probe12(roll_q9_7),
        .probe13(pitch_q9_7)
    );
`endif

endmodule
