//------------------------------------------------------------------------------
// Module: mpu6500_spi_slave_model (Simulation Only)
// Description: Behavioral SPI Mode 0 slave model of MPU-6500 (128-byte regfile,
//              WHO_AM_I=0x70, burst auto-increment read from 0x3B..0x48).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module mpu6500_spi_slave_model (
    input  wire        spi_cs_n,
    input  wire        spi_sclk,
    input  wire        spi_mosi,
    output reg         spi_miso,
    input  wire signed [15:0] sim_accel_x,
    input  wire signed [15:0] sim_accel_y,
    input  wire signed [15:0] sim_accel_z,
    input  wire signed [15:0] sim_temp,
    input  wire signed [15:0] sim_gyro_x,
    input  wire signed [15:0] sim_gyro_y,
    input  wire signed [15:0] sim_gyro_z,
    output reg  [31:0] write_count,
    output reg  [7:0]  last_write_addr,
    output reg  [7:0]  last_write_data
);

    reg [7:0] regs [0:127];
    reg [2:0] bit_cnt;
    reg [7:0] rx_shift;
    reg [7:0] tx_shift;
    reg       is_first_byte;
    reg       is_read_op;
    reg [6:0] cur_addr;

    integer i;
    initial begin
        spi_miso        = 1'b0;
        write_count     = 32'd0;
        last_write_addr = 8'h00;
        last_write_data = 8'h00;
        for (i = 0; i < 128; i = i + 1) begin
            regs[i] = 8'h00;
        end
        regs[7'h75] = 8'h70; // WHO_AM_I for MPU-6500
        regs[7'h6B] = 8'h40; // Default sleep
    end

    // Keep sensor registers synchronized to testbench stimulus
    always @(*) begin
        regs[7'h3B] = sim_accel_x[15:8];
        regs[7'h3C] = sim_accel_x[7:0];
        regs[7'h3D] = sim_accel_y[15:8];
        regs[7'h3E] = sim_accel_y[7:0];
        regs[7'h3F] = sim_accel_z[15:8];
        regs[7'h40] = sim_accel_z[7:0];
        regs[7'h41] = sim_temp[15:8];
        regs[7'h42] = sim_temp[7:0];
        regs[7'h43] = sim_gyro_x[15:8];
        regs[7'h44] = sim_gyro_x[7:0];
        regs[7'h45] = sim_gyro_y[15:8];
        regs[7'h46] = sim_gyro_y[7:0];
        regs[7'h47] = sim_gyro_z[15:8];
        regs[7'h48] = sim_gyro_z[7:0];
    end

    // Reset SPI byte framing when CS goes high or falls
    always @(negedge spi_cs_n) begin
        bit_cnt       = 3'd0;
        is_first_byte = 1'b1;
        is_read_op    = 1'b0;
        tx_shift      = 8'h00;
        spi_miso      = 1'b0;
    end

    always @(posedge spi_cs_n) begin
        spi_miso = 1'b0;
    end

    // SPI Mode 0: sample MOSI on posedge SCLK
    always @(posedge spi_sclk) begin
        if (!spi_cs_n) begin
            rx_shift = {rx_shift[6:0], spi_mosi};
            bit_cnt  = bit_cnt + 3'd1;
            if (bit_cnt == 3'd0) begin
                // Completed 8 bits
                if (is_first_byte) begin
                    is_read_op    = rx_shift[7];
                    cur_addr      = rx_shift[6:0];
                    is_first_byte = 1'b0;
                    if (is_read_op) begin
                        tx_shift = regs[cur_addr];
                    end else begin
                        tx_shift = 8'h00;
                    end
                end else begin
                    if (!is_read_op) begin
                        if (cur_addr == 7'h6B && rx_shift == 8'h80) begin
                            // Device reset clears config regs except WHO_AM_I
                            regs[7'h6B] = 8'h40;
                            regs[7'h6A] = 8'h00;
                            regs[7'h1A] = 8'h00;
                            regs[7'h19] = 8'h00;
                            regs[7'h1B] = 8'h00;
                            regs[7'h1C] = 8'h00;
                        end else begin
                            regs[cur_addr] = rx_shift;
                        end
                        last_write_addr = {1'b0, cur_addr};
                        last_write_data = rx_shift;
                        write_count     = write_count + 32'd1;
                    end
                    cur_addr = cur_addr + 7'd1;
                    if (is_read_op) begin
                        tx_shift = regs[cur_addr];
                    end
                end
            end
        end
    end

    // SPI Mode 0: shift MISO on negedge SCLK
    always @(negedge spi_sclk) begin
        if (!spi_cs_n) begin
            spi_miso = tx_shift[7];
            tx_shift = {tx_shift[6:0], 1'b0};
        end
    end

endmodule
