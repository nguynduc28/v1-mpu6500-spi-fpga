//------------------------------------------------------------------------------
// Testbench: tb_spi_master
// Description: Self-checking testbench for spi_master verifying single write,
//              single read, and 4-byte burst read against behavioral slave.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_spi_master;

    reg        clk;
    reg        rst_n;
    reg        start;
    reg        cs_hold;
    reg  [7:0] tx_data;
    wire [7:0] rx_data;
    wire       rx_valid;
    wire       busy;
    wire       spi_sclk;
    wire       spi_mosi;
    wire       spi_miso;
    wire       spi_cs_n;

    reg signed [15:0] sim_ax, sim_ay, sim_az, sim_temp, sim_gx, sim_gy, sim_gz;
    wire [31:0] write_count;
    wire [7:0]  last_w_addr, last_w_data;

    integer errors = 0;

    spi_master #(
        .CLK_DIV(5),
        .CPOL(1'b0),
        .CPHA(1'b0)
    ) dut (
        .clk      (clk),
        .rst_n    (rst_n),
        .start    (start),
        .cs_hold  (cs_hold),
        .tx_data  (tx_data),
        .rx_data  (rx_data),
        .rx_valid (rx_valid),
        .busy     (busy),
        .spi_sclk (spi_sclk),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_miso),
        .spi_cs_n (spi_cs_n)
    );

    mpu6500_spi_slave_model slave (
        .spi_cs_n        (spi_cs_n),
        .spi_sclk        (spi_sclk),
        .spi_mosi        (spi_mosi),
        .spi_miso        (spi_miso),
        .sim_accel_x     (sim_ax),
        .sim_accel_y     (sim_ay),
        .sim_accel_z     (sim_az),
        .sim_temp        (sim_temp),
        .sim_gyro_x      (sim_gx),
        .sim_gyro_y      (sim_gy),
        .sim_gyro_z      (sim_gz),
        .write_count     (write_count),
        .last_write_addr (last_w_addr),
        .last_write_data (last_w_data)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task send_byte;
        input [7:0] data_b;
        input       hold_b;
        output [7:0] rx_b;
        begin
            @(posedge clk);
            tx_data <= data_b;
            cs_hold <= hold_b;
            start   <= 1'b1;
            @(posedge clk);
            start   <= 1'b0;
            @(posedge rx_valid);
            rx_b = rx_data;
            @(posedge clk);
        end
    endtask

    reg [7:0] dummy_rx;
    reg [7:0] r0, r1, r2, r3;

    initial begin
        rst_n   = 1'b0;
        start   = 1'b0;
        cs_hold = 1'b0;
        tx_data = 8'h00;
        sim_ax  = 16'h1234;
        sim_ay  = 16'hABCD;
        sim_az  = 16'h0000;
        sim_temp= 16'h0000;
        sim_gx  = 16'h0000;
        sim_gy  = 16'h0000;
        sim_gz  = 16'h0000;

        #100;
        rst_n = 1'b1;
        #50;

        // 1. Single Write: reg 0x1A = 0x03
        send_byte(8'h1A, 1'b1, dummy_rx);
        send_byte(8'h03, 1'b0, dummy_rx);
        wait(!busy);
        #50;
        if (last_w_addr !== 8'h1A || last_w_data !== 8'h03) begin
            $display("FAIL: Write reg 0x1A got addr=%h data=%h", last_w_addr, last_w_data);
            errors = errors + 1;
        end else begin
            $display("PASS: Single write 0x1A <= 0x03");
        end

        // 2. Single Read: WHO_AM_I (0x75 | 0x80 = 0xF5) -> 0x70
        send_byte(8'hF5, 1'b1, dummy_rx);
        send_byte(8'h00, 1'b0, r0);
        wait(!busy);
        #50;
        if (r0 !== 8'h70) begin
            $display("FAIL: WHO_AM_I expected 0x70, got 0x%h", r0);
            errors = errors + 1;
        end else begin
            $display("PASS: Single read WHO_AM_I = 0x%h", r0);
        end

        // 3. 4-byte Burst Read from 0x3B (0xBB) -> 12, 34, AB, CD
        send_byte(8'hBB, 1'b1, dummy_rx);
        send_byte(8'h00, 1'b1, r0);
        send_byte(8'h00, 1'b1, r1);
        send_byte(8'h00, 1'b1, r2);
        send_byte(8'h00, 1'b0, r3);
        wait(!busy);
        #50;
        if ({r0, r1, r2, r3} !== 32'h1234ABCD) begin
            $display("FAIL: Burst read expected 1234ABCD, got %h%h%h%h", r0, r1, r2, r3);
            errors = errors + 1;
        end else begin
            $display("PASS: 4-byte burst read = %h %h %h %h", r0, r1, r2, r3);
        end

        if (errors == 0) begin
            $display("TB_SPI_MASTER: ALL TESTS PASSED");
        end else begin
            $display("TB_SPI_MASTER: FAILED (%0d errors)", errors);
            $fatal(1);
        end
        $finish;
    end

endmodule
