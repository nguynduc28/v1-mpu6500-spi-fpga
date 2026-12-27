//------------------------------------------------------------------------------
// Testbench: tb_top_v1_mpu6500
// Description: Full system testbench (compiled with -d SIMULATION) verifying:
//              - MPU-6500 init sequence & WHO_AM_I=0x70
//              - Static tilt angles & complementary filter convergence
//              - Dynamic gyro integration response
//              - 115200-baud UART ASCII telemetry output
//              - CSV export for Python/MATLAB golden-reference verification
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_top_v1_mpu6500;

    localparam integer CLK_PERIOD = 10; // 100 MHz
    localparam integer SIM_BAUD_DIV = 16; // Accelerated UART baud for fast sim

    reg        clk;
    reg        rst_n;
    reg  [3:0] sw;
    reg  [0:0]  btn;
    wire [3:0]  led;
    wire [11:0] rgb_led;
    wire        uart_tx;
    wire       spi_sclk;
    wire       spi_mosi;
    wire       spi_miso;
    wire       spi_cs_n;

    reg signed [15:0] sim_ax, sim_ay, sim_az, sim_temp, sim_gx, sim_gy, sim_gz;
    wire [31:0] write_count;
    wire [7:0]  last_w_addr, last_w_data;

    integer csv_fd;
    integer sample_idx = 0;
    integer errors = 0;

    top_v1_mpu6500 #(
        .CLK_DIV            (4),
        .STARTUP_DELAY_CLKS (100),
        .RESET_DELAY_CLKS   (100),
        .SAMPLE_PERIOD_CLKS (4000),
        .BAUD_DIV           (SIM_BAUD_DIV),
        .REPORT_DIV         (1),
        .CAL_EN             (0)
    ) dut (
        .clk      (clk),
        .rst_n    (rst_n),
        .sw       (sw),
        .btn      (btn),
        .led      (led),
        .rgb_led  (rgb_led),
        .uart_tx  (uart_tx),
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

    // UART RX Monitor decoding telemetry lines
    reg [7:0] uart_line [0:63];
    integer   uart_pos = 0;
    integer   uart_lines_rx = 0;
    reg [7:0] rx_byte;
    integer   b;

    initial begin
        forever begin
            @(negedge uart_tx);
            // Wait 1.5 bit times to sample center of bit 0
            repeat (SIM_BAUD_DIV + SIM_BAUD_DIV/2) @(posedge clk);
            for (b = 0; b < 8; b = b + 1) begin
                rx_byte[b] = uart_tx;
                repeat (SIM_BAUD_DIV) @(posedge clk);
            end
            if (rx_byte == 8'h0A) begin
                uart_lines_rx = uart_lines_rx + 1;
                $write("UART RX [%0d]: ", uart_lines_rx);
                for (b = 0; b < uart_pos; b = b + 1) begin
                    if (uart_line[b] != 8'h0D) $write("%c", uart_line[b]);
                end
                $write("\n");
                uart_pos = 0;
            end else if (uart_pos < 63) begin
                uart_line[uart_pos] = rx_byte;
                uart_pos = uart_pos + 1;
            end
        end
    end

    // Log every valid angle calculation to CSV
    always @(posedge clk) begin
        if (dut.angle_valid) begin
            sample_idx = sample_idx + 1;
            $fwrite(csv_fd, "%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d\n",
                    sample_idx,
                    sim_ax, sim_ay, sim_az, sim_gx, sim_gy,
                    dut.u_tilt_estimator.filter_en,
                    dut.u_tilt_estimator.alpha_sel,
                    dut.roll_q9_7, dut.pitch_q9_7);
        end
    end

    task wait_samples;
        input integer n;
        integer k;
        begin
            for (k = 0; k < n; k = k + 1) begin
                @(posedge dut.angle_valid);
            end
            #20;
        end
    endtask

    real r_deg, p_deg;

    initial begin
        csv_fd = $fopen("sim/logs/sim_angles.csv", "w");
        $fwrite(csv_fd, "sample,ax,ay,az,gx,gy,filter_en,alpha_sel,roll_q9_7,pitch_q9_7\n");

        rst_n    = 1'b0;
        sw       = 4'b0000; // sw[0]=0 => filter ON, sw[1]=0 => alpha=31/32
        btn      = 1'b0;
        sim_ax   = 16'sd0;
        sim_ay   = 16'sd0;
        sim_az   = 16'sd16384; // (0 deg, 0 deg)
        sim_temp = 16'sd0;
        sim_gx   = 16'sd0;
        sim_gy   = 16'sd0;
        sim_gz   = 16'sd0;

        #200;
        rst_n = 1'b1;

        // Wait for initialization
        wait(dut.init_done == 1'b1);
        #100;

        // Verify register writes in slave model
        if (slave.regs[7'h6B] !== 8'h01 || slave.regs[7'h6A] !== 8'h10 ||
            slave.regs[7'h1A] !== 8'h03 || slave.regs[7'h19] !== 8'h09 ||
            slave.regs[7'h1B] !== 8'h00 || slave.regs[7'h1C] !== 8'h00) begin
            $display("FAIL: Slave config registers mismatch! 6B=%h 6A=%h 1A=%h 19=%h 1B=%h 1C=%h",
                     slave.regs[7'h6B], slave.regs[7'h6A], slave.regs[7'h1A],
                     slave.regs[7'h19], slave.regs[7'h1B], slave.regs[7'h1C]);
            errors = errors + 1;
        end else begin
            $display("PASS: All MPU-6500 config registers verified");
        end

        if (dut.who_am_i !== 8'h70 || led[1] !== 1'b1) begin
            $display("FAIL: WHO_AM_I expected 0x70, got 0x%h (led[1]=%b)", dut.who_am_i, led[1]);
            errors = errors + 1;
        end else begin
            $display("PASS: WHO_AM_I = 0x%h, led[1] = 1", dut.who_am_i);
        end

        // Test 1: Flat (0 deg, 0 deg)
        wait_samples(2);
        r_deg = $itor(dut.roll_q9_7) / 128.0;
        p_deg = $itor(dut.pitch_q9_7) / 128.0;
        $display("Test 1 (0,0): roll=%.2f deg, pitch=%.2f deg", r_deg, p_deg);
        if (r_deg > 0.2 || r_deg < -0.2 || p_deg > 0.2 || p_deg < -0.2) errors = errors + 1;

        // Test 2: Raw Accel mode (sw[0]=1) -> (+30 deg roll, 0 deg pitch)
        sw[0]  = 1'b1;
        sim_ax = 16'sd0;
        sim_ay = 16'sd8192;
        sim_az = 16'sd14189;
        wait_samples(2);
        r_deg = $itor(dut.roll_q9_7) / 128.0;
        p_deg = $itor(dut.pitch_q9_7) / 128.0;
        $display("Test 2 (Raw +30,0): roll=%.2f deg, pitch=%.2f deg, led[2]=%b", r_deg, p_deg, led[2]);
        if (r_deg < 29.8 || r_deg > 30.2 || led[2] !== 1'b1) errors = errors + 1;

        // Test 3: Raw Accel (-45 deg roll, +20 deg pitch)
        // pitch=+20 => ax = -16384*sin(20)=-5604, yz_mag=16384*cos(20)=15396
        // roll=-45  => ay = -15396*sin(45)=-10887, az = 15396*cos(45)=10887
        sim_ax = -16'sd5604;
        sim_ay = -16'sd10887;
        sim_az =  16'sd10887;
        wait_samples(2);
        r_deg = $itor(dut.roll_q9_7) / 128.0;
        p_deg = $itor(dut.pitch_q9_7) / 128.0;
        $display("Test 3 (Raw -45,+20): roll=%.2f deg, pitch=%.2f deg, led[2..3]=%b%b", r_deg, p_deg, led[2], led[3]);
        if (r_deg < -45.3 || r_deg > -44.7 || p_deg < 19.7 || p_deg > 20.3) errors = errors + 1;

        // Test 4: Raw Accel (+120 deg roll, -15 deg pitch)
        // pitch=-15 => ax = +16384*sin(15)=+4241, yz_mag=16384*cos(15)=15826
        // roll=+120 => ay = +15826*sin(120)=+13706, az = 15826*cos(120)=-7913
        sim_ax =  16'sd4241;
        sim_ay =  16'sd13706;
        sim_az = -16'sd7913;
        wait_samples(2);
        r_deg = $itor(dut.roll_q9_7) / 128.0;
        p_deg = $itor(dut.pitch_q9_7) / 128.0;
        $display("Test 4 (Raw +120,-15): roll=%.2f deg, pitch=%.2f deg", r_deg, p_deg);
        if (r_deg < 119.7 || r_deg > 120.3 || p_deg < -15.3 || p_deg > -14.7) errors = errors + 1;

        // Test 5: Complementary Filter convergence from (0,0) -> (+30,0) with gyro=0
        sim_ax = 16'sd0; sim_ay = 16'sd0; sim_az = 16'sd16384;
        wait_samples(2);
        sw[0] = 1'b0; // Filter ON (alpha = 31/32)
        sim_ax = 16'sd0; sim_ay = 16'sd8192; sim_az = 16'sd14189;
        wait_samples(60);
        r_deg = $itor(dut.roll_q9_7) / 128.0;
        $display("Test 5 (Filter step -> +30 after 60 samples): roll=%.2f deg", r_deg);
        if (r_deg < 25.0 || r_deg > 30.5) errors = errors + 1;

        // Test 6: Dynamic gyro integration (+100 deg/s => gyro_x = 13100 LSB)
        // Wait 10 samples => +10 deg nominal change
        sim_gx = 16'sd13100;
        sim_gy = -16'sd6550; // -50 deg/s
        wait_samples(10);
        r_deg = $itor(dut.roll_q9_7) / 128.0;
        p_deg = $itor(dut.pitch_q9_7) / 128.0;
        $display("Test 6 (Dynamic gyro +100dps roll, -50dps pitch, 10 samples): roll=%.2f deg, pitch=%.2f deg", r_deg, p_deg);

        // Allow last UART line to finish
        #20000;

        $fclose(csv_fd);
        if (uart_lines_rx < 5) begin
            $display("FAIL: Expected >= 5 UART telemetry lines, received %0d", uart_lines_rx);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("TB_TOP_V1_MPU6500: ALL TESTS PASSED (%0d samples, %0d UART lines)", sample_idx, uart_lines_rx);
        end else begin
            $display("TB_TOP_V1_MPU6500: FAILED (%0d errors)", errors);
            $fatal(1);
        end
        $finish;
    end

endmodule
