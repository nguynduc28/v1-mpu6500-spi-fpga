//------------------------------------------------------------------------------
// Testbench: tb_cordic_atan2
// Description: Self-checking testbench verifying 4-quadrant atan2 & magnitude
//              across 20 test vectors including axes, quadrants, and (0,0).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_cordic_atan2;

    reg                clk;
    reg                rst_n;
    reg                start;
    reg  signed [15:0] x_in;
    reg  signed [15:0] y_in;
    wire               done;
    wire signed [15:0] angle_q9_7;
    wire        [15:0] mag_out;

    integer errors = 0;
    real exp_deg, got_deg, ang_err, max_ang_err;
    real exp_mag, got_mag, mag_err_pct, max_mag_err_pct;

    cordic_atan2 dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .start      (start),
        .x_in       (x_in),
        .y_in       (y_in),
        .done       (done),
        .angle_q9_7 (angle_q9_7),
        .mag_out    (mag_out)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task run_vec;
        input signed [15:0] xv;
        input signed [15:0] yv;
        input real          expected_deg;
        input real          expected_mag;
        begin
            @(posedge clk);
            x_in  <= xv;
            y_in  <= yv;
            start <= 1'b1;
            @(posedge clk);
            start <= 1'b0;
            @(posedge done);
            #1;
            got_deg = $itor(angle_q9_7) / 128.0;
            got_mag = $itor(mag_out);
            ang_err = got_deg - expected_deg;
            if (ang_err > 180.0) ang_err = ang_err - 360.0;
            if (ang_err < -180.0) ang_err = ang_err + 360.0;
            if (ang_err < 0.0) ang_err = -ang_err;

            if (expected_mag > 0.0) begin
                mag_err_pct = (got_mag - expected_mag) / expected_mag * 100.0;
                if (mag_err_pct < 0.0) mag_err_pct = -mag_err_pct;
            end else begin
                mag_err_pct = (got_mag == 0.0) ? 0.0 : 100.0;
            end

            if (ang_err > max_ang_err) max_ang_err = ang_err;
            if (mag_err_pct > max_mag_err_pct) max_mag_err_pct = mag_err_pct;

            $display("x=%6d y=%6d | got=%8.3f deg exp=%8.3f deg (err=%5.3f) | mag=%5.0f exp=%5.0f (err=%4.2f%%)",
                     xv, yv, got_deg, expected_deg, ang_err, got_mag, expected_mag, mag_err_pct);

            if (ang_err > 0.15 || mag_err_pct > 0.5) begin
                $display("  FAIL: error exceeded threshold!");
                errors = errors + 1;
            end
        end
    endtask

    initial begin
        rst_n           = 1'b0;
        start           = 1'b0;
        x_in            = 16'sd0;
        y_in            = 16'sd0;
        max_ang_err     = 0.0;
        max_mag_err_pct = 0.0;

        #50;
        rst_n = 1'b1;
        #20;

        run_vec( 16'sd0,      16'sd0,       0.0,     0.0);
        run_vec( 16'sd16384,  16'sd0,       0.0,     16384.0);
        run_vec( 16'sd0,      16'sd16384,   90.0,    16384.0);
        run_vec( 16'sd0,     -16'sd16384,  -90.0,    16384.0);
        run_vec(-16'sd16384,  16'sd0,       180.0,   16384.0);
        run_vec( 16'sd16384,  16'sd16384,   45.0,    23170.5);
        run_vec(-16'sd16384,  16'sd16384,   135.0,   23170.5);
        run_vec(-16'sd16384, -16'sd16384,  -135.0,   23170.5);
        run_vec( 16'sd16384, -16'sd16384,  -45.0,    23170.5);
        run_vec( 16'sd14189,  16'sd8192,    30.000,  16384.0);
        run_vec( 16'sd8192,   16'sd14189,   60.000,  16384.0);
        run_vec( 16'sd15396, -16'sd5604,   -20.001,  16384.3);
        run_vec(-16'sd14189,  16'sd8192,    150.000, 16384.0);
        run_vec(-16'sd14189, -16'sd8192,   -150.000, 16384.0);
        run_vec( 16'sd16384,  16'sd1000,    3.493,   16414.5);
        run_vec( 16'sd1000,   16'sd16384,   86.507,  16414.5);
        run_vec( 16'sd30000,  16'sd10000,   18.435,  31622.8);
        run_vec(-16'sd32768,  16'sd0,       180.0,   32768.0);
        run_vec( 16'sd20000, -16'sd15000,  -36.870,  25000.0);
        run_vec(-16'sd12000,  16'sd9000,    143.130, 15000.0);

        $display("Max angle error = %0.4f deg, Max mag error = %0.3f%%", max_ang_err, max_mag_err_pct);
        if (errors == 0) begin
            $display("TB_CORDIC_ATAN2: ALL TESTS PASSED");
        end else begin
            $display("TB_CORDIC_ATAN2: FAILED (%0d errors)", errors);
            $fatal(1);
        end
        $finish;
    end

endmodule
