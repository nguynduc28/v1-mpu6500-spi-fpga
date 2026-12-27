//------------------------------------------------------------------------------
// Testbench: tb_tilt_cal
// Description: Verifies 2^CAL_SHIFT-sample stationary gyro bias auto-calibration
//              and manual cal_restart re-calibration in tilt_estimator.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_tilt_cal;

    localparam integer CLK_PERIOD = 10;
    localparam integer CAL_SHIFT  = 4; // 16 samples for fast XSim verification

    reg                clk;
    reg                rst_n;
    reg                cal_restart;
    reg                data_valid;
    reg  signed [15:0] accel_x, accel_y, accel_z;
    reg  signed [15:0] gyro_x, gyro_y;
    reg                filter_en;
    reg         [1:0]  alpha_sel;

    wire signed [15:0] roll_q9_7, pitch_q9_7;
    wire signed [15:0] roll_acc_q9_7, pitch_acc_q9_7;
    wire               cal_done;
    wire               angle_valid;

    integer errors = 0;
    integer i;
    real r_deg, p_deg;

    tilt_estimator #(
        .CAL_EN    (1),
        .CAL_SHIFT (CAL_SHIFT)
    ) dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .cal_restart    (cal_restart),
        .data_valid     (data_valid),
        .accel_x        (accel_x),
        .accel_y        (accel_y),
        .accel_z        (accel_z),
        .gyro_x         (gyro_x),
        .gyro_y         (gyro_y),
        .filter_en      (filter_en),
        .alpha_sel      (alpha_sel),
        .roll_q9_7      (roll_q9_7),
        .pitch_q9_7     (pitch_q9_7),
        .roll_acc_q9_7  (roll_acc_q9_7),
        .pitch_acc_q9_7 (pitch_acc_q9_7),
        .cal_done       (cal_done),
        .angle_valid    (angle_valid)
    );

    initial begin
        clk = 1'b0;
        forever #(CLK_PERIOD / 2) clk = ~clk;
    end

    task automatic send_sample(
        input signed [15:0] ax,
        input signed [15:0] ay,
        input signed [15:0] az,
        input signed [15:0] gx,
        input signed [15:0] gy
    );
        begin
            @(posedge clk);
            accel_x    <= ax;
            accel_y    <= ay;
            accel_z    <= az;
            gyro_x     <= gx;
            gyro_y     <= gy;
            data_valid <= 1'b1;
            @(posedge clk);
            data_valid <= 1'b0;
            @(posedge angle_valid);
            @(posedge clk);
        end
    endtask

    initial begin
        rst_n       = 1'b0;
        cal_restart = 1'b0;
        data_valid  = 1'b0;
        accel_x     = 16'sd0;
        accel_y     = 16'sd0;
        accel_z     = 16'sd16384;
        gyro_x      = 16'sd303;
        gyro_y      = -16'sd70;
        filter_en   = 1'b1;
        alpha_sel   = 2'b01; // alpha = 31/32

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        if (cal_done !== 1'b0) begin
            $display("FAIL: Expected cal_done=0 right after reset");
            errors = errors + 1;
        end

        // Phase 1: 16 stationary samples with +303 / -70 LSB gyro offset
        for (i = 0; i < (1 << CAL_SHIFT); i = i + 1) begin
            send_sample(16'sd0, 16'sd0, 16'sd16384, 16'sd303, -16'sd70);
            if (i < (1 << CAL_SHIFT) - 1 && cal_done !== 1'b0) begin
                $display("FAIL: cal_done asserted early at sample %0d", i);
                errors = errors + 1;
            end
        end

        if (cal_done !== 1'b1) begin
            $display("FAIL: Expected cal_done=1 after %0d samples", (1 << CAL_SHIFT));
            errors = errors + 1;
        end

        // Phase 2: 40 post-calibration stationary samples — check zero steady-state bias error
        for (i = 0; i < 40; i = i + 1) begin
            send_sample(16'sd0, 16'sd0, 16'sd16384, 16'sd303, -16'sd70);
            r_deg = $itor(roll_q9_7) / 128.0;
            p_deg = $itor(pitch_q9_7) / 128.0;
            if (r_deg < -0.10 || r_deg > 0.10 || p_deg < -0.10 || p_deg > 0.10) begin
                $display("FAIL Phase 2 sample %0d: roll=%.3f deg, pitch=%.3f deg", i, r_deg, p_deg);
                errors = errors + 1;
            end
        end
        $display("Phase 2 pass: steady-state biased gyro cancelled (roll=%.3f deg, pitch=%.3f deg)", r_deg, p_deg);

        // Phase 3: Manual cal_restart pulse -> re-calibrate with negative & half-LSB offset (-199.5 LSB)
        @(posedge clk);
        cal_restart <= 1'b1;
        repeat (2) @(posedge clk);
        cal_restart <= 1'b0;
        @(posedge clk);

        if (cal_done !== 1'b0) begin
            $display("FAIL: Expected cal_done=0 after cal_restart");
            errors = errors + 1;
        end

        for (i = 0; i < (1 << CAL_SHIFT); i = i + 1) begin
            send_sample(16'sd0, 16'sd0, 16'sd16384, (i[0] ? -16'sd199 : -16'sd200), 16'sd120);
        end
        if (cal_done !== 1'b1) begin
            $display("FAIL: Expected cal_done=1 after re-calibration");
            errors = errors + 1;
        end

        for (i = 0; i < 40; i = i + 1) begin
            send_sample(16'sd0, 16'sd0, 16'sd16384, -16'sd200, 16'sd120);
            r_deg = $itor(roll_q9_7) / 128.0;
            p_deg = $itor(pitch_q9_7) / 128.0;
            if (r_deg < -0.15 || r_deg > 0.15 || p_deg < -0.10 || p_deg > 0.10) begin
                $display("FAIL Phase 3 sample %0d: roll=%.3f deg, pitch=%.3f deg", i, r_deg, p_deg);
                errors = errors + 1;
            end
        end
        $display("Phase 3 pass: cal_restart + re-calibration converged (roll=%.3f deg, pitch=%.3f deg)", r_deg, p_deg);

        if (errors == 0) begin
            $display("TB_TILT_CAL: ALL TESTS PASSED");
        end else begin
            $display("TB_TILT_CAL: FAILED (%0d errors)", errors);
            $fatal(1);
        end
        $finish;
    end

endmodule
