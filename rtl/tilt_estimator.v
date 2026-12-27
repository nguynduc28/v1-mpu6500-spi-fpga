//------------------------------------------------------------------------------
// Module: tilt_estimator
// Description: Computes Roll and Pitch from MPU-6500 accel & gyro data using a
//              time-multiplexed CORDIC atan2 core and pipelined fixed-point
//              Q9.15 complementary filter at 100 Hz (100 MHz timing closure).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tilt_estimator #(
    parameter integer CAL_EN    = 1,
    parameter integer CAL_SHIFT = 8
)(
    input  wire               clk,
    input  wire               rst_n,
    input  wire               cal_restart,
    input  wire               data_valid,
    input  wire signed [15:0] accel_x,
    input  wire signed [15:0] accel_y,
    input  wire signed [15:0] accel_z,
    input  wire signed [15:0] gyro_x,
    input  wire signed [15:0] gyro_y,
    input  wire               filter_en,
    input  wire        [1:0]  alpha_sel,
    output reg  signed [15:0] roll_q9_7,
    output reg  signed [15:0] pitch_q9_7,
    output reg  signed [15:0] roll_acc_q9_7,
    output reg  signed [15:0] pitch_acc_q9_7,
    output reg                cal_done,
    output reg                angle_valid
);

    localparam [2:0] ST_IDLE       = 3'd0,
                     ST_ROLL_WAIT  = 3'd1,
                     ST_PITCH_WAIT = 3'd2,
                     ST_FILT_PRED  = 3'd3,
                     ST_FILT_ERR   = 3'd4,
                     ST_FILT_NEXT  = 3'd5,
                     ST_FILT_OUT   = 3'd6;

    localparam signed [23:0] ONE_EIGHTY_Q15  = 24'sd5898240;  // 180 * 32768
    localparam signed [23:0] THREE_SIXTY_Q15 = 24'sd11796480; // 360 * 32768
    localparam integer       CAL_SAMPLES     = (1 << CAL_SHIFT);
    localparam signed [25:0] CAL_HALF        = (CAL_SHIFT > 0) ? (26'sd1 <<< (CAL_SHIFT - 1)) : 26'sd0;

    function signed [23:0] wrap_q15;
        input signed [23:0] val;
        begin
            if (val > ONE_EIGHTY_Q15) begin
                wrap_q15 = val - THREE_SIXTY_Q15;
            end else if (val < -ONE_EIGHTY_Q15) begin
                wrap_q15 = val + THREE_SIXTY_Q15;
            end else begin
                wrap_q15 = val;
            end
        end
    endfunction

    reg [2:0]         state;
    reg               initialized;
    reg               cal_restart_d;
    reg [CAL_SHIFT:0] cal_cnt;
    reg signed [25:0] gx_sum, gy_sum;
    reg signed [15:0] gx_bias, gy_bias;
    reg signed [15:0] ax_lat, ay_lat, az_lat, gx_lat, gy_lat;
    reg signed [23:0] roll_state_q15;
    reg signed [23:0] pitch_state_q15;

    // Pipeline registers for 100 MHz timing closure
    reg signed [31:0] gx_prod_reg, gy_prod_reg;
    reg signed [23:0] delta_roll_reg, delta_pitch_reg;
    reg signed [23:0] roll_pred_reg, pitch_pred_reg;
    reg signed [23:0] roll_err_reg, pitch_err_reg;
    reg signed [23:0] roll_next_reg, pitch_next_reg;

    reg               cordic_start;
    reg signed [15:0] cordic_x;
    reg signed [15:0] cordic_y;
    wire              cordic_done;
    wire signed [15:0] cordic_angle;
    wire        [15:0] cordic_mag;

    cordic_atan2 u_cordic (
        .clk        (clk),
        .rst_n      (rst_n),
        .start      (cordic_start),
        .x_in       (cordic_x),
        .y_in       (cordic_y),
        .done       (cordic_done),
        .angle_q9_7 (cordic_angle),
        .mag_out    (cordic_mag)
    );

    reg [2:0] alpha_shift;
    always @(*) begin
        case (alpha_sel)
            2'b00: alpha_shift = 3'd4; // 15/16
            2'b01: alpha_shift = 3'd5; // 31/32 (default)
            2'b10: alpha_shift = 3'd6; // 63/64
            2'b11: alpha_shift = 3'd7; // 127/128
            default: alpha_shift = 3'd5;
        endcase
    end

    // Saturating negation for accel_x (-32768 -> +32767)
    wire signed [15:0] neg_ax = (ax_lat == -16'sd32768) ? 16'sd32767 : -ax_lat;

    // Gyro increment in Q9.15 at 100 Hz (dt=0.01s, 131 LSB/(deg/s)):
    // 0.01 * 32768 / 131 = 2.501374 ~ 2561 / 1024
    wire signed [31:0] gx_shifted_w = (gx_prod_reg + 32'sd512) >>> 10;
    wire signed [31:0] gy_shifted_w = (gy_prod_reg + 32'sd512) >>> 10;

    wire signed [23:0] roll_acc_q15  = {roll_acc_q9_7, 8'b0};
    wire signed [23:0] pitch_acc_q15 = {pitch_acc_q9_7, 8'b0};

    wire signed [23:0] roll_out_round  = (roll_next_reg + 24'sd128) >>> 8;
    wire signed [23:0] pitch_out_round = (pitch_next_reg + 24'sd128) >>> 8;

    wire signed [25:0] gx_sum_next   = gx_sum + {{10{gyro_x[15]}}, gyro_x};
    wire signed [25:0] gy_sum_next   = gy_sum + {{10{gyro_y[15]}}, gyro_y};
    wire signed [25:0] gx_bias_round = (gx_sum_next + CAL_HALF) >>> CAL_SHIFT;
    wire signed [25:0] gy_bias_round = (gy_sum_next + CAL_HALF) >>> CAL_SHIFT;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= ST_IDLE;
            initialized     <= 1'b0;
            cal_restart_d   <= 1'b0;
            cal_cnt         <= {(CAL_SHIFT + 1){1'b0}};
            gx_sum          <= 26'sd0;
            gy_sum          <= 26'sd0;
            gx_bias         <= 16'sd0;
            gy_bias         <= 16'sd0;
            cal_done        <= (CAL_EN == 0) ? 1'b1 : 1'b0;
            ax_lat          <= 16'sd0;
            ay_lat          <= 16'sd0;
            az_lat          <= 16'sd0;
            gx_lat          <= 16'sd0;
            gy_lat          <= 16'sd0;
            roll_state_q15  <= 24'sd0;
            pitch_state_q15 <= 24'sd0;
            gx_prod_reg     <= 32'sd0;
            gy_prod_reg     <= 32'sd0;
            delta_roll_reg  <= 24'sd0;
            delta_pitch_reg <= 24'sd0;
            roll_pred_reg   <= 24'sd0;
            pitch_pred_reg  <= 24'sd0;
            roll_err_reg    <= 24'sd0;
            pitch_err_reg   <= 24'sd0;
            roll_next_reg   <= 24'sd0;
            pitch_next_reg  <= 24'sd0;
            cordic_start    <= 1'b0;
            cordic_x        <= 16'sd0;
            cordic_y        <= 16'sd0;
            roll_q9_7       <= 16'sd0;
            pitch_q9_7      <= 16'sd0;
            roll_acc_q9_7   <= 16'sd0;
            pitch_acc_q9_7  <= 16'sd0;
            angle_valid     <= 1'b0;
        end else begin
            cordic_start  <= 1'b0;
            angle_valid   <= 1'b0;
            cal_restart_d <= cal_restart;

            if (CAL_EN != 0 && cal_restart && !cal_restart_d) begin
                cal_cnt     <= {(CAL_SHIFT + 1){1'b0}};
                gx_sum      <= 26'sd0;
                gy_sum      <= 26'sd0;
                gx_bias     <= 16'sd0;
                gy_bias     <= 16'sd0;
                cal_done    <= 1'b0;
                initialized <= 1'b0;
            end

            case (state)
                ST_IDLE: begin
                    if (data_valid) begin
                        ax_lat <= accel_x;
                        ay_lat <= accel_y;
                        az_lat <= accel_z;
                        if (CAL_EN != 0 && !cal_done) begin
                            gx_lat <= 16'sd0;
                            gy_lat <= 16'sd0;
                            if (cal_cnt == CAL_SAMPLES - 1) begin
                                gx_bias  <= gx_bias_round[15:0];
                                gy_bias  <= gy_bias_round[15:0];
                                cal_done <= 1'b1;
                            end else begin
                                gx_sum  <= gx_sum_next;
                                gy_sum  <= gy_sum_next;
                                cal_cnt <= cal_cnt + 1'b1;
                            end
                        end else begin
                            gx_lat <= (CAL_EN != 0) ? (gyro_x - gx_bias) : gyro_x;
                            gy_lat <= (CAL_EN != 0) ? (gyro_y - gy_bias) : gyro_y;
                        end
                        cordic_x     <= accel_z;
                        cordic_y     <= accel_y;
                        cordic_start <= 1'b1;
                        state        <= ST_ROLL_WAIT;
                    end
                end

                ST_ROLL_WAIT: begin
                    if (cordic_done) begin
                        roll_acc_q9_7 <= cordic_angle;
                        gx_prod_reg   <= $signed(gx_lat) * 32'sd2561;
                        gy_prod_reg   <= $signed(gy_lat) * 32'sd2561;
                        cordic_x      <= (cordic_mag > 16'd32767) ? 16'sd32767 : $signed({1'b0, cordic_mag[14:0]});
                        cordic_y      <= neg_ax;
                        cordic_start  <= 1'b1;
                        state         <= ST_PITCH_WAIT;
                    end
                end

                ST_PITCH_WAIT: begin
                    if (cordic_done) begin
                        pitch_acc_q9_7  <= cordic_angle;
                        delta_roll_reg  <= gx_shifted_w[23:0];
                        delta_pitch_reg <= gy_shifted_w[23:0];
                        state           <= ST_FILT_PRED;
                    end
                end

                ST_FILT_PRED: begin
                    roll_pred_reg  <= wrap_q15(roll_state_q15 + delta_roll_reg);
                    pitch_pred_reg <= wrap_q15(pitch_state_q15 + delta_pitch_reg);
                    state          <= ST_FILT_ERR;
                end

                ST_FILT_ERR: begin
                    roll_err_reg  <= wrap_q15(roll_acc_q15 - roll_pred_reg);
                    pitch_err_reg <= wrap_q15(pitch_acc_q15 - pitch_pred_reg);
                    state         <= ST_FILT_NEXT;
                end

                ST_FILT_NEXT: begin
                    roll_next_reg  <= wrap_q15(roll_pred_reg + (roll_err_reg >>> alpha_shift));
                    pitch_next_reg <= wrap_q15(pitch_pred_reg + (pitch_err_reg >>> alpha_shift));
                    state          <= ST_FILT_OUT;
                end

                ST_FILT_OUT: begin
                    if (!cal_done || !initialized || !filter_en) begin
                        roll_state_q15  <= roll_acc_q15;
                        pitch_state_q15 <= pitch_acc_q15;
                        roll_q9_7       <= roll_acc_q9_7;
                        pitch_q9_7      <= pitch_acc_q9_7;
                        if (cal_done && !initialized) begin
                            initialized <= 1'b1;
                        end
                    end else begin
                        roll_state_q15  <= roll_next_reg;
                        pitch_state_q15 <= pitch_next_reg;
                        roll_q9_7       <= roll_out_round[15:0];
                        pitch_q9_7      <= pitch_out_round[15:0];
                    end
                    angle_valid <= 1'b1;
                    state       <= ST_IDLE;
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
