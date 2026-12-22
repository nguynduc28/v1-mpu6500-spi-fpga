//------------------------------------------------------------------------------
// Module: cordic_atan2
// Description: Iterative 16-stage vectoring-mode CORDIC computing 4-quadrant
//              atan2(y_in, x_in) in Q9.7 degrees and magnitude sqrt(x^2 + y^2).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module cordic_atan2 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               start,
    input  wire signed [15:0] x_in,
    input  wire signed [15:0] y_in,
    output reg                done,
    output reg  signed [15:0] angle_q9_7,
    output reg         [15:0] mag_out
);

    localparam [1:0] ST_IDLE = 2'd0,
                     ST_RUN  = 2'd1,
                     ST_FIN  = 2'd2;

    // 1/K_16 = 0.607252935 ~ 19898 / 32768
    localparam signed [39:0] INV_K_Q15     = 40'sd19898;
    localparam signed [19:0] NINETY_Q9_11  = 20'sd184320; // 90 * 2048

    reg [1:0]         state;
    reg [3:0]         iter;
    reg signed [23:0] x_reg;
    reg signed [23:0] y_reg;
    reg signed [19:0] z_reg;

    // Pre-extended inputs (24-bit signed, shifted left by 4 for sub-LSB precision)
    wire signed [23:0] x_ext = {{4{x_in[15]}}, x_in, 4'b0000};
    wire signed [23:0] y_ext = {{4{y_in[15]}}, y_in, 4'b0000};

    // atan(2^-i) in degrees, Q9.11 (2048 LSB/deg)
    reg signed [19:0] atan_lut_val;
    always @(*) begin
        case (iter)
            4'd0:  atan_lut_val = 20'sd92160;
            4'd1:  atan_lut_val = 20'sd54405;
            4'd2:  atan_lut_val = 20'sd28746;
            4'd3:  atan_lut_val = 20'sd14592;
            4'd4:  atan_lut_val = 20'sd7324;
            4'd5:  atan_lut_val = 20'sd3666;
            4'd6:  atan_lut_val = 20'sd1833;
            4'd7:  atan_lut_val = 20'sd917;
            4'd8:  atan_lut_val = 20'sd458;
            4'd9:  atan_lut_val = 20'sd229;
            4'd10: atan_lut_val = 20'sd115;
            4'd11: atan_lut_val = 20'sd57;
            4'd12: atan_lut_val = 20'sd29;
            4'd13: atan_lut_val = 20'sd14;
            4'd14: atan_lut_val = 20'sd7;
            4'd15: atan_lut_val = 20'sd4;
            default: atan_lut_val = 20'sd0;
        endcase
    end

    wire signed [23:0] x_shift = x_reg >>> iter;
    wire signed [23:0] y_shift = y_reg >>> iter;

    wire signed [19:0] angle_rounded = (z_reg + 20'sd8) >>> 4;
    wire signed [39:0] mag_prod      = ($signed({{16{x_reg[23]}}, x_reg}) * INV_K_Q15 + 40'sd262144) >>> 19;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= ST_IDLE;
            iter       <= 4'd0;
            x_reg      <= 24'sd0;
            y_reg      <= 24'sd0;
            z_reg      <= 20'sd0;
            done       <= 1'b0;
            angle_q9_7 <= 16'sd0;
            mag_out    <= 16'd0;
        end else begin
            done <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (start) begin
                        if (x_in == 16'sd0 && y_in == 16'sd0) begin
                            angle_q9_7 <= 16'sd0;
                            mag_out    <= 16'd0;
                            done       <= 1'b1;
                            state      <= ST_IDLE;
                        end else begin
                            if (x_in >= 16'sd0) begin
                                x_reg <= x_ext;
                                y_reg <= y_ext;
                                z_reg <= 20'sd0;
                            end else if (y_in >= 16'sd0) begin
                                x_reg <= y_ext;
                                y_reg <= -x_ext;
                                z_reg <= NINETY_Q9_11;
                            end else begin
                                x_reg <= -y_ext;
                                y_reg <= x_ext;
                                z_reg <= -NINETY_Q9_11;
                            end
                            iter  <= 4'd0;
                            state <= ST_RUN;
                        end
                    end
                end

                ST_RUN: begin
                    if (y_reg >= 24'sd0) begin
                        x_reg <= x_reg + y_shift;
                        y_reg <= y_reg - x_shift;
                        z_reg <= z_reg + atan_lut_val;
                    end else begin
                        x_reg <= x_reg - y_shift;
                        y_reg <= y_reg + x_shift;
                        z_reg <= z_reg - atan_lut_val;
                    end

                    if (iter == 4'd15) begin
                        state <= ST_FIN;
                    end else begin
                        iter <= iter + 4'd1;
                    end
                end

                ST_FIN: begin
                    angle_q9_7 <= angle_rounded[15:0];
                    if (mag_prod <= 40'sd0) begin
                        mag_out <= 16'd0;
                    end else if (mag_prod > 40'sd65535) begin
                        mag_out <= 16'hFFFF;
                    end else begin
                        mag_out <= mag_prod[15:0];
                    end
                    done  <= 1'b1;
                    state <= ST_IDLE;
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
