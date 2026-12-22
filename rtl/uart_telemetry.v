//------------------------------------------------------------------------------
// Module: uart_telemetry
// Description: Formats and transmits simultaneous Raw Accel and Filtered angles:
//              "ID=XX,RR=+DDD.DD,RF=+DDD.DD,PR=+DDD.DD,PF=+DDD.DD\r\n"
//              over UART every REPORT_DIV valid angle updates using a
//              time-shared subtract-BCD FSM (no hardware divider).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module uart_telemetry #(
    parameter integer BAUD_DIV   = 868,
    parameter integer REPORT_DIV = 10
)(
    input  wire               clk,
    input  wire               rst_n,
    input  wire               angle_valid,
    input  wire        [7:0]  who_am_i,
    input  wire signed [15:0] roll_acc_q9_7,
    input  wire signed [15:0] roll_q9_7,
    input  wire signed [15:0] pitch_acc_q9_7,
    input  wire signed [15:0] pitch_q9_7,
    output wire               uart_tx_pin,
    output wire               tx_busy
);

    localparam [1:0] ST_IDLE    = 2'd0,
                     ST_BCD     = 2'd1,
                     ST_SEND    = 2'd2,
                     ST_WAIT_TX = 2'd3;

    function [7:0] hex_char;
        input [3:0] nib;
        begin
            hex_char = (nib < 4'd10) ? (8'd48 + {4'd0, nib}) : (8'd55 + {4'd0, nib});
        end
    endfunction

    reg [1:0] state;
    reg [7:0] sample_div;
    reg [5:0] char_idx;
    reg [7:0] id_lat;

    // 0: RR (roll_acc), 1: RF (roll_filt), 2: PR (pitch_acc), 3: PF (pitch_filt)
    reg [1:0]  val_idx;
    reg        neg      [0:3];
    reg [15:0] abs_q9_7 [0:3];
    reg [3:0]  dig_h    [0:3];
    reg [3:0]  dig_t    [0:3];
    reg [3:0]  dig_o    [0:3];
    reg [3:0]  dig_f1   [0:3];
    reg [3:0]  dig_f2   [0:3];

    reg [1:0] bcd_sub_step;
    reg [8:0] bcd_val;
    reg [3:0] bcd_hun, bcd_ten, bcd_one;
    reg [6:0] frac_val;
    reg [3:0] frac_ten;

    reg        utx_start;
    reg [7:0]  utx_data;
    wire       utx_busy;

    assign tx_busy = (state != ST_IDLE) || utx_busy;

    uart_tx #(
        .BAUD_DIV(BAUD_DIV)
    ) u_uart_tx (
        .clk      (clk),
        .rst_n    (rst_n),
        .tx_start (utx_start),
        .tx_data  (utx_data),
        .tx_busy  (utx_busy),
        .tx_out   (uart_tx_pin)
    );

    // Time-shared fractional scaling on active channel: (frac_q7 * 100 + 64) >> 7
    wire [15:0] cur_abs          = abs_q9_7[val_idx];
    wire [13:0] cur_frac_scaled  = ({7'd0, cur_abs[6:0]} * 14'd100 + 14'd64) >> 7;
    wire [6:0]  cur_frac_clamped = (cur_frac_scaled > 14'd99) ? 7'd99 : cur_frac_scaled[6:0];

    // Combinational message character mux (51 characters: 0..50)
    // Format: ID=XX,RR=+DDD.DD,RF=+DDD.DD,PR=+DDD.DD,PF=+DDD.DD\r\n
    reg [7:0] msg_char;
    always @(*) begin
        case (char_idx)
            // ID=XX,
            6'd0:  msg_char = "I";
            6'd1:  msg_char = "D";
            6'd2:  msg_char = "=";
            6'd3:  msg_char = hex_char(id_lat[7:4]);
            6'd4:  msg_char = hex_char(id_lat[3:0]);
            6'd5:  msg_char = ",";
            // RR=±DDD.DD, (val 0)
            6'd6:  msg_char = "R";
            6'd7:  msg_char = "R";
            6'd8:  msg_char = "=";
            6'd9:  msg_char = neg[0] ? "-" : "+";
            6'd10: msg_char = 8'd48 + {4'd0, dig_h[0]};
            6'd11: msg_char = 8'd48 + {4'd0, dig_t[0]};
            6'd12: msg_char = 8'd48 + {4'd0, dig_o[0]};
            6'd13: msg_char = ".";
            6'd14: msg_char = 8'd48 + {4'd0, dig_f1[0]};
            6'd15: msg_char = 8'd48 + {4'd0, dig_f2[0]};
            6'd16: msg_char = ",";
            // RF=±DDD.DD, (val 1)
            6'd17: msg_char = "R";
            6'd18: msg_char = "F";
            6'd19: msg_char = "=";
            6'd20: msg_char = neg[1] ? "-" : "+";
            6'd21: msg_char = 8'd48 + {4'd0, dig_h[1]};
            6'd22: msg_char = 8'd48 + {4'd0, dig_t[1]};
            6'd23: msg_char = 8'd48 + {4'd0, dig_o[1]};
            6'd24: msg_char = ".";
            6'd25: msg_char = 8'd48 + {4'd0, dig_f1[1]};
            6'd26: msg_char = 8'd48 + {4'd0, dig_f2[1]};
            6'd27: msg_char = ",";
            // PR=±DDD.DD, (val 2)
            6'd28: msg_char = "P";
            6'd29: msg_char = "R";
            6'd30: msg_char = "=";
            6'd31: msg_char = neg[2] ? "-" : "+";
            6'd32: msg_char = 8'd48 + {4'd0, dig_h[2]};
            6'd33: msg_char = 8'd48 + {4'd0, dig_t[2]};
            6'd34: msg_char = 8'd48 + {4'd0, dig_o[2]};
            6'd35: msg_char = ".";
            6'd36: msg_char = 8'd48 + {4'd0, dig_f1[2]};
            6'd37: msg_char = 8'd48 + {4'd0, dig_f2[2]};
            6'd38: msg_char = ",";
            // PF=±DDD.DD\r\n (val 3)
            6'd39: msg_char = "P";
            6'd40: msg_char = "F";
            6'd41: msg_char = "=";
            6'd42: msg_char = neg[3] ? "-" : "+";
            6'd43: msg_char = 8'd48 + {4'd0, dig_h[3]};
            6'd44: msg_char = 8'd48 + {4'd0, dig_t[3]};
            6'd45: msg_char = 8'd48 + {4'd0, dig_o[3]};
            6'd46: msg_char = ".";
            6'd47: msg_char = 8'd48 + {4'd0, dig_f1[3]};
            6'd48: msg_char = 8'd48 + {4'd0, dig_f2[3]};
            6'd49: msg_char = 8'h0D; // \r
            6'd50: msg_char = 8'h0A; // \n
            default: msg_char = 8'h0A;
        endcase
    end

    integer k;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            sample_div   <= 8'd0;
            char_idx     <= 6'd0;
            id_lat       <= 8'd0;
            val_idx      <= 2'd0;
            bcd_sub_step <= 2'd0;
            bcd_val      <= 9'd0;
            bcd_hun      <= 4'd0;
            bcd_ten      <= 4'd0;
            bcd_one      <= 4'd0;
            frac_val     <= 7'd0;
            frac_ten     <= 4'd0;
            utx_start    <= 1'b0;
            utx_data     <= 8'h00;
            for (k = 0; k < 4; k = k + 1) begin
                neg[k]      <= 1'b0;
                abs_q9_7[k] <= 16'd0;
                dig_h[k]    <= 4'd0;
                dig_t[k]    <= 4'd0;
                dig_o[k]    <= 4'd0;
                dig_f1[k]   <= 4'd0;
                dig_f2[k]   <= 4'd0;
            end
        end else begin
            utx_start <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (angle_valid && !utx_busy) begin
                        if (sample_div >= REPORT_DIV - 1) begin
                            sample_div   <= 8'd0;
                            id_lat       <= who_am_i;
                            neg[0]       <= roll_acc_q9_7[15];
                            neg[1]       <= roll_q9_7[15];
                            neg[2]       <= pitch_acc_q9_7[15];
                            neg[3]       <= pitch_q9_7[15];
                            abs_q9_7[0]  <= roll_acc_q9_7[15]  ? (~roll_acc_q9_7 + 16'd1)  : roll_acc_q9_7;
                            abs_q9_7[1]  <= roll_q9_7[15]      ? (~roll_q9_7 + 16'd1)      : roll_q9_7;
                            abs_q9_7[2]  <= pitch_acc_q9_7[15] ? (~pitch_acc_q9_7 + 16'd1) : pitch_acc_q9_7;
                            abs_q9_7[3]  <= pitch_q9_7[15]     ? (~pitch_q9_7 + 16'd1)     : pitch_q9_7;
                            val_idx      <= 2'd0;
                            bcd_sub_step <= 2'd0;
                            state        <= ST_BCD;
                        end else begin
                            sample_div <= sample_div + 8'd1;
                        end
                    end
                end

                ST_BCD: begin
                    case (bcd_sub_step)
                        2'd0: begin
                            bcd_val      <= cur_abs[15:7];
                            frac_val     <= cur_frac_clamped;
                            bcd_hun      <= 4'd0;
                            bcd_ten      <= 4'd0;
                            bcd_one      <= 4'd0;
                            frac_ten     <= 4'd0;
                            bcd_sub_step <= 2'd1;
                        end
                        2'd1: begin
                            if (bcd_val >= 9'd100) begin
                                bcd_val <= bcd_val - 9'd100;
                                bcd_hun <= bcd_hun + 4'd1;
                            end else if (bcd_val >= 9'd10) begin
                                bcd_val <= bcd_val - 9'd10;
                                bcd_ten <= bcd_ten + 4'd1;
                            end else begin
                                bcd_one      <= bcd_val[3:0];
                                bcd_sub_step <= 2'd2;
                            end
                        end
                        2'd2: begin
                            if (frac_val >= 7'd10) begin
                                frac_val <= frac_val - 7'd10;
                                frac_ten <= frac_ten + 4'd1;
                            end else begin
                                dig_h[val_idx]  <= bcd_hun;
                                dig_t[val_idx]  <= bcd_ten;
                                dig_o[val_idx]  <= bcd_one;
                                dig_f1[val_idx] <= frac_ten;
                                dig_f2[val_idx] <= frac_val[3:0];
                                bcd_sub_step    <= 2'd0;
                                if (val_idx == 2'd3) begin
                                    char_idx <= 6'd0;
                                    state    <= ST_SEND;
                                end else begin
                                    val_idx  <= val_idx + 2'd1;
                                end
                            end
                        end
                        default: bcd_sub_step <= 2'd0;
                    endcase
                end

                ST_SEND: begin
                    if (!utx_busy) begin
                        utx_data  <= msg_char;
                        utx_start <= 1'b1;
                        state     <= ST_WAIT_TX;
                    end
                end

                ST_WAIT_TX: begin
                    if (!utx_start && !utx_busy) begin
                        if (char_idx == 6'd50) begin
                            state <= ST_IDLE;
                        end else begin
                            char_idx <= char_idx + 6'd1;
                            state    <= ST_SEND;
                        end
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
