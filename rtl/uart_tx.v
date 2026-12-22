//------------------------------------------------------------------------------
// Module: uart_tx
// Description: 8N1 UART transmitter (default 115200 baud @ 100 MHz clock).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module uart_tx #(
    parameter integer BAUD_DIV = 868
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire       tx_start,
    input  wire [7:0] tx_data,
    output reg        tx_busy,
    output reg        tx_out
);

    localparam [1:0] ST_IDLE  = 2'd0,
                     ST_START = 2'd1,
                     ST_DATA  = 2'd2,
                     ST_STOP  = 2'd3;

    reg [1:0]  state;
    reg [15:0] clk_cnt;
    reg [2:0]  bit_cnt;
    reg [7:0]  shift_reg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= ST_IDLE;
            clk_cnt   <= 16'd0;
            bit_cnt   <= 3'd0;
            shift_reg <= 8'd0;
            tx_busy   <= 1'b0;
            tx_out    <= 1'b1;
        end else begin
            case (state)
                ST_IDLE: begin
                    tx_out  <= 1'b1;
                    clk_cnt <= 16'd0;
                    if (tx_start) begin
                        shift_reg <= tx_data;
                        tx_busy   <= 1'b1;
                        tx_out    <= 1'b0;
                        state     <= ST_START;
                    end else begin
                        tx_busy <= 1'b0;
                    end
                end

                ST_START: begin
                    tx_out <= 1'b0;
                    if (clk_cnt >= BAUD_DIV - 1) begin
                        clk_cnt <= 16'd0;
                        bit_cnt <= 3'd0;
                        tx_out  <= shift_reg[0];
                        state   <= ST_DATA;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_DATA: begin
                    if (clk_cnt >= BAUD_DIV - 1) begin
                        clk_cnt <= 16'd0;
                        if (bit_cnt == 3'd7) begin
                            tx_out <= 1'b1;
                            state  <= ST_STOP;
                        end else begin
                            bit_cnt   <= bit_cnt + 3'd1;
                            shift_reg <= {1'b0, shift_reg[7:1]};
                            tx_out    <= shift_reg[1];
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_STOP: begin
                    tx_out <= 1'b1;
                    if (clk_cnt >= BAUD_DIV - 1) begin
                        clk_cnt <= 16'd0;
                        tx_busy <= 1'b0;
                        state   <= ST_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
