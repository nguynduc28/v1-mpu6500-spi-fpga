//------------------------------------------------------------------------------
// Module: spi_master
// Description: Parameterized SPI Master (Mode 0: CPOL=0, CPHA=0) with burst
//              transfer support via cs_hold and MPU-6500 compliant CS timing.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module spi_master #(
    parameter integer CLK_DIV = 50, // Half-period in clk cycles (50 @ 100MHz => 1MHz SCLK)
    parameter         CPOL    = 1'b0,
    parameter         CPHA    = 1'b0
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire       start,
    input  wire       cs_hold,
    input  wire [7:0] tx_data,
    output reg  [7:0] rx_data,
    output reg        rx_valid,
    output reg        busy,
    output reg        spi_sclk,
    output reg        spi_mosi,
    input  wire       spi_miso,
    output reg        spi_cs_n
);

    localparam [2:0] ST_IDLE     = 3'd0,
                     ST_CS_SETUP = 3'd1,
                     ST_TRANSFER = 3'd2,
                     ST_HOLD     = 3'd3,
                     ST_CS_HOLD  = 3'd4,
                     ST_CS_GAP   = 3'd5;

    localparam integer FULL_SCLK_CLKS = (CLK_DIV < 1) ? 2 : (2 * CLK_DIV);

    reg [2:0]  state;
    reg [15:0] clk_cnt;
    reg [2:0]  bit_cnt;
    reg [7:0]  tx_shift;
    reg [7:0]  rx_shift;
    reg        sclk_phase; // 0: waiting for leading edge, 1: waiting for trailing edge

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= ST_IDLE;
            clk_cnt    <= 16'd0;
            bit_cnt    <= 3'd0;
            tx_shift   <= 8'd0;
            rx_shift   <= 8'd0;
            rx_data    <= 8'd0;
            rx_valid   <= 1'b0;
            busy       <= 1'b0;
            spi_sclk   <= CPOL;
            spi_mosi   <= 1'b0;
            spi_cs_n   <= 1'b1;
            sclk_phase <= 1'b0;
        end else begin
            rx_valid <= 1'b0;

            case (state)
                ST_IDLE: begin
                    spi_cs_n   <= 1'b1;
                    spi_sclk   <= CPOL;
                    spi_mosi   <= 1'b0;
                    busy       <= 1'b0;
                    sclk_phase <= 1'b0;
                    clk_cnt    <= 16'd0;
                    if (start) begin
                        tx_shift <= tx_data;
                        spi_mosi <= tx_data[7];
                        spi_cs_n <= 1'b0;
                        busy     <= 1'b1;
                        bit_cnt  <= 3'd7;
                        state    <= ST_CS_SETUP;
                    end
                end

                ST_CS_SETUP: begin
                    spi_cs_n <= 1'b0;
                    spi_sclk <= CPOL;
                    if (clk_cnt >= FULL_SCLK_CLKS - 1) begin
                        clk_cnt    <= 16'd0;
                        sclk_phase <= 1'b0;
                        state      <= ST_TRANSFER;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_TRANSFER: begin
                    if (clk_cnt >= CLK_DIV - 1) begin
                        clk_cnt <= 16'd0;
                        if (!sclk_phase) begin
                            // Leading edge (rising edge for Mode 0): sample MISO
                            spi_sclk   <= ~CPOL;
                            sclk_phase <= 1'b1;
                            if (CPHA == 1'b0) begin
                                rx_shift <= {rx_shift[6:0], spi_miso};
                            end else begin
                                spi_mosi <= tx_shift[7];
                            end
                        end else begin
                            // Trailing edge (falling edge for Mode 0): shift MOSI
                            spi_sclk   <= CPOL;
                            sclk_phase <= 1'b0;
                            if (CPHA == 1'b1) begin
                                rx_shift <= {rx_shift[6:0], spi_miso};
                            end

                            if (bit_cnt == 3'd0) begin
                                rx_data  <= rx_shift;
                                rx_valid <= 1'b1;
                                if (cs_hold) begin
                                    busy  <= 1'b0;
                                    state <= ST_HOLD;
                                end else begin
                                    busy  <= 1'b1;
                                    state <= ST_CS_HOLD;
                                end
                            end else begin
                                bit_cnt  <= bit_cnt - 3'd1;
                                tx_shift <= {tx_shift[6:0], 1'b0};
                                if (CPHA == 1'b0) begin
                                    spi_mosi <= tx_shift[6];
                                end
                            end
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_HOLD: begin
                    spi_cs_n <= 1'b0;
                    spi_sclk <= CPOL;
                    clk_cnt  <= 16'd0;
                    if (start) begin
                        tx_shift   <= tx_data;
                        spi_mosi   <= tx_data[7];
                        bit_cnt    <= 3'd7;
                        busy       <= 1'b1;
                        sclk_phase <= 1'b0;
                        state      <= ST_TRANSFER;
                    end else if (!cs_hold) begin
                        busy  <= 1'b1;
                        state <= ST_CS_HOLD;
                    end else begin
                        busy <= 1'b0;
                    end
                end

                ST_CS_HOLD: begin
                    spi_cs_n <= 1'b0;
                    spi_sclk <= CPOL;
                    if (clk_cnt >= FULL_SCLK_CLKS - 1) begin
                        clk_cnt  <= 16'd0;
                        spi_cs_n <= 1'b1;
                        spi_mosi <= 1'b0;
                        state    <= ST_CS_GAP;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_CS_GAP: begin
                    spi_cs_n <= 1'b1;
                    spi_sclk <= CPOL;
                    if (clk_cnt >= FULL_SCLK_CLKS - 1) begin
                        clk_cnt <= 16'd0;
                        busy    <= 1'b0;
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
