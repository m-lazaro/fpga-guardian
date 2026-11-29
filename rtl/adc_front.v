// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Marcos Lázaro Díaz
// Load-cell ADC front end: removes the offset, scales the code to Q7.8
// newtons with saturation, and flags codes at either rail (SF6). A force
// beyond the Q7.8 range saturates at +-128 N, which is above F_max, so SF1
// still trips. The ADC's SPI master, specific to the part chosen with the
// phase 1 order, delivers adc_strobe and adc_code in this clock domain.
`default_nettype none

module adc_front #(
    parameter integer AW          = 24,   // ADC code width, signed
    parameter integer FW          = 16,   // force width, signed Q7.8 N
    parameter integer OFFSET      = 0,    // code at zero force
    parameter integer GAIN_Q16    = 400,  // force LSBs per code, Q16
    parameter integer RAIL_MARGIN = 16    // codes from either end that count as a rail
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 adc_strobe,
    input  wire signed [AW-1:0] adc_code,
    output reg                  f_valid,   // one tick after adc_strobe
    output reg  signed [FW-1:0] f_val,
    output reg                  adc_rail
);
    localparam integer WG = $clog2(GAIN_Q16 + 1) + 1;  // signed gain width
    localparam integer WP = AW + 1 + WG;                 // product width
    localparam signed [WG-1:0] GAIN    = GAIN_Q16;
    localparam signed [AW:0]   OFS     = OFFSET;
    localparam signed [AW-1:0] CODE_HI = (2 ** (AW - 1)) - 1 - RAIL_MARGIN;
    localparam signed [AW-1:0] CODE_LO = -(2 ** (AW - 1)) + RAIL_MARGIN;
    localparam signed [WP-1:0] F_HI    = (2 ** (FW - 1)) - 1;
    localparam signed [WP-1:0] F_LO    = -(2 ** (FW - 1));

    wire signed [AW:0]   d    = adc_code - OFS;
    wire signed [WP-1:0] prod = d * GAIN;
    /* verilator lint_off UNUSEDSIGNAL */  // the low 16 bits are the Q16 fraction
    wire signed [WP-1:0] f_sc = prod >>> 16;
    /* verilator lint_on UNUSEDSIGNAL */
    wire rail = (adc_code >= CODE_HI) || (adc_code <= CODE_LO);

    initial begin
        f_valid = 1'b0; f_val = 0; adc_rail = 1'b0;
    end
    always @(posedge clk)
        if (!rst_n) begin
            f_valid <= 1'b0; f_val <= 0; adc_rail <= 1'b0;
        end else begin
            f_valid <= adc_strobe;
            if (adc_strobe) begin
                if (f_sc > F_HI)      f_val <= F_HI[FW-1:0];
                else if (f_sc < F_LO) f_val <= F_LO[FW-1:0];
                else                  f_val <= f_sc[FW-1:0];
                adc_rail <= rail;
            end
        end

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(posedge clk)
        if (f_past_valid && $past(rst_n) && $past(adc_strobe)) begin
            assert(f_valid);
            assert(adc_rail == $past(rail));
            // saturation keeps the sign and never wraps
            if ($past(f_sc) > F_HI)      assert(f_val == F_HI[FW-1:0]);
            else if ($past(f_sc) < F_LO) assert(f_val == F_LO[FW-1:0]);
            else                         assert(f_val == $past(f_sc[FW-1:0]));
        end
`endif
endmodule

`default_nettype wire
