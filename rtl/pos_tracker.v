// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Marcos Lázaro Díaz
// Joint position for SF3 and SF4 from the guardian's own encoder (I2): the
// incremental count, initialised from the absolute reading and checked
// against it (SF6). While `hold` is high (the guardian is tripped), every
// absolute reading reloads the count, so a repaired channel can be re-armed;
// while running, readings only check it, and the check fails when the two
// differ by more than POS_TOL counts. If absolute readings stop for T_ABS_TO
// ticks, the position is no longer valid (SF3 then trips).
// The absolute reading is the single-turn angle; ABS_CENTRE is its value at
// the workspace centre. Requires PW > AW.
`default_nettype none

module pos_tracker #(
    parameter integer AW         = 14,
    parameter integer PW         = 16,
    parameter integer ABS_CENTRE = 0,
    parameter integer POS_TOL    = 8,
    parameter integer T_ABS_TO   = 3600
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 step,         // from the quadrature decoder
    input  wire                 dir,
    input  wire                 abs_strobe,   // one tick per absolute reading
    input  wire        [AW-1:0] abs_pos,      // single-turn angle, counts
    input  wire                 hold,         // reload from the absolute reading
    output reg  signed [PW-1:0] pos,          // counts about the workspace centre
    output wire                 pos_valid,
    output reg                  mismatch
);
    localparam integer WTO = $clog2(T_ABS_TO + 1);
    localparam signed [PW-1:0] P_HI = (2 ** (PW - 1)) - 1;
    localparam signed [PW-1:0] P_LO = -(2 ** (PW - 1)) + 1;

    // absolute reading about the centre, wrapped into [-2^(AW-1), 2^(AW-1))
    wire [AW-1:0]        rel   = abs_pos - ABS_CENTRE[AW-1:0];
    wire signed [PW-1:0] abs_s = {{(PW - AW){rel[AW-1]}}, rel};
    wire signed [PW:0]   diff  = pos - abs_s;
    wire                 far   = (diff > POS_TOL) || (diff < -POS_TOL);

    reg           have_abs;
    reg [WTO-1:0] abs_t;        // ticks since the last absolute reading, saturates at T_ABS_TO
    initial begin
        pos = 0; mismatch = 1'b0; have_abs = 1'b0; abs_t = 0;
    end

    wire reload = abs_strobe && (hold || !have_abs);
    always @(posedge clk)
        if (!rst_n) begin
            pos <= 0; mismatch <= 1'b0; have_abs <= 1'b0; abs_t <= 0;
        end else begin
            if (reload) begin
                pos <= abs_s; mismatch <= 1'b0; have_abs <= 1'b1;
            end else begin
                if (step) begin
                    if (dir && pos < P_HI)       pos <= pos + 1'b1;
                    else if (!dir && pos > P_LO) pos <= pos - 1'b1;
                end
                if (abs_strobe) mismatch <= far;
            end
            if (abs_strobe)            abs_t <= 0;
            else if (abs_t < T_ABS_TO) abs_t <= abs_t + 1'b1;
        end
    assign pos_valid = have_abs && (abs_t < T_ABS_TO);

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    // P11: the count and the timer saturate
    always @(*) begin
        assert(pos <= P_HI && pos >= P_LO);
        assert(abs_t <= T_ABS_TO);
        if (!have_abs) assert(!mismatch && !pos_valid);
    end
    always @(posedge clk)
        if (f_past_valid && $past(rst_n)) begin
            // a reading while running sets the mismatch flag exactly when the
            // incremental count is more than POS_TOL away from it
            if ($past(abs_strobe && !reload)) assert(mismatch == $past(far));
            // between readings the count moves by at most one per tick
            if (!$past(reload)) assert(pos - $past(pos) <= 1 && $past(pos) - pos <= 1);
            if (!$past(reload) && !$past(step)) assert(pos == $past(pos));
        end
`endif
endmodule

`default_nettype wire
