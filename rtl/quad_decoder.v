// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Marcos Lázaro Díaz
// 4x quadrature decoder for the guardian's own incremental encoder channel.
// One count per legal transition; +theta is 00 -> 01 -> 11 -> 10 -> 00.
// Both channels changing in the same tick is illegal (SF6). Inputs must be
// synchronised; the outputs are registered, so they lag the inputs by one tick.
`default_nettype none

module quad_decoder (
    input  wire clk,
    input  wire rst_n,
    input  wire a,
    input  wire b,
    output reg  step,     // one count this tick
    output reg  dir,      // direction of the last count, 1 = +theta
    output reg  illegal   // both channels changed at once
);
    reg a_q, b_q;
    initial begin
        a_q = 1'b0; b_q = 1'b0; step = 1'b0; dir = 1'b0; illegal = 1'b0;
    end

    wire [1:0] prev = {a_q, b_q};
    wire [1:0] cur  = {a, b};
    wire up = (prev == 2'b00 && cur == 2'b01) || (prev == 2'b01 && cur == 2'b11) ||
              (prev == 2'b11 && cur == 2'b10) || (prev == 2'b10 && cur == 2'b00);
    wire dn = (prev == 2'b01 && cur == 2'b00) || (prev == 2'b11 && cur == 2'b01) ||
              (prev == 2'b10 && cur == 2'b11) || (prev == 2'b00 && cur == 2'b10);

    always @(posedge clk) begin
        a_q <= a;                       // tracks the channels in reset too,
        b_q <= b;                       // so leaving reset makes no count
        if (!rst_n) begin
            step <= 1'b0; dir <= 1'b0; illegal <= 1'b0;
        end else begin
            step    <= up || dn;
            if (up || dn) dir <= up;
            illegal <= (a != a_q) && (b != b_q);
        end
    end

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(posedge clk)
        if (f_past_valid) begin
            if ($past(rst_n)) begin
                // a count exactly when one channel changed; illegal exactly when both did
                assert(step == (($past(a) != $past(a_q)) != ($past(b) != $past(b_q))));
                assert(illegal == (($past(a) != $past(a_q)) && ($past(b) != $past(b_q))));
                if (step) assert(dir == $past(up));
            end else begin
                assert(!step && !illegal);
            end
            assert(a_q == $past(a) && b_q == $past(b));
        end
    always @(*) assert(!(up && dn));
`endif
endmodule

`default_nettype wire
