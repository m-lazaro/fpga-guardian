// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Marcos Lázaro Díaz
// Two-flop synchroniser for W independent asynchronous inputs (specification
// v0, section 6). Its two cycles of latency count in the reaction budget.
`default_nettype none

module sync2 #(
    parameter integer W    = 1,
    parameter [W-1:0] INIT = {W{1'b0}}
) (
    input  wire         clk,
    input  wire [W-1:0] d,
    output reg  [W-1:0] q
);
    reg [W-1:0] meta;
    initial begin
        meta = INIT;
        q    = INIT;
    end
    always @(posedge clk) begin
        meta <= d;
        q    <= meta;
    end
endmodule

`default_nettype wire
