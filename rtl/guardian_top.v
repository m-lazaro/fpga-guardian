// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Marcos Lázaro Díaz
// FPGA Guardian top level: power-on reset, synchronisers, encoder and
// load-cell front ends, and the safety core (specification v0, section 6).
//
// The SPI masters for the ADC and the absolute encoder depend on the parts
// chosen with the phase 1 order. Until then they are represented by their
// synchronous outputs (adc_strobe and adc_code, abs_strobe and abs_pos),
// which is also how the closed-loop simulation drives this module.
`default_nettype none
`include "guardian_params.vh"

module guardian_top (
    input  wire                         clk,         // own oscillator, 12 MHz or more
    input  wire                         por_n,       // own power-on supervisor (R4)
    input  wire                         enc_a,       // incremental channel, asynchronous
    input  wire                         enc_b,
    input  wire                         abs_strobe,  // from the absolute-encoder SPI master
    input  wire       [`G_ABS_BITS-1:0] abs_pos,
    input  wire                         adc_strobe,  // from the ADC SPI master
    input  wire signed [`G_ADC_BITS-1:0] adc_code,
    input  wire                         hb,          // controller heartbeat, asynchronous
    input  wire                         reset_btn,   // asynchronous, 1 = pressed
    input  wire                         estop_mon,   // e-stop auxiliary contact, 1 = closed
    input  wire                         relay_fb,    // relay auxiliary contact, 1 = closed
    input  wire                         bypass_mon,  // 1 = guardian bypassed
    output wire                         run_sto,     // 1 = allowed to run
    output wire                         run_relay,   // charge-pump drive (R2)
    output wire                         trip_led,
    output wire                         light_red,
    output wire                         light_green,
    output wire                         cal_en,      // load-cell calibration resistor (deviation D2)
    output wire                  [12:0] cause,       // for the logger
    output wire                         tripped
);
    // Power-on reset and asynchronous inputs, each through two flops
    wire rst_n;
    sync2 #(.W(1)) u_por (.clk(clk), .d(por_n), .q(rst_n));

    wire a_s, b_s, hb_s, btn_s, estop_s, rfb_s, byp_s;
    sync2 #(.W(7)) u_sync (
        .clk(clk),
        .d({enc_a, enc_b, hb, reset_btn, estop_mon, relay_fb, bypass_mon}),
        .q({a_s, b_s, hb_s, btn_s, estop_s, rfb_s, byp_s})
    );

    // Encoder: counts, direction and illegal transitions; position checked
    // against the absolute reading
    wire step, dir, illegal;
    quad_decoder u_quad (
        .clk(clk), .rst_n(rst_n), .a(a_s), .b(b_s),
        .step(step), .dir(dir), .illegal(illegal)
    );

    wire               trip;
    wire signed [15:0] pos;
    wire               pos_valid, mismatch;
    pos_tracker #(
        .AW(`G_ABS_BITS), .PW(16), .ABS_CENTRE(`G_ABS_CENTRE),
        .POS_TOL(`G_POS_TOL), .T_ABS_TO(`G_T_ABS_TO)
    ) u_pos (
        .clk(clk), .rst_n(rst_n), .step(step), .dir(dir),
        .abs_strobe(abs_strobe), .abs_pos(abs_pos), .hold(trip),
        .pos(pos), .pos_valid(pos_valid), .mismatch(mismatch)
    );

    // Load cell
    wire               f_valid, adc_rail;
    wire signed [15:0] f_val;
    adc_front #(
        .AW(`G_ADC_BITS), .FW(16), .OFFSET(`G_ADC_OFFSET),
        .GAIN_Q16(`G_ADC_GAIN), .RAIL_MARGIN(`G_ADC_RAIL)
    ) u_adc (
        .clk(clk), .rst_n(rst_n), .adc_strobe(adc_strobe), .adc_code(adc_code),
        .f_valid(f_valid), .f_val(f_val), .adc_rail(adc_rail)
    );

    // Safety core
    /* verilator lint_off UNUSEDSIGNAL */
    wire pump_en;               // the relay command; only the core's properties use it
    /* verilator lint_on UNUSEDSIGNAL */
    guardian_core u_core (
        .clk(clk), .rst_n(rst_n),
        .f_valid(f_valid), .f_val(f_val), .adc_rail(adc_rail),
        .cnt_step(step), .cnt_dir(dir), .pos(pos), .pos_valid(pos_valid),
        .enc_illegal(illegal), .pos_mismatch(mismatch),
        .hb(hb_s), .reset_btn(btn_s), .estop_ok(estop_s), .relay_fb(rfb_s),
        .bypass_mon(byp_s),
        .run_sto(run_sto), .pump(run_relay), .pump_en(pump_en), .trip(trip),
        .trip_led(trip_led), .light_red(light_red), .light_green(light_green),
        .cal_en(cal_en), .cause(cause)
    );
    assign tripped = trip;

`ifdef FORMAL
    // Pin-to-latch latency: two synchroniser flops, then the logic. At
    // 12 MHz these are fractions of a microsecond of the 1 ms budget.
    reg [2:0] f_ticks = 0;      // ticks of history, saturates at 7
    always @(posedge clk) if (f_ticks < 7) f_ticks <= f_ticks + 1'b1;

    always @(posedge clk) begin
        // an open e-stop at the pin sets the latch within three ticks (R5)
        if (f_ticks >= 3 && $past(!estop_mon, 3)) assert(tripped);
        // both encoder channels changing at once at the pins sets it within
        // four ticks (SF6: synchroniser, decoder, latch)
        if (f_ticks >= 5 && $past(enc_a, 4) != $past(enc_a, 5)
                         && $past(enc_b, 4) != $past(enc_b, 5)) assert(tripped);
    end

    // The run state is reachable through the pins, and a trip follows it
    always @(posedge clk) begin
        cover(run_sto);
        cover(f_ticks >= 1 && $past(run_sto) && tripped);
    end
`endif
endmodule

`default_nettype wire
