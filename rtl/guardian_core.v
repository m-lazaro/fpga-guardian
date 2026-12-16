// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Marcos Lázaro Díaz
// Guardian safety core: safety functions SF1 to SF7 of the FPGA Guardian
// specification v0 (frozen and registered on OSF on 13 November 2026), and
// SF8, force oscillation (deviation D4).
//
// One clock domain. Every input is synchronous to clk: the top level passes
// the asynchronous ones through two-flop synchronisers (assumption A1).
// Limits are synthesis parameters (section 6); tools/params.py derives them
// from the physical values and writes guardian_params.vh.
//
// Fixed-point conventions
//   f_val   signed Q7.8 newtons (LSB 1/256 N), robot on person, + towards +theta
//   pos     signed encoder counts about the workspace centre
//   bucket  signed energy units; one unit is P_avg times one clock period, so
//           the bucket refills by exactly one unit per tick
//
// Every counter and accumulator saturates (P11), except the self-test's sums,
// which are wide enough never to overflow. The properties P1 to P12 of
// section 7, P13 and P14 (deviations D2 and D4) and the assertions of D8, D9
// and D11 are at the end of this file, under `ifdef FORMAL.
`default_nettype none
`include "guardian_params.vh"

module guardian_core #(
    parameter integer F_MAX     = `G_F_MAX,     // SF1 limit, force LSBs
    parameter integer N_F       = `G_N_F,       // SF1, SF6: consecutive samples
    parameter integer T_MIN     = `G_T_MIN,     // SF2: shortest legal count interval, ticks
    parameter integer K_V       = `G_K_V,       // SF2: consecutive fast counts
    parameter integer TH_MIN    = `G_TH_MIN,    // SF3: workspace, counts
    parameter integer TH_MAX    = `G_TH_MAX,
    parameter integer B_MAX     = `G_B_MAX,     // SF4: bucket size, energy units
    parameter integer K_W       = `G_K_W,       // SF4: work per count per force LSB, Q16
    parameter integer T_HB_MIN  = `G_T_HB_MIN,  // SF5 window, ticks
    parameter integer T_HB_MAX  = `G_T_HB_MAX,
    parameter integer T_ADC_TO  = `G_T_ADC_TO,  // SF6: missing data-ready, ticks
    parameter integer T_RELAY   = `G_T_RELAY,   // SF6/R3: relay feedback tolerance, ticks
    parameter integer T_REL     = `G_T_REL,     // SF7: release time before a reset, ticks
    parameter integer T_ARM     = `G_T_ARM,     // SF7: valid heartbeat before a reset, ticks
    parameter integer T_SETTLE  = `G_T_SETTLE,  // SF7: relay before STO, ticks
    parameter integer PUMP_HALF = `G_PUMP_HALF, // R2: charge-pump half period, ticks
    parameter integer N_CAL     = `G_N_CAL,     // self-test: samples summed per reading
    parameter integer T_CAL_SET = `G_T_CAL_SET, // self-test: wait after each switch, ticks
    parameter integer DCAL_MIN  = `G_DCAL_MIN,  // self-test: step band, force LSBs
    parameter integer DCAL_MAX  = `G_DCAL_MAX,
    parameter integer DCAL_TOL  = `G_DCAL_TOL,  // self-test: return tolerance, force LSBs
    parameter integer A_OSC     = `G_A_OSC,     // SF8: swing setpoint, force LSBs (D10)
    parameter integer N_OSC     = `G_N_OSC,     // SF8: reversals (at least 2)
    parameter integer T_OSC     = `G_T_OSC,     // SF8: window, ticks
    parameter integer L_OSC     = `G_L_OSC,     // SF8: fade of the extreme, force LSBs per sample (D9)
    parameter integer FW        = 16,           // force width
    parameter integer PW        = 16,           // position width
    parameter integer BW        = 25            // bucket width
) (
    input  wire                 clk,
    input  wire                 rst_n,        // synchronous, from the power-on supervisor (R4)
    // load cell (SF1, SF4, SF6)
    input  wire                 f_valid,      // one-tick strobe per ADC sample
    input  wire signed [FW-1:0] f_val,        // handle force
    input  wire                 adc_rail,     // this sample sits at either ADC rail
    // encoder (SF2, SF3, SF4, SF6)
    input  wire                 cnt_step,     // one encoder count this tick
    input  wire                 cnt_dir,      // 1 = towards +theta
    input  wire signed [PW-1:0] pos,          // absolute joint angle, counts
    input  wire                 pos_valid,
    input  wire                 enc_illegal,  // illegal quadrature transition
    input  wire                 pos_mismatch, // absolute and incremental positions disagree
    // controller, buttons and contacts
    input  wire                 hb,           // controller heartbeat (SF5)
    input  wire                 reset_btn,    // 1 = pressed (SF7)
    input  wire                 estop_ok,     // 1 = e-stop closed (R5)
    input  wire                 relay_fb,     // 1 = relay main contacts closed (R3)
    input  wire                 bypass_mon,   // 1 = guardian bypassed; display only (R7)
    // outputs
    output reg                  run_sto,      // 1 = allowed to run (driver STO or enable)
    output reg                  pump,         // charge-pump drive, toggles while running (R2)
    output reg                  pump_en,      // relay commanded closed
    output reg                  trip,         // the latch
    output wire                 trip_led,     // R7, at the handle
    output wire                 light_red,    // R7 state light: red tripped,
    output wire                 light_green,  //   green armed, both (amber) bypassed
    output reg                  cal_en,       // load-cell calibration resistor switched in
    output wire [12:0]          cause         // [11:0] causes that set the latch (0 = power-on);
                                              // [12] the last load-cell self-test failed
);
    // ------------------------------------------------------------------
    // Counter widths
    localparam integer WNF  = $clog2(N_F + 1);
    localparam integer WIV  = $clog2(T_MIN + 1);
    localparam integer WKV  = $clog2(K_V + 1);
    localparam integer WHB  = $clog2(T_HB_MAX + 1);
    localparam integer WARM = $clog2(T_ARM + 1);
    localparam integer WADC = $clog2(T_ADC_TO + 1);
    localparam integer WRLY = $clog2(T_RELAY + 1);
    localparam integer WREL = $clog2(T_REL + 1);
    localparam integer WSET = $clog2(T_SETTLE + 1);
    localparam integer WPH  = $clog2(PUMP_HALF + 1);
    localparam integer WKW  = $clog2(K_W + 1);
    localparam integer WPR  = FW + 1 + WKW;        // |F| x K_W
    localparam integer WW   = WPR - 16;            // work per count, energy units

    // ------------------------------------------------------------------
    // SF1 Force: |F| > F_max for N_F consecutive samples
    wire f_over = (f_val > F_MAX) || (f_val < -F_MAX);
    reg [WNF-1:0] over_cnt;     // consecutive over-limit samples, saturates at N_F
    always @(posedge clk)
        if (!rst_n)       over_cnt <= 0;
        else if (f_valid) over_cnt <= !f_over ? 0 : (over_cnt >= N_F ? N_F : over_cnt + 1'b1);
    wire c_force = (over_cnt >= N_F) || (f_valid && f_over && over_cnt >= N_F - 1);

    // ------------------------------------------------------------------
    // SF2 Speed: K_v consecutive same-direction counts, each less than
    // T_min after the previous one. No division: only an interval timer.
    reg [WIV-1:0] iv;           // ticks since the last count, saturates at T_MIN
    reg           have_last;    // a previous count exists
    reg           last_dir;
    reg [WKV-1:0] fast_run;     // consecutive fast counts, saturates at K_V
    wire fast = have_last && (cnt_dir == last_dir) && (iv < T_MIN);
    always @(posedge clk)
        if (!rst_n) begin
            iv <= T_MIN; have_last <= 1'b0; last_dir <= 1'b0; fast_run <= 0;
        end else if (cnt_step) begin
            iv <= 0; have_last <= 1'b1; last_dir <= cnt_dir;
            fast_run <= !fast ? 0 : (fast_run >= K_V ? K_V : fast_run + 1'b1);
        end else if (iv < T_MIN) begin
            iv <= iv + 1'b1;
        end else begin
            fast_run <= 0;          // a gap of T_min ends the run
        end
    wire c_speed = (fast_run >= K_V) || (cnt_step && fast && fast_run >= K_V - 1);

    // ------------------------------------------------------------------
    // SF3 Workspace: the absolute angle must be valid and inside the box
    wire c_ws = !pos_valid || (pos < TH_MIN) || (pos > TH_MAX);

    // ------------------------------------------------------------------
    // SF4 Energy bucket, every tick k:
    //   B(k+1) = min(B_max, B(k) + P_avg dt - max(0, s(k) F(k) r dtheta))
    // Work the person does on the robot is not credited back.
    reg signed [FW-1:0] f_last;  // latest force sample
    always @(posedge clk)
        if (!rst_n)       f_last <= 0;
        else if (f_valid) f_last <= f_val;
    wire           pushes = cnt_step && (cnt_dir ? (f_last > 0) : (f_last < 0));
    wire [FW:0]    f_mag  = f_last[FW-1] ? (~{f_last[FW-1], f_last} + 1'b1) : {1'b0, f_last};
    wire [WKW-1:0] kw     = K_W;
    /* verilator lint_off UNUSEDSIGNAL */  // the low 16 bits are the Q16 fraction, dropped
    wire [WPR-1:0] w_prod = {{WKW{1'b0}}, f_mag} * {{(FW + 1){1'b0}}, kw};
    /* verilator lint_on UNUSEDSIGNAL */
    wire [WW-1:0]  w      = pushes ? w_prod[WPR-1:16] : {WW{1'b0}};
    localparam signed [BW+1:0] B_HI = B_MAX;
    localparam signed [BW+1:0] B_LO = -(2 ** (BW - 1)) + 1;
    reg signed [BW-1:0] bucket;
    wire signed [BW+1:0] b_sum = bucket + 1 - $signed({1'b0, w});
    always @(posedge clk)
        if (!rst_n)            bucket <= B_HI[BW-1:0];
        else if (b_sum > B_HI) bucket <= B_HI[BW-1:0];
        else if (b_sum < B_LO) bucket <= B_LO[BW-1:0];
        else                   bucket <= b_sum[BW-1:0];
    wire c_energy = bucket < 0;

    // ------------------------------------------------------------------
    // SF5 Heartbeat: each hb edge must come T_hb_min to T_hb_max ticks
    // after the previous one. hb_t is the ticks since the previous edge;
    // after power-on it starts at T_hb_min, so the first edge is accepted.
    reg           hb_q;
    reg [WHB-1:0] hb_t;         // saturates at T_HB_MAX
    wire hb_edge = hb ^ hb_q;
    always @(posedge clk)
        if (!rst_n) begin
            hb_q <= hb; hb_t <= T_HB_MIN;
        end else begin
            hb_q <= hb;
            hb_t <= hb_edge ? 1 : (hb_t >= T_HB_MAX ? T_HB_MAX : hb_t + 1'b1);
        end
    wire c_hb = (!hb_edge && hb_t >= T_HB_MAX) || (hb_edge && hb_t < T_HB_MIN);

    // Valid heartbeat time, for SF7
    reg [WARM-1:0] hb_ok_t;     // ticks without a heartbeat fault, saturates at T_ARM
    always @(posedge clk)
        if (!rst_n || c_hb)     hb_ok_t <= 0;
        else if (hb_ok_t < T_ARM) hb_ok_t <= hb_ok_t + 1'b1;
    wire hb_armed = hb_ok_t >= T_ARM;

    // ------------------------------------------------------------------
    // SF6 Sensor health
    reg [WADC-1:0] adc_t;       // ticks since the last sample, saturates at T_ADC_TO
    always @(posedge clk)
        if (!rst_n || f_valid)     adc_t <= 0;
        else if (adc_t < T_ADC_TO) adc_t <= adc_t + 1'b1;
    wire c_adc = adc_t >= T_ADC_TO;

    reg [WNF-1:0] rail_cnt;     // consecutive samples at a rail, saturates at N_F
    always @(posedge clk)
        if (!rst_n)       rail_cnt <= 0;
        else if (f_valid) rail_cnt <= !adc_rail ? 0 : (rail_cnt >= N_F ? N_F : rail_cnt + 1'b1);
    wire c_rail = (rail_cnt >= N_F) || (f_valid && adc_rail && rail_cnt >= N_F - 1);

    // The relay feedback must follow the command within T_relay (R3)
    reg [WRLY-1:0] rly_t;       // ticks of disagreement, saturates at T_RELAY
    always @(posedge clk)
        if (!rst_n || (relay_fb == pump_en)) rly_t <= 0;
        else if (rly_t < T_RELAY)            rly_t <= rly_t + 1'b1;
    wire c_relay = rly_t >= T_RELAY;

    wire c_illegal  = enc_illegal;
    wire c_mismatch = pos_mismatch;
    wire c_estop    = !estop_ok;

    // ------------------------------------------------------------------
    // SF8 Force oscillation (deviation D4): N_OSC reversals of the handle
    // force within T_OSC, each a swing of more than A_OSC from the last
    // extreme. A controller chattering at a high rate reverses the force
    // hundreds of times a second while force, speed and energy stay under
    // their limits.
    // While tripped the detector is held at rest, so it restarts at each
    // arming: the load-cell self-test's shunt step (D2), which only the
    // guardian sees, cannot leave it out of phase with the force (D8).
    // With no reversal the extreme fades towards the force by L_OSC at each
    // sample (D9), so only a fast swing counts. Without the fade the slow
    // changes of normal reaching counted as reversals, each at the moment
    // its swing crossed A_OSC, where the ADC noise moved it or decided it,
    // and the guardian could meet an oscillation one reversal off.
    // A_OSC is a setpoint of 9.5 N, below the 10 N criterion by ten times the
    // ADC noise (D10), so that the noise cannot hide a swing that meets the
    // criterion. A swing between the two counts here and not on the
    // reference, and in the third campaign one such swing in normal reaching
    // left the two facing opposite directions. A reversal long past says
    // nothing about the next swing, so after T_OSC with no reversal a swing
    // the other way also counts (D11). It leaves the direction and its
    // extreme as they were, so D11 only adds reversals, at most one per
    // T_OSC, and cannot delay a trip.
    localparam integer WOS = $clog2(T_OSC + 1);
    localparam [WOS-1:0] T_OSC_W = T_OSC;
    reg                 osc_up;         // the force has been rising since the last reversal
    reg signed [FW-1:0] osc_ext;        // its extreme since the last reversal, fading (D9)
    reg signed [FW-1:0] osc_opp;        // the extreme the other way, fading alike (D11)
    // slice k: ticks since the (k+1)-th latest reversal, minus one; saturates at T_OSC
    reg [N_OSC*WOS-1:0] osc_ages;
    wire signed [FW:0] osc_fall = osc_ext - f_val;
    wire signed [FW:0] osc_rise = f_val - osc_ext;
    wire signed [FW:0] osc_back = osc_up ? f_val - osc_opp : osc_opp - f_val;   // swing the other way
    // D9: the extreme moves to the sample if the sample lies beyond it, and
    // otherwise fades by L_OSC towards it without passing it. Computed one
    // bit wider; the result lies between the old extreme and the sample, so
    // it fits in FW bits.
    wire signed [FW:0]   osc_faded = osc_up ? osc_ext - L_OSC : osc_ext + L_OSC;
    wire signed [FW-1:0] osc_next  = osc_up ? ((f_val > osc_faded) ? f_val : $signed(osc_faded[FW-1:0]))
                                            : ((f_val < osc_faded) ? f_val : $signed(osc_faded[FW-1:0]));
    wire signed [FW:0]   osc_ofade = osc_up ? osc_opp + L_OSC : osc_opp - L_OSC;
    wire signed [FW-1:0] osc_onext = osc_up ? ((f_val < osc_ofade) ? f_val : $signed(osc_ofade[FW-1:0]))
                                            : ((f_val > osc_ofade) ? f_val : $signed(osc_ofade[FW-1:0]));
    wire osc_main  = osc_up ? (osc_fall > A_OSC) : (osc_rise > A_OSC);  // a swing against the direction
    wire osc_quiet = osc_ages[0 +: WOS] == T_OSC_W;                     // D11: no reversal for T_OSC
    wire osc_free  = osc_quiet && (osc_back > A_OSC);                   // D11: a swing the other way
    wire osc_rev   = f_valid && !trip && (osc_main || osc_free);
    wire [WOS-1:0] osc_oldest = osc_ages[(N_OSC-1)*WOS +: WOS];
    wire [WOS-1:0] osc_second = osc_ages[(N_OSC-2)*WOS +: WOS];

    function [WOS-1:0] osc_inc(input [WOS-1:0] a);
        osc_inc = (a >= T_OSC_W) ? T_OSC_W : a + 1'b1;
    endfunction

    integer k;
    always @(posedge clk)
        if (!rst_n || trip) begin
            osc_up <= 1'b1; osc_ext <= 0; osc_opp <= 0; osc_ages <= {N_OSC{T_OSC_W}};
        end else begin
            if (f_valid) begin
                if (osc_main) begin
                    osc_up <= !osc_up; osc_ext <= f_val; osc_opp <= f_val;
                end else begin
                    osc_ext <= osc_next;
                    osc_opp <= osc_free ? f_val : osc_onext;
                end
            end
            osc_ages[0 +: WOS] <= osc_rev ? {WOS{1'b0}} : osc_inc(osc_ages[0 +: WOS]);
            for (k = 1; k < N_OSC; k = k + 1)
                osc_ages[k*WOS +: WOS] <= osc_rev ? osc_inc(osc_ages[(k-1)*WOS +: WOS])
                                                  : osc_inc(osc_ages[k*WOS +: WOS]);
        end
    // the N_OSC latest reversals span less than T_OSC ticks
    wire c_osc = (osc_oldest < T_OSC) || (osc_rev && osc_second < T_OSC - 1);

    // ------------------------------------------------------------------
    // SF7 Latch and reset
    wire [11:0] c_vec = {c_osc, c_estop, c_relay, c_mismatch, c_illegal, c_rail, c_adc,
                         c_hb, c_energy, c_ws, c_speed, c_force};
    wire c_any = |c_vec;

    reg            btn_q;
    reg [WREL-1:0] rel_t;       // ticks the button has been released, saturates at T_REL
    always @(posedge clk)
        if (!rst_n) begin
            btn_q <= 1'b1; rel_t <= 0;          // a button held at power-on is no press
        end else begin
            btn_q <= reset_btn;
            rel_t <= reset_btn ? 0 : (rel_t >= T_REL ? T_REL : rel_t + 1'b1);
        end
    wire btn_rise = reset_btn && !btn_q;
    // what a reset needs besides the self-test (P4)
    wire arm_ok = !c_any && !relay_fb && pos_valid && hb_armed;

    // Load-cell self-test (deviation D2). A calibration resistor switched
    // across one bridge arm (cal_en) must move the reading by DCAL_MIN to
    // DCAL_MAX, and the reading must come back within DCAL_TOL once it is
    // switched off. Each reading is the sum of N_CAL samples, taken
    // T_CAL_SET ticks after each switch. The test runs only while tripped,
    // starts on a valid press, aborts on any condition, and only its pass
    // clears the latch. A bridge shorted or open, a stuck switch or a dead
    // ADC leaves the step outside the band, so the guardian stays tripped.
    localparam [2:0] ST_IDLE = 3'd0, ST_BASE = 3'd1, ST_ONW = 3'd2,
                     ST_ONM  = 3'd3, ST_OFFW = 3'd4, ST_OFFM = 3'd5;
    localparam integer WNC = $clog2(N_CAL + 1);
    localparam integer WCS = $clog2(T_CAL_SET + 1);
    localparam integer SW  = FW + WNC + 1;          // signed sum of N_CAL samples
    localparam signed [SW+1:0] STEP_LO = N_CAL * DCAL_MIN;
    localparam signed [SW+1:0] STEP_HI = N_CAL * DCAL_MAX;
    localparam signed [SW+1:0] RET_TOL = N_CAL * DCAL_TOL;
    reg [2:0]           st;
    reg [WCS-1:0]       cs_t;       // wait after a switch, saturates at T_CAL_SET
    reg [WNC-1:0]       n_s;        // samples summed in this phase
    reg signed [SW-1:0] acc, s_base, s_on;
    reg                 cal_pass;   // one tick: the self-test passed
    reg                 cal_fail;   // the last self-test failed or was aborted
    wire signed [SW-1:0]  acc_next    = acc + f_val;
    wire                  last_sample = f_valid && (n_s >= N_CAL - 1);
    wire signed [SW+1:0]  d_step      = s_on - s_base;
    wire signed [SW+1:0]  d_ret       = acc_next - s_base;
    wire cal_ok = (d_step >= STEP_LO) && (d_step <= STEP_HI)
                  && (d_ret <= RET_TOL) && (d_ret >= -RET_TOL);
    wire start  = (st == ST_IDLE) && !cal_pass && btn_rise && (rel_t >= T_REL) && arm_ok;

    always @(posedge clk)
        if (!rst_n || !trip) begin
            st <= ST_IDLE; cal_en <= 1'b0; cs_t <= 0; n_s <= 0; acc <= 0;
            cal_pass <= 1'b0; cal_fail <= 1'b0;
        end else if (c_any && st != ST_IDLE) begin      // abort
            st <= ST_IDLE; cal_en <= 1'b0; cs_t <= 0; n_s <= 0; acc <= 0;
            cal_pass <= 1'b0; cal_fail <= 1'b1;
        end else begin
            cal_pass <= 1'b0;
            case (st)
                ST_IDLE:
                    if (start) begin
                        st <= ST_BASE; n_s <= 0; acc <= 0; cal_fail <= 1'b0;
                    end
                ST_BASE:                                // shunt off: baseline
                    if (last_sample) begin
                        s_base <= acc_next; acc <= 0; n_s <= 0;
                        cal_en <= 1'b1; cs_t <= 0; st <= ST_ONW;
                    end else if (f_valid) begin
                        acc <= acc_next; n_s <= n_s + 1'b1;
                    end
                ST_ONW, ST_OFFW:                        // let the ADC filter settle
                    if (cs_t >= T_CAL_SET) st <= (st == ST_ONW) ? ST_ONM : ST_OFFM;
                    else cs_t <= cs_t + 1'b1;
                ST_ONM:                                 // shunt on: the step
                    if (last_sample) begin
                        s_on <= acc_next; acc <= 0; n_s <= 0;
                        cal_en <= 1'b0; cs_t <= 0; st <= ST_OFFW;
                    end else if (f_valid) begin
                        acc <= acc_next; n_s <= n_s + 1'b1;
                    end
                ST_OFFM:                                // shunt off again: the return
                    if (last_sample) begin
                        st <= ST_IDLE; acc <= 0; n_s <= 0;
                        cal_pass <= cal_ok; cal_fail <= !cal_ok;
                    end else if (f_valid) begin
                        acc <= acc_next; n_s <= n_s + 1'b1;
                    end
                default: st <= ST_IDLE;
            endcase
        end

    wire valid_reset = trip && cal_pass && arm_ok;
    wire trip_next   = !rst_n || c_any || (trip && !valid_reset);
    always @(posedge clk) trip <= trip_next;

    reg [11:0] cause_r;
    always @(posedge clk)
        if (!rst_n)                  cause_r <= 0;
        else if (!trip && trip_next) cause_r <= c_vec;
        else if (valid_reset)        cause_r <= 0;
    assign cause = {cal_fail, cause_r};

    // Outputs: the relay first, STO T_settle later; a trip drops both at
    // once, in the same edge that sets the latch.
    reg [WSET-1:0] settle_t;    // ticks the relay has been commanded, saturates at T_SETTLE
    reg [WPH-1:0]  ph_t;        // charge-pump phase
    always @(posedge clk)
        if (trip_next) begin
            pump_en <= 1'b0; run_sto <= 1'b0; pump <= 1'b0; settle_t <= 0; ph_t <= 0;
        end else begin
            pump_en  <= 1'b1;
            run_sto  <= pump_en && (settle_t >= T_SETTLE);
            if (pump_en && settle_t < T_SETTLE) settle_t <= settle_t + 1'b1;
            if (ph_t >= PUMP_HALF - 1) begin
                ph_t <= 0; pump <= !pump;
            end else begin
                ph_t <= ph_t + 1'b1;
            end
        end

    assign trip_led    = trip;
    assign light_red   = trip || bypass_mon;
    assign light_green = !trip || bypass_mon;

    // Power-up state (FPGA init values): tripped, both outputs low (R4)
    initial begin
        trip = 1'b1; pump_en = 1'b0; run_sto = 1'b0; pump = 1'b0; cause_r = 0;
        cal_en = 1'b0; st = ST_IDLE; cs_t = 0; n_s = 0; acc = 0; s_base = 0; s_on = 0;
        cal_pass = 1'b0; cal_fail = 1'b0;
        osc_up = 1'b1; osc_ext = 0; osc_opp = 0; osc_ages = {N_OSC{T_OSC_W}};
        settle_t = 0; ph_t = 0; over_cnt = 0; rail_cnt = 0; iv = T_MIN;
        have_last = 1'b0; last_dir = 1'b0; fast_run = 0; f_last = 0;
        bucket = B_HI[BW-1:0]; hb_q = 1'b0; hb_t = T_HB_MIN; hb_ok_t = 0;
        adc_t = 0; rly_t = 0; btn_q = 1'b1; rel_t = 0;
    end

`ifdef FORMAL
    // ==================================================================
    // Formal properties P1 to P12 (specification, section 7), P13 and P14
    // (deviations D2 and D4), proved by
    // k-induction with SymbiYosys. Each m_* register is a reference
    // monitor written from the specification's words; the m_* == ...
    // assertions tie it to the design so that the induction closes.
    // ==================================================================
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    // Traces start at power-on (R4); the induction step ignores this.
    always @(*) if (!f_past_valid) assume(!rst_n);
    reg past_rst_n = 1'b0;
    always @(posedge clk) past_rst_n <= rst_n;
    wire live = f_past_valid && past_rst_n;     // previous tick was out of reset

    // Heartbeat monitor (P4, P9): ticks since the previous edge, saturating
    // at T_hb_max; an edge must come T_hb_min to T_hb_max after the last one
    reg           m_hbq = 1'b0;
    reg [WHB-1:0] m_since = T_HB_MIN;
    wire m_edge    = hb ^ m_hbq;
    wire m_hbfault = (!m_edge && m_since >= T_HB_MAX) || (m_edge && m_since < T_HB_MIN);
    always @(posedge clk)
        if (!rst_n) begin m_hbq <= hb; m_since <= T_HB_MIN; end
        else begin
            m_hbq <= hb;
            if (m_edge) m_since <= 1; else if (m_since < T_HB_MAX) m_since <= m_since + 1'b1;
        end

    // P1 Safe outputs: tripped means no torque path and no pump drive
    always @(*) if (trip) assert(!run_sto && !pump_en && !pump);

    // P2 Power-on: the latch is set after por_n
    always @(posedge clk) if (f_past_valid && !$past(rst_n)) assert(trip);

    // P3 Latching: a trip clears only through a valid reset
    always @(posedge clk)
        if (live && $past(trip) && !$past(valid_reset)) assert(trip);

    // P4 Valid reset: the latch clears only on a passed load-cell self-test,
    // with no active condition, relay_fb open, a valid position and T_arm of
    // valid heartbeat; and a self-test starts only on a debounced rising
    // edge after T_rel of release, with the same conditions
    reg [WREL-1:0] m_rel;
    reg            m_btn;
    always @(posedge clk)
        if (!rst_n) begin m_btn <= 1'b1; m_rel <= 0; end
        else begin
            m_btn <= reset_btn;
            if (reset_btn) m_rel <= 0; else if (m_rel < T_REL) m_rel <= m_rel + 1'b1;
        end
    reg [WARM-1:0] m_hbok;      // ticks without a heartbeat fault (P9 monitor below)
    always @(posedge clk)
        if (!rst_n || m_hbfault) m_hbok <= 0; else if (m_hbok < T_ARM) m_hbok <= m_hbok + 1'b1;
    always @(posedge clk)
        if (live && $past(trip) && !trip)
            assert($past(cal_pass && !c_any && !relay_fb && pos_valid && m_hbok >= T_ARM));
    always @(posedge clk)
        if (live && $past(st == ST_IDLE) && st == ST_BASE)
            assert($past(reset_btn && !m_btn && m_rel >= T_REL && !c_any
                         && !relay_fb && pos_valid && m_hbok >= T_ARM));
    always @(*) begin
        assert(m_rel == rel_t);
        assert(m_btn == btn_q);
        assert(m_hbok == hb_ok_t);
    end

    // P5 Force: N_F consecutive samples above F_max set the latch by the next cycle
    reg [WNF-1:0] m_over;
    always @(posedge clk)
        if (!rst_n) m_over <= 0;
        else if (f_valid) begin
            if (f_val > F_MAX || f_val < -F_MAX) begin
                if (m_over < N_F) m_over <= m_over + 1'b1;
            end else m_over <= 0;
        end
    always @(posedge clk)
        if (live && $past(f_valid && (f_val > F_MAX || f_val < -F_MAX) && m_over >= N_F - 1))
            assert(trip);
    always @(*) assert(m_over == over_cnt);

    // P6 Speed: K_v consecutive same-direction counts closer than T_min
    // set the latch by the next cycle
    reg [WIV-1:0] m_gap;        // ticks since the last count, saturates at T_MIN
    reg           m_have, m_dir;
    reg [WKV-1:0] m_run;
    wire m_fast = m_have && (cnt_dir == m_dir) && (m_gap < T_MIN);
    always @(posedge clk)
        if (!rst_n) begin m_gap <= T_MIN; m_have <= 1'b0; m_dir <= 1'b0; m_run <= 0; end
        else if (cnt_step) begin
            m_gap <= 0; m_have <= 1'b1; m_dir <= cnt_dir;
            if (!m_fast) m_run <= 0; else if (m_run < K_V) m_run <= m_run + 1'b1;
        end else if (m_gap < T_MIN) m_gap <= m_gap + 1'b1;
        else m_run <= 0;
    always @(posedge clk)
        if (live && $past(cnt_step && m_fast && m_run >= K_V - 1)) assert(trip);
    always @(*) begin
        assert(m_gap == iv);
        assert(m_have == have_last);
        assert(!m_have || m_dir == last_dir);
        assert(m_run == fast_run);
    end

    // P7 Workspace: an invalid position or one outside [theta_min, theta_max]
    // sets the latch by the next cycle
    always @(posedge clk)
        if (live && $past(!pos_valid || pos < TH_MIN || pos > TH_MAX)) assert(trip);

    // P8 Energy: B < 0 sets the latch by the next cycle. The bucket gains
    // at most one unit (P_avg dt) per tick and loses at least the work
    // charged, so before a trip the energy counted over any interval T is
    // at most B_max + P_avg T plus one count of work.
    always @(posedge clk)
        if (live && $past(bucket < 0)) assert(trip);
    always @(posedge clk)
        if (live) begin
            assert(bucket <= $past(bucket) + 1);
            if ($past(b_sum) >= B_LO)
                assert(bucket <= $past(bucket) + 1 - $signed({1'b0, $past(w)}));
        end
    // work is charged only when the count goes the way the force pushes
    always @(*) if (!pushes) assert(w == 0);

    // P9 Heartbeat: no edge within T_hb_max, or an edge before T_hb_min,
    // sets the latch by the next cycle (monitor at the top of this section)
    always @(posedge clk)
        if (live && $past(m_hbfault)) assert(trip);
    always @(*) begin
        assert(m_hbq == hb_q);
        assert(m_since == hb_t);
        assert(hb_t >= 1);
    end

    // P10 Sensor health: each SF6 fault sets the latch by the next cycle
    reg [WADC-1:0] m_adc;
    always @(posedge clk)
        if (!rst_n || f_valid) m_adc <= 0; else if (m_adc < T_ADC_TO) m_adc <= m_adc + 1'b1;
    reg [WNF-1:0] m_rail;
    always @(posedge clk)
        if (!rst_n) m_rail <= 0;
        else if (f_valid) begin
            if (!adc_rail) m_rail <= 0; else if (m_rail < N_F) m_rail <= m_rail + 1'b1;
        end
    reg [WRLY-1:0] m_rly;
    always @(posedge clk)
        if (!rst_n || relay_fb == pump_en) m_rly <= 0; else if (m_rly < T_RELAY) m_rly <= m_rly + 1'b1;
    always @(posedge clk)
        if (live) begin
            if ($past(m_adc >= T_ADC_TO))                       assert(trip);  // data-ready missing
            if ($past(f_valid && adc_rail && m_rail >= N_F - 1)) assert(trip);  // ADC at a rail
            if ($past(enc_illegal))                             assert(trip);  // illegal quadrature
            if ($past(pos_mismatch))                            assert(trip);  // abs and inc disagree
            if ($past(m_rly >= T_RELAY))                        assert(trip);  // relay_fb (R3)
            if ($past(!estop_ok))                               assert(trip);  // e-stop open (R5)
        end
    always @(*) begin
        assert(m_adc == adc_t);
        assert(m_rail == rail_cnt);
        assert(m_rly == rly_t);
    end

    // P11 No overflow: every counter and accumulator saturates (the self-test's
    // sums, acc, s_base and s_on, are wide enough never to overflow)
    always @(*) begin
        assert(over_cnt <= N_F);
        assert(rail_cnt <= N_F);
        assert(iv <= T_MIN);
        assert(fast_run <= K_V);
        assert(hb_t <= T_HB_MAX);
        assert(hb_ok_t <= T_ARM);
        assert(adc_t <= T_ADC_TO);
        assert(rly_t <= T_RELAY);
        assert(rel_t <= T_REL);
        assert(settle_t <= T_SETTLE);
        assert(ph_t < PUMP_HALF);
        assert(bucket <= B_HI && bucket >= B_LO);
        assert(cs_t <= T_CAL_SET);
        assert(n_s < N_CAL);
    end

    // P13 Load-cell self-test (deviation D2): the calibration resistor is
    // switched in only while tripped; each reading of the test is taken
    // T_cal_set after its switch, with the resistor in the right state; and
    // a pass needs the step inside its band and the return inside its
    // tolerance
    always @(*) begin
        if (cal_en) assert(trip);
        if (!trip) assert(st == ST_IDLE && !cal_en);
        if (cal_pass) assert(st == ST_IDLE && !cal_en);
        assert(cal_en == (st == ST_ONW || st == ST_ONM));
        if (st == ST_ONM || st == ST_OFFM) assert(cs_t >= T_CAL_SET);
        assert(st <= ST_OFFM);
    end
    always @(posedge clk)
        if (f_past_valid && cal_pass)
            assert($past(st == ST_OFFM && last_sample && cal_ok));

    // P12 Output order: run_sto rises only after the relay pump has run for
    // T_settle; a trip drops both in the same cycle
    reg [WSET-1:0] m_pumped = 0; // consecutive ticks with pump_en, saturates at T_SETTLE
    always @(posedge clk)
        if (!pump_en) m_pumped <= 0; else if (m_pumped < T_SETTLE) m_pumped <= m_pumped + 1'b1;
    always @(*) begin
        if (run_sto) assert(pump_en && m_pumped >= T_SETTLE);
        if (!pump_en) assert(settle_t == 0 && !run_sto);
        if (pump_en) assert(m_pumped == settle_t);
        assert(pump_en == !trip);
    end

    // P14 Force oscillation (deviation D4): the oscillation condition sets
    // the latch by the next cycle; it never holds before N_osc reversals
    // have happened; each reversal is a swing of more than A_osc against the
    // current direction, from the extreme as it has faded (D9), or the other
    // way after T_osc with no reversal (D11)
    reg [7:0] m_nrev = 0;       // reversals since power-on, saturates at 255
    always @(posedge clk)
        if (!rst_n) m_nrev <= 0;
        else if (osc_rev && m_nrev < 255) m_nrev <= m_nrev + 1'b1;
    always @(posedge clk)
        if (live && $past(c_osc)) assert(trip);
    always @(*) begin
        if (c_osc) assert(m_nrev + osc_rev >= N_OSC);
    end
    // D8: a cycle after being tripped, the detector is at rest
    always @(posedge clk)
        if (live && $past(trip))
            assert(osc_up && osc_ext == 0 && osc_opp == 0 && osc_ages == {N_OSC{T_OSC_W}});
    // D9: between samples the extreme holds; at a sample with no reversal it
    // moves to the sample when the sample lies beyond it, and otherwise
    // fades by L_osc towards the sample without passing it
    wire signed [FW+1:0] m_ofdn = osc_ext - L_OSC;
    wire signed [FW+1:0] m_ofup = osc_ext + L_OSC;
    wire signed [FW+1:0] m_oext = !f_valid ? osc_ext
                                : osc_up ? ((f_val > m_ofdn) ? f_val : m_ofdn)
                                         : ((f_val < m_ofup) ? f_val : m_ofup);
    always @(posedge clk)
        if (live && !$past(trip) && !$past(f_valid && osc_main)) assert(osc_ext == $past(m_oext[FW-1:0]));
    // D11: a shadow of the rule before D11. The direction and its extreme
    // follow it whatever is counted the other way, so each of its reversals
    // still counts: D11 can only add reversals and bring a trip forward. A
    // swing the other way counts only after T_osc with no reversal, and then
    // always; the other extreme restarts at each reversal and otherwise fades.
    reg                  m_xup = 1'b1;
    reg signed [FW-1:0]  m_xext = 0;
    wire signed [FW:0]   m_xfall = m_xext - f_val;
    wire signed [FW:0]   m_xrise = f_val - m_xext;
    wire                 m_xrev  = f_valid && !trip && (m_xup ? (m_xfall > A_OSC) : (m_xrise > A_OSC));
    wire signed [FW+1:0] m_xfade = m_xup ? m_xext - L_OSC : m_xext + L_OSC;
    wire signed [FW:0]   m_back  = osc_up ? f_val - osc_opp : osc_opp - f_val;
    always @(posedge clk)
        if (!rst_n || trip) begin
            m_xup <= 1'b1; m_xext <= 0;
        end else if (f_valid) begin
            if (m_xrev)     begin m_xup <= !m_xup; m_xext <= f_val; end
            else if (m_xup) m_xext <= (f_val > m_xfade) ? f_val : m_xfade[FW-1:0];
            else            m_xext <= (f_val < m_xfade) ? f_val : m_xfade[FW-1:0];
        end
    reg [WOS-1:0] m_quiet = T_OSC_W;            // ticks since the last reversal, minus one
    always @(posedge clk)
        if (!rst_n || trip)        m_quiet <= T_OSC_W;
        else if (osc_rev)          m_quiet <= 0;
        else if (m_quiet < T_OSC_W) m_quiet <= m_quiet + 1'b1;
    always @(*) begin
        assert(osc_up == m_xup);
        assert(osc_ext == m_xext);
        assert(m_quiet == osc_ages[0 +: WOS]);
        if (m_xrev) assert(osc_rev);
        if (f_valid && !trip) begin
            if (m_quiet == T_OSC_W && m_back > A_OSC)              assert(osc_rev);
            if (!m_xrev && (m_quiet < T_OSC_W || m_back <= A_OSC)) assert(!osc_rev);
        end else assert(!osc_rev);
    end
    wire signed [FW+1:0] m_opfd = osc_up ? osc_opp + L_OSC : osc_opp - L_OSC;
    wire signed [FW+1:0] m_opn  = !f_valid ? osc_opp
                                : osc_up ? ((f_val < m_opfd) ? f_val : m_opfd)
                                         : ((f_val > m_opfd) ? f_val : m_opfd);
    always @(posedge clk)
        if (live && !$past(trip)) begin
            if ($past(osc_rev)) assert(osc_opp == $past(f_val));
            else                assert(osc_opp == $past(m_opn[FW-1:0]));
        end
    // P11 for SF8: every age saturates, older reversals are never younger,
    // and a slot holds an age only once that many reversals have happened
    genvar gk;
    generate
        for (gk = 0; gk < N_OSC; gk = gk + 1) begin : g_osc_inv
            always @(*) begin
                assert(osc_ages[gk*WOS +: WOS] <= T_OSC);
                if (osc_ages[gk*WOS +: WOS] < T_OSC) assert(m_nrev >= gk + 1);
            end
            if (gk > 0) begin : g_order
                always @(*) assert(osc_ages[(gk-1)*WOS +: WOS] <= osc_ages[gk*WOS +: WOS]);
            end
        end
    endgenerate

    // Power-up state of the monitors, matching the design's
    initial begin
        m_rel = 0; m_btn = 1'b1; m_hbok = 0; m_over = 0; m_gap = T_MIN; m_have = 1'b0;
        m_dir = 1'b0; m_run = 0; m_adc = 0; m_rail = 0; m_rly = 0;
    end

    // Covers: the run state is reachable, each cause trips it from a run,
    // and a reset follows a trip
    reg [1:0] m_runs = 0;
    always @(posedge clk) if (!$past(run_sto) && run_sto && m_runs < 3) m_runs <= m_runs + 1'b1;
    always @(posedge clk) begin
        cover(run_sto);
        cover(m_runs == 2);
        cover(f_past_valid && $past(st == ST_OFFM) && st == ST_IDLE && cal_fail && trip);
        if (f_past_valid && $past(run_sto) && trip) begin
            cover(cause[0]);  cover(cause[1]);  cover(cause[2]);  cover(cause[3]);
            cover(cause[4]);  cover(cause[5]);  cover(cause[6]);  cover(cause[7]);
            cover(cause[8]);  cover(cause[9]);  cover(cause[10]); cover(cause[11]);
        end
    end
`endif
endmodule
`default_nettype wire
