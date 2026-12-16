#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Marcos Lázaro Díaz
"""Derive the guardian's synthesis parameters from the physical limits.

Every value below is a placeholder from the FPGA Guardian specification v0
(section 5, frozen and registered on OSF on 13 November 2026) until the
hazard analysis and the bench fix it. Limits are synthesis parameters, not
run-time registers (specification, section 6), so this script is the single
place where they are set.

Usage:  python3 tools/params.py > rtl/guardian_params.vh
"""
import math

# --- Physical parameters, specification v0 -------------------------------
CLK_HZ = 12_000_000            # guardian clock (section 6: 12 MHz or more)
COUNTS_PER_REV = 16_384        # encoder counts per revolution (>= 16,384)
R_M = 0.35                     # handle radius = link length, m
F_LSB_N = 1 / 256              # force input LSB, N (signed Q7.8, +-128 N)
F_MAX_N = 50.0                 # SF1 force limit, N
N_F = 2                        # SF1 and SF6: consecutive samples
V_MAX_MPS = 1.0                # SF2 handle speed limit, m/s
K_V = 3                        # SF2 consecutive fast counts
WS_DEG = 60.0                  # SF3 workspace, +- degrees about the centre
B_MAX_J = 2.0                  # SF4 energy bucket, J
P_AVG_W = 10.0                 # SF4 refill power, W
HB_MIN_S, HB_MAX_S = 0.25e-3, 3e-3      # SF5 heartbeat window, s
ADC_SPS = 8_000                # load-cell ADC rate (>= 8 kSPS)
ADC_TIMEOUT_SAMPLES = 3        # SF6: data-ready missing for 3 periods
T_RELAY_S = 20e-3              # SF6/R3: relay feedback tolerance (T_drop placeholder)
T_REL_S, T_ARM_S, T_SETTLE_S = 0.100, 0.100, 0.050   # SF7 placeholders
PUMP_HZ = 25_000               # R2 charge-pump drive frequency (design choice)

# Load-cell self-test at every reset (deviation D2): a calibration resistor
# switched across one bridge arm must move the reading by CAL_DF_N +- CAL_BAND
# and the reading must come back within CAL_RET_N once it is switched off
CAL_DF_N = 20.0                # shunt step, N equivalent (set by R_cal and the load cell)
CAL_BAND = 0.20                # accepted step: +- 20 % until measured on the bench
CAL_RET_N = 1.0                # accepted return error, N
CAL_SETTLE_S = 5e-3            # wait after each switch, for the ADC filter
N_CAL = 8                      # samples summed per reading

# SF8 force oscillation (deviation D4): OSC_COUNT reversals of the handle
# force within OSC_WINDOW_S, each a swing of more than OSC_SWING_N from the
# last extreme. Trips on oscillations above 40 Hz with swings over 10 N.
# With no reversal the extreme fades towards the force at OSC_FADE_N_S
# (deviation D9), so only a fast swing counts. Placeholder: in 4 min of
# simulated reaching the largest faded swing was 4.5 N, against 33 to 40
# reversals a minute without the fade; longer runs show rare larger swings
# (D11). The guardian counts from OSC_SETPOINT_N, below the 10 N criterion by
# ten times the ADC noise (0.05 N rms, deviation D10), so that the noise
# cannot hide a swing that meets the criterion. A swing between the two
# counts on the guardian's side only; after OSC_WINDOW_S with no reversal a
# swing either way counts (D11), so an old one cannot leave the guardian a
# reversal behind.
OSC_SWING_N = 10.0
OSC_SETPOINT_N = 9.5
OSC_COUNT = 8
OSC_WINDOW_S = 0.100
OSC_FADE_N_S = 400.0

# Front ends; placeholders until the parts are chosen with the phase 1 order
ABS_BITS = 14                  # absolute encoder, single turn (2^14 = 16,384)
ABS_CENTRE = 8_192             # absolute reading at the workspace centre (bench calibration)
POS_TOL = 8                    # allowed |incremental - absolute|, counts (0.18 deg)
ABS_HZ = 10_000                # absolute readings per second
ABS_TIMEOUT_READINGS = 3       # position invalid after 3 missing readings
ADC_BITS = 24                  # load-cell ADC code width
ADC_FS_N = 200.0               # force at ADC full scale, N (load-cell calibration)
ADC_OFFSET = 0                 # code at zero force (tare)
ADC_RAIL = 16                  # codes from either end that count as a rail

# Widths fixed in rtl/guardian_core.v
FW, PW, BW = 16, 16, 25


def ticks(seconds):
    """Seconds to clock ticks, rounded up so that no timeout is shortened."""
    return math.ceil(seconds * CLK_HZ - 1e-9)


dtheta = 2 * math.pi / COUNTS_PER_REV          # rad per count
omega_max = V_MAX_MPS / R_M                     # rad/s

# SF1: limit in force LSBs
f_max = round(F_MAX_N / F_LSB_N)

# SF2: a count interval shorter than T_MIN ticks means a speed above the limit.
# Rounded up, so "interval < T_MIN" trips at most 0.1 % above the limit.
t_min = ticks(dtheta / omega_max)

# SF3: workspace in counts, rounded towards the centre (stricter)
th_lim = math.floor(WS_DEG / 360 * COUNTS_PER_REV)

# SF4: one energy unit is P_avg x one clock period, so the bucket refills by
# exactly one unit per tick. Work per count per force LSB, in Q16, rounded
# up; the core drops the product's fraction, so the work of a count is
# charged less than one unit below its exact value.
e_unit_j = P_AVG_W / CLK_HZ
b_max = round(B_MAX_J / e_unit_j)
k_w = math.ceil(F_LSB_N * R_M * dtheta / e_unit_j * 2**16)
work_at_fmax_j = F_MAX_N * R_M * dtheta

# SF5, SF6, SF7 and R2 timings
t_hb_min = ticks(HB_MIN_S)
t_hb_max = ticks(HB_MAX_S)
t_adc_to = ADC_TIMEOUT_SAMPLES * math.ceil(CLK_HZ / ADC_SPS)
t_relay = ticks(T_RELAY_S)
t_rel, t_arm, t_settle = ticks(T_REL_S), ticks(T_ARM_S), ticks(T_SETTLE_S)
pump_half = round(CLK_HZ / (2 * PUMP_HZ))

# Load-cell self-test
dcal_min = math.floor(CAL_DF_N * (1 - CAL_BAND) / F_LSB_N)
dcal_max = math.ceil(CAL_DF_N * (1 + CAL_BAND) / F_LSB_N)
dcal_tol = math.ceil(CAL_RET_N / F_LSB_N)
t_cal_set = ticks(CAL_SETTLE_S)
assert CAL_DF_N * (1 + CAL_BAND) < F_MAX_N / 2, "the shunt step must stay well below F_max"

# SF8
assert OSC_SETPOINT_N < OSC_SWING_N, "the setpoint must sit below the criterion"
a_osc = round(OSC_SETPOINT_N / F_LSB_N)            # the guardian's setpoint (D10)
t_osc = ticks(OSC_WINDOW_S)
assert OSC_COUNT >= 2 and 0 < a_osc < 2 ** (FW - 1)
l_osc = round(OSC_FADE_N_S / ADC_SPS / F_LSB_N)    # force LSBs per ADC sample
assert 0 < l_osc < a_osc

# Front ends
t_abs_to = ABS_TIMEOUT_READINGS * math.ceil(CLK_HZ / ABS_HZ)
adc_gain = round(ADC_FS_N / F_LSB_N / 2 ** (ADC_BITS - 1) * 2**16)

# Range checks (assumption A3)
assert 2 ** ABS_BITS == COUNTS_PER_REV, "absolute and incremental channels must share units"
assert PW > ABS_BITS and 0 <= ABS_CENTRE < 2 ** ABS_BITS
assert adc_gain >= 1
assert 0 < f_max < 2 ** (FW - 1), "F_MAX does not fit the force width"
assert 0 < th_lim < 2 ** (PW - 1), "workspace does not fit the position width"
assert 0 < b_max < 2 ** (BW - 2), "B_MAX does not fit the bucket width"
assert 0 < t_hb_min < t_hb_max
assert min(N_F, K_V, t_min, k_w, t_adc_to, t_relay, t_rel, t_arm, t_settle, pump_half) >= 1

out = [
    ("G_CLK_HZ", CLK_HZ, "guardian clock, Hz"),
    ("G_F_MAX", f_max, f"SF1: {F_MAX_N} N in 1/256 N"),
    ("G_N_F", N_F, "SF1, SF6: consecutive samples"),
    ("G_T_MIN", t_min, f"SF2: ticks per count at {V_MAX_MPS} m/s on {R_M} m"),
    ("G_K_V", K_V, "SF2: consecutive fast counts"),
    ("G_TH_MIN", -th_lim, f"SF3: -{WS_DEG} deg in counts"),
    ("G_TH_MAX", th_lim, f"SF3: +{WS_DEG} deg in counts"),
    ("G_B_MAX", b_max, f"SF4: {B_MAX_J} J in units of {e_unit_j:.4e} J"),
    ("G_K_W", k_w, f"SF4: work per count per force LSB, Q16 (F_max: {work_at_fmax_j:.4f} J per count)"),
    ("G_T_HB_MIN", t_hb_min, f"SF5: {HB_MIN_S * 1e3} ms"),
    ("G_T_HB_MAX", t_hb_max, f"SF5: {HB_MAX_S * 1e3} ms"),
    ("G_T_ADC_TO", t_adc_to, f"SF6: {ADC_TIMEOUT_SAMPLES} samples at {ADC_SPS} SPS"),
    ("G_T_RELAY", t_relay, f"SF6/R3: {T_RELAY_S * 1e3} ms"),
    ("G_T_REL", t_rel, f"SF7: {T_REL_S * 1e3} ms released before a reset"),
    ("G_T_ARM", t_arm, f"SF7: {T_ARM_S * 1e3} ms of valid heartbeat"),
    ("G_T_SETTLE", t_settle, f"SF7: {T_SETTLE_S * 1e3} ms from relay to STO"),
    ("G_PUMP_HALF", pump_half, f"R2: half period of the {PUMP_HZ} Hz pump drive"),
    ("G_N_CAL", N_CAL, "self-test: samples summed per reading"),
    ("G_T_CAL_SET", t_cal_set, f"self-test: {CAL_SETTLE_S * 1e3} ms after each switch"),
    ("G_DCAL_MIN", dcal_min, f"self-test: step at least {CAL_DF_N * (1 - CAL_BAND)} N"),
    ("G_DCAL_MAX", dcal_max, f"self-test: step at most {CAL_DF_N * (1 + CAL_BAND)} N"),
    ("G_DCAL_TOL", dcal_tol, f"self-test: return within {CAL_RET_N} N"),
    ("G_A_OSC", a_osc, f"SF8: counts swings of more than {OSC_SETPOINT_N} N (criterion {OSC_SWING_N} N, D10)"),
    ("G_N_OSC", OSC_COUNT, "SF8: reversals"),
    ("G_T_OSC", t_osc, f"SF8: within {OSC_WINDOW_S * 1e3} ms"),
    ("G_L_OSC", l_osc, f"SF8: the extreme fades {l_osc} LSB per sample ({l_osc * F_LSB_N * ADC_SPS} N/s)"),
    ("G_ABS_BITS", ABS_BITS, "absolute encoder bits, single turn"),
    ("G_ABS_CENTRE", ABS_CENTRE, "absolute reading at the workspace centre"),
    ("G_POS_TOL", POS_TOL, "SF6: allowed |incremental - absolute|, counts"),
    ("G_T_ABS_TO", t_abs_to, f"SF3: {ABS_TIMEOUT_READINGS} missing readings at {ABS_HZ} Hz"),
    ("G_ADC_BITS", ADC_BITS, "load-cell ADC code width"),
    ("G_ADC_OFFSET", ADC_OFFSET, "ADC code at zero force"),
    ("G_ADC_GAIN", adc_gain, f"force LSBs per code, Q16 ({ADC_FS_N} N at full scale)"),
    ("G_ADC_RAIL", ADC_RAIL, "SF6: codes from either end that count as a rail"),
]

print("// SPDX-License-Identifier: Apache-2.0")
print("// Copyright 2026 Marcos Lázaro Díaz")
print("// Generated by tools/params.py -- do not edit by hand.")
print("// Placeholders from specification v0 until the hazard analysis fixes them.")
for name, value, comment in out:
    print(f"`define {name:<12} {value:<10} // {comment}")
