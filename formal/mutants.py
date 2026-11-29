#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Marcos Lázaro Díaz
"""Mutation check of the formal properties.

    python3 formal/mutants.py [NAME ...]        or: make mutants

Each entry breaks the safety core on purpose. The bounded check of
formal/guardian_core.sby (task bmc: short timers, with the SF8 window cut to
6 ticks so that a quiet detector is reached within its depth) must fail on
every copy; a copy that passes means a property is too weak. The copies are
built in formal/mutants/NAME/, which git ignores. Needs sby on the PATH (the
Makefile target sets it). The output gives, for each copy, the checks meant to
catch it and the line of the assertion that bmc reports first.
"""
import os
import re
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WORK = ROOT / "formal" / "mutants"
TIMEOUT_S = 1800

# name: (the check meant to catch it, text in rtl/guardian_core.v, replacement)
MUTANTS = {
    "force_not_latched": ("P5", "c_hb, c_energy, c_ws, c_speed, c_force};",
                          "c_hb, c_energy, c_ws, c_speed, 1'b0};"),
    "sto_high_on_trip": ("P1", "pump_en <= 1'b0; run_sto <= 1'b0; pump <= 1'b0; settle_t <= 0; ph_t <= 0;",
                         "pump_en <= 1'b0; pump <= 1'b0; settle_t <= 0; ph_t <= 0;"),
    "reset_skips_selftest": ("P4, P13", "wire valid_reset = trip && cal_pass && arm_ok;",
                             "wire valid_reset = trip && start;"),
    "selftest_always_passes": ("P13", "cal_pass <= cal_ok; cal_fail <= !cal_ok;",
                               "cal_pass <= 1'b1; cal_fail <= 1'b0;"),
    "osc_not_latched": ("P14", "wire [11:0] c_vec = {c_osc, c_estop,",
                        "wire [11:0] c_vec = {1'b0, c_estop,"),
    "osc_without_swing": ("P14, D11", "wire osc_main  = osc_up ? (osc_fall > A_OSC) : (osc_rise > A_OSC);",
                          "wire osc_main  = osc_up ? (osc_fall > 0) : (osc_rise > 0);"),
    "osc_not_at_rest": ("D8, D11", "        if (!rst_n || trip) begin\n            osc_up <= 1'b1; osc_ext <= 0; osc_opp <= 0;",
                        "        if (!rst_n) begin\n            osc_up <= 1'b1; osc_ext <= 0; osc_opp <= 0;"),
    "extreme_no_fade": ("D9, D11", "wire signed [FW:0]   osc_faded = osc_up ? osc_ext - L_OSC : osc_ext + L_OSC;",
                        "wire signed [FW:0]   osc_faded = osc_up ? osc_ext - 0 : osc_ext + 0;"),
    "extreme_fades_every_tick": ("D9, D11", "            if (f_valid) begin\n                if (osc_main) begin",
                                 "            if (!f_valid) osc_ext <= osc_next;\n            if (f_valid) begin\n                if (osc_main) begin"),
    "never_forgets": ("D11", "wire osc_quiet = osc_ages[0 +: WOS] == T_OSC_W;", "wire osc_quiet = 1'b0;"),
    "always_free": ("D11", "wire osc_quiet = osc_ages[0 +: WOS] == T_OSC_W;", "wire osc_quiet = 1'b1;"),
    "free_turns_direction": ("D11", "                    osc_opp <= osc_free ? f_val : osc_onext;",
                             "                    if (osc_free) osc_up <= !osc_up;\n                    osc_opp <= osc_free ? f_val : osc_onext;"),
    "free_moves_extreme": ("D11", "                    osc_ext <= osc_next;\n",
                           "                    osc_ext <= osc_free ? f_val : osc_next;\n"),
    "other_extreme_no_fade": ("D11", "osc_opp <= osc_free ? f_val : osc_onext;",
                              "osc_opp <= osc_free ? f_val : osc_opp;"),
    "other_extreme_no_restart": ("D11", "osc_up <= !osc_up; osc_ext <= f_val; osc_opp <= f_val;",
                                 "osc_up <= !osc_up; osc_ext <= f_val;"),
    "wrong_sign_back": ("D11", "wire signed [FW:0] osc_back = osc_up ? f_val - osc_opp : osc_opp - f_val;",
                        "wire signed [FW:0] osc_back = f_val - osc_opp;"),
}


def run(name):
    check, old, new = MUTANTS[name]
    src = (ROOT / "rtl" / "guardian_core.v").read_text()
    if src.count(old) != 1:
        return name, check, "error: the text to break is not found exactly once", ""
    d = WORK / name
    if d.exists():
        shutil.rmtree(d)
    (d / "rtl").mkdir(parents=True)
    (d / "formal").mkdir()
    (d / "rtl" / "guardian_core.v").write_text(src.replace(old, new))
    shutil.copy(ROOT / "rtl" / "guardian_params.vh", d / "rtl")
    sby = (ROOT / "formal" / "guardian_core.sby").read_text()
    if sby.count("-set T_OSC 20") != 1:
        return name, check, "error: the SF8 window is not set in the bmc task", ""
    (d / "formal" / "guardian_core.sby").write_text(sby.replace("-set T_OSC 20", "-set T_OSC 6"))
    try:
        r = subprocess.run(["sby", "-f", "guardian_core.sby", "bmc"], cwd=d / "formal",
                           capture_output=True, text=True, timeout=TIMEOUT_S)
    except subprocess.TimeoutExpired:
        return name, check, "timeout", ""
    log = r.stdout + r.stderr
    line = re.search(r"Assert failed in guardian_core: \S*guardian_core\.v:(\d+)", log)
    if "DONE (FAIL" in log:
        return name, check, "caught", f"at line {line.group(1)}" if line else ""
    if "DONE (PASS" in log:
        return name, check, "NOT CAUGHT", ""
    tail = log.strip().splitlines()[-1] if log.strip() else "no output"
    return name, check, "error", tail


def main():
    names = sys.argv[1:] or list(MUTANTS)
    unknown = [n for n in names if n not in MUTANTS]
    if unknown:
        sys.exit("unknown mutant(s): " + ", ".join(unknown))
    with ThreadPoolExecutor(max_workers=min(len(names), os.cpu_count() or 4)) as ex:
        results = list(ex.map(run, names))
    width = max(len(n) for n in names)
    for name, check, result, where in results:
        print(f"{name:<{width}}  {check:<9} {result} {where}".rstrip())
    missed = [r for r in results if r[2] != "caught"]
    print(f"{len(results) - len(missed)} of {len(results)} broken copies caught")
    sys.exit(1 if missed else 0)


if __name__ == "__main__":
    main()
