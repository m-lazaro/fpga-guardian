#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Marcos Lázaro Díaz
"""Numbers, tables and figures for preprint 0, generated from the campaigns.

    paper.py [RESULTS_DIR] [OUT_DIR]

Reads the four campaigns' runs.csv (written by sim/campaign.py) through the
frozen analysis in tools/analyze.py, and the logs of the SF8 diagnostic in
RESULTS_DIR/diag-d10, and writes, into OUT_DIR (default paper/generated):

  numbers.tex             one macro per number quoted in the text
  tab_campaigns.tex       the four campaigns against the criteria
  tab_detection.tex       detection per fault and campaign, with the bound
  tab_latency.tex         latency per timed fault, fourth campaign
  tab_baseline.tex        with and without the guardian, fourth campaign
  tab_synthesis.tex       resources and maximum frequency from make synth
  fig_latency.pdf         latency per timed fault in the fourth campaign,
                          and the unstable loop in all four campaigns
  fig_traces_<fault>.pdf  every run's traces aligned at the onset
  fig_sf8.pdf             SF8 in the third campaign's late unstable-loop run,
                          from the diagnostic copy of the bench

Nothing here changes the analysis: it formats what analyze.py computes. The
one addition is the false-trip rate bound, which is exploratory (it is not
in the registered protocol) and is labelled so in the text.
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze as A  # noqa: E402

ROOT = HERE.parent
# Campaign, results folder, macro word, design change it introduced
CAMPAIGNS = [("First", "campaign", "One", "none"),
             ("Second", "campaign-d9", "Two", "D9"),
             ("Third", "campaign-d10", "Three", "D10"),
             ("Fourth", "campaign-d11", "Four", "D11")]
FINAL = "Four"
# One-sided 95 % upper bound on a Poisson rate with no events: -ln(0.05)
ZERO_EVENT_UPPER = -math.log(1 - A.CONF)

WHITE, INK, INK2, MUTED, GRID, AXIS = "#ffffff", A.INK, A.INK2, A.MUTED, A.GRID, A.AXIS
COLOR = A.COLOR
COL_W, PAGE_W = 3.5, 7.16          # IEEE column and page widths (in)
DIAG = "diag-d10"                  # SF8 diagnostic run on the third campaign's code


def fmt(x, nd):
    if not math.isfinite(x):
        return "n/a"
    if abs(x) < 0.5 * 10 ** -nd:
        x = 0.0                       # no "-0.00"
    return f"{x:,.{nd}f}"


def exact(x):
    """A late latency, to two decimals (the simulated values are not halfway
    cases, so the rounding is unambiguous)."""
    return fmt(x, 2)


def load_campaign(d):
    rows = A.load(d / "runs.csv")
    faults = [f for f in A.FAULTS if any(r["fault"] == f for r in rows)]
    M = {(c, f): A.measures([r for r in rows if r["condition"] == c and r["fault"] == f], c)
         for c in A.CONDITIONS for f in faults}
    clean = [r for r in rows if r["fault"] == "none"]
    blocks = {}
    for r in rows:
        if r["fault"] != "none":
            blocks.setdefault(r["seed"], r)
    late = {f: sorted(r["latency_ms"] for r in rows
                      if r["condition"] == "guardian" and r["fault"] == f and r["detected"] == 1
                      and r["latency_ms"] >= A.LATENCY_LIMIT_MS)
            for f in A.TIMED if f in faults}
    sess = json.loads((d / "session.json").read_text()) if (d / "session.json").exists() else {}
    return {
        "rows": rows, "faults": faults, "M": M, "n_runs": len(rows), "n_blocks": len(blocks),
        "clean_n": len(clean), "clean_s": sum(r["sim_s"] - r["t_start_s"] for r in clean),
        "clean_trips": sum(r["false_trips"] for r in clean),
        "pre_s": sum(r["onset_s"] - r["t_start_s"] for r in blocks.values() if r["armed"]),
        "pre_trips": sum(r["false_trips"] > 0 for r in blocks.values()),
        "late": late, "started": str(sess.get("started", ""))[:10],
    }


def verdict(c):
    M = c["M"]
    det = all(M["guardian", f]["k"] == M["guardian", f]["n"] > 0 for f in c["faults"])
    lat = all(M["guardian", f]["latency"]["max"] < A.LATENCY_LIMIT_MS
              for f in A.TIMED if f in c["faults"])
    clean = c["clean_trips"] == 0 and c["clean_s"] >= A.MIN_CLEAN_S
    return det and lat and clean


def macros(C):
    out = {}
    four = C[FINAL]
    M = four["M"]
    out["RunsPerCampaign"] = f"{four['n_runs']:,}"
    out["Blocks"] = f"{four['n_blocks']:,}"
    out["Branches"] = str(2 * len(four["faults"]))
    out["NumFaults"] = str(len(four["faults"]))
    out["RunsPerFault"] = f"{M['guardian', 'frozen']['n']:,}"
    out["CleanRuns"] = str(four["clean_n"])
    out["CleanMinutes"] = fmt(four["clean_s"] / 60, 0)
    out["PreOnsetHours"] = fmt(four["pre_s"] / 3600, 2)
    out["DetectionBound"] = fmt(100 * min(M["guardian", f]["cp"] for f in four["faults"]), 2)
    timed = [f for f in A.TIMED if f in four["faults"]]
    out["FinalMaxLatency"] = fmt(max(M["guardian", f]["latency"]["max"] for f in timed), 2)
    out["FinalUnstableMax"] = fmt(M["guardian", "unstable"]["latency"]["max"], 2)
    for _, _, word, _ in CAMPAIGNS:
        late = C[word]["late"].get("unstable", [])
        out[f"Late{word}"] = str(len(late))
        out[f"LateList{word}"] = ", ".join(exact(x) for x in late) or "none"
        out[f"Started{word}"] = C[word]["started"]
    hours_clean = four["clean_s"] / 3600
    hours_all = (four["clean_s"] + four["pre_s"]) / 3600
    out["FalseTripBoundClean"] = fmt(ZERO_EVENT_UPPER / hours_clean, 1)
    out["FalseTripBoundAll"] = fmt(ZERO_EVENT_UPPER / hours_all, 1)
    g, b = M["guardian", "frozen"], M["baseline", "frozen"]
    out["FrozenStopsBaseline"] = f"{b['stops']:,}"
    out["FrozenPeakGuardian"] = fmt(g["force"]["max"], 1)
    out["FrozenPeakBaseline"] = fmt(b["force"]["max"], 1)
    out["FrozenEnergyBaseline"] = fmt(b["energy"]["max"], 1)
    for f, word in (("runaway", "Runaway"), ("sign", "Sign")):
        out[f"Energy{word}Guardian"] = fmt(M["guardian", f]["energy"]["median"], 2)
        out[f"Energy{word}Baseline"] = fmt(M["baseline", f]["energy"]["median"], 2)
        out[f"Removal{word}Guardian"] = fmt(M["guardian", f]["removal"]["median"], 2)
        out[f"Removal{word}Baseline"] = fmt(M["baseline", f]["removal"]["median"], 2)
        out[f"Det{word}Guardian"] = fmt(M["guardian", f]["detection"]["median"], 2)
        out[f"Det{word}Baseline"] = fmt(M["baseline", f]["detection"]["median"], 2)
        out[f"NoCond{word}Baseline"] = f"{M['baseline', f]['no_cond']:,}"
        # The text says these two faults stop by SF2, or by SF3 when the link
        # reaches the workspace limit first; any other cause must change it
        causes = M["guardian", f]["causes"]
        assert set(causes) <= {"SF2 speed", "SF3 workspace"}, causes
        out[f"Cause{word}Speed"] = f"{causes.get('SF2 speed', 0):,}"
        out[f"Cause{word}Workspace"] = f"{causes.get('SF3 workspace', 0):,}"
    out["EarlyEncoder"] = str(M["guardian", "enc_stuck"]["early"])
    out["EarlyUnstable"] = str(M["guardian", "unstable"]["early"])
    out["NoCondUnstable"] = str(M["guardian", "unstable"]["no_cond"])
    for k in out:
        assert k.isalpha(), k
    return out


def write_numbers(out, path):
    L = ["% Generated by tools/paper.py; do not edit by hand."]
    L += [f"\\newcommand{{\\{k}}}{{{v}}}" for k, v in out.items()]
    path.write_text("\n".join(L) + "\n")


def tab_campaigns(C, path):
    L = ["% Generated by tools/paper.py; do not edit by hand.",
         "\\begin{tabular}{@{}lllll@{}}", "\\toprule",
         "Campaign & Change & Unstable loop over 1\\,ms & Max.\\ latency, other faults & Verdict \\\\",
         "\\midrule"]
    for name, _, word, change in CAMPAIGNS:
        c = C[word]
        M = c["M"]
        late = c["late"].get("unstable", [])
        late_s = f"{len(late)} of {M['guardian', 'unstable']['n']:,}"
        if late:
            late_s += " (" + ", ".join(exact(x) for x in late) + "\\,ms)"
        others = max(M["guardian", f]["latency"]["max"] for f in A.TIMED
                     if f in c["faults"] and f != "unstable")
        L.append(f"{name} ({c['started']}) & {change} & {late_s} & {fmt(others, 2)}\\,ms & "
                 f"{'pass' if verdict(c) else 'fail'} \\\\")
    L += ["\\bottomrule", "\\end{tabular}"]
    path.write_text("\n".join(L) + "\n")


def tab_detection(C, path):
    L = ["% Generated by tools/paper.py; do not edit by hand.",
         "\\begin{tabular}{@{}l" + "c" * len(CAMPAIGNS) + "c@{}}", "\\toprule",
         "Fault & " + " & ".join(n for n, *_ in CAMPAIGNS) + " & Lower bound \\\\", "\\midrule"]
    four = C[FINAL]
    for f in four["faults"]:
        cells = []
        for _, _, word, _ in CAMPAIGNS:
            m = C[word]["M"]["guardian", f]
            cells.append(f"{m['k']:,}/{m['n']:,}")
        bound = min(C[word]["M"]["guardian", f]["cp"] for _, _, word, _ in CAMPAIGNS)
        name = A.NAMES[f] + ("$^{a}$" if f == "lc_short" else "")
        L.append(f"{name} & " + " & ".join(cells) + f" & {fmt(100 * bound, 2)}\\,\\% \\\\")
    L += ["\\bottomrule", "\\end{tabular}"]
    path.write_text("\n".join(L) + "\n")


def tab_latency(C, path):
    four = C[FINAL]
    L = ["% Generated by tools/paper.py; do not edit by hand.",
         "\\begin{tabular}{@{}lrrrrr@{}}", "\\toprule",
         "Fault & Median & P95 & Max. & Neg. & Never \\\\", "\\midrule"]
    for f in [f for f in A.TIMED if f in four["faults"]]:
        m = four["M"]["guardian", f]
        lat = m["latency"]
        L.append(f"{A.NAMES[f]} & {fmt(lat['median'], 4)} & {fmt(lat['p95'], 4)} & "
                 f"{fmt(lat['max'], 4)} & {m['early']} & {m['no_cond']} \\\\")
    L += ["\\bottomrule", "\\end{tabular}"]
    path.write_text("\n".join(L) + "\n")


def tab_baseline(C, path):
    four = C[FINAL]
    L = ["% Generated by tools/paper.py; do not edit by hand.",
         "\\begin{tabular}{@{}llrrrrr@{}}", "\\toprule",
         "Fault & Condition & Stops & Detection time (ms) & Peak force (N) & Peak speed (m/s) & "
         "Energy (J) \\\\", "\\midrule"]
    for i, f in enumerate(four["faults"]):
        for c in A.CONDITIONS:
            m = four["M"][c, f]
            det = (f"{fmt(m['detection']['median'], 2)} / {fmt(m['detection']['max'], 2)}"
                   if m["detection"]["n"] else "--")
            stops = f"{m['stops']:,}/{m['n']:,}"
            if c == "guardian" and f == "lc_short":
                stops += "$^{a}$"
            name = A.NAMES[f] if c == "guardian" else ""
            cond = "guardian" if c == "guardian" else "software"
            L.append(f"{name} & {cond} & {stops} & {det} & "
                     f"{fmt(m['force']['median'], 1)} / {fmt(m['force']['max'], 1)} & "
                     f"{fmt(m['speed']['median'], 2)} / {fmt(m['speed']['max'], 2)} & "
                     f"{fmt(m['energy']['median'], 2)} / {fmt(m['energy']['max'], 2)} \\\\")
        if i < len(four["faults"]) - 1:
            L.append("\\addlinespace")
    L += ["\\bottomrule", "\\end{tabular}"]
    path.write_text("\n".join(L) + "\n")


def tab_synthesis(syn, path):
    """Resources and maximum frequency from the place-and-route reports of
    `make synth` (12 MHz target)."""
    import re
    cols = []
    for part, rep, stat, key, unit in (("iCE40 HX8K", "ice40_report.json", "ice40_stat.txt",
                                        "ICESTORM_LC", "LCs"),
                                       ("ECP5 25F", "ecp5_report.json", "ecp5_stat.txt",
                                        "TRELLIS_COMB", "LUTs")):
        if not (syn / rep).exists():
            print(f"skipping the synthesis table: no {syn / rep} (run make synth)")
            return []
        r = json.loads((syn / rep).read_text())
        u = r["utilization"]
        text = (syn / stat).read_text()
        ff = sum(int(n) for n, _ in re.findall(r"^\s*(\d+)\s+(SB_DFF\w*|TRELLIS_FF)\s*$", text, re.M))
        used, avail = u[key]["used"], u[key]["available"]
        cols.append({"part": part, "logic": f"{used:,} {unit}",
                     "share": f"{fmt(100 * used / avail, 1)}\\,\\% of {avail:,}",
                     "ff": f"{ff:,}", "mult": str(u.get("MULT18X18D", {}).get("used", 0)),
                     "io": str((u.get("SB_IO") or u.get("TRELLIS_IO"))["used"]),
                     "fmax": fmt(max(v["achieved"] for v in r["fmax"].values()), 1),
                     "word": part[:3].capitalize(), "pct": fmt(100 * used / avail, 1)})
    L = ["% Generated by tools/paper.py; do not edit by hand.",
         "\\begin{tabular}{@{}lrr@{}}", "\\toprule",
         " & " + " & ".join(c["part"] for c in cols) + " \\\\", "\\midrule"]
    for label, key in (("Logic used", "logic"), ("Share of the device", "share"),
                       ("Flip-flops", "ff"), ("Multipliers", "mult"), ("I/O pins", "io"),
                       ("$f_{max}$ (MHz)", "fmax")):
        L.append(f"{label} & " + " & ".join(c[key] for c in cols) + " \\\\")
    L += ["\\bottomrule", "\\end{tabular}"]
    path.write_text("\n".join(L) + "\n")
    return cols


def paper_style(plt):
    plt.rcParams.update({"font.size": 8, "axes.titlesize": 8, "axes.labelsize": 8,
                         "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7,
                         "pdf.fonttype": 42, "axes.edgecolor": AXIS, "axes.labelcolor": INK2,
                         "xtick.color": AXIS, "ytick.color": AXIS, "text.color": INK})


def axis(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.tick_params(labelcolor=INK2)
    ax.grid(True, axis="x", color=GRID, linewidth=0.5)
    ax.set_axisbelow(True)


def fig_latency(plt, C, path):
    """(a) Every timed fault's latencies in the fourth campaign; (b) the unstable
    loop's latencies in all four campaigns. The dashed line is the 1 ms
    criterion. In (a), runs that stopped more than 0.15 ms before the reference
    condition are counted at the left edge; (b) leaves out every run that
    stopped before it, and neither shows the runs in which it never held."""
    rng = np.random.default_rng(0)
    fig, (a, b) = plt.subplots(1, 2, figsize=(PAGE_W, 2.5), gridspec_kw={"width_ratios": [1.15, 1]})
    four = C[FINAL]
    timed = [f for f in A.TIMED if f in four["faults"]]
    lo, hi = -0.15, 1.15
    for i, f in enumerate(timed):
        x = np.array([r["latency_ms"] for r in four["rows"] if r["condition"] == "guardian"
                      and r["fault"] == f and r["detected"] == 1 and r["t_cond_s"] >= 0])
        shown = x[x >= lo]
        a.scatter(shown, i + rng.uniform(-0.25, 0.25, len(shown)), s=3, color=COLOR["guardian"],
                  alpha=0.35, linewidths=0, rasterized=True)
        below = int((x < lo).sum())
        if below:
            a.text(lo + 0.01, i - 0.32, f"{below} earlier", fontsize=6, color=MUTED, va="center")
    a.axvline(A.LATENCY_LIMIT_MS, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
    a.text(A.LATENCY_LIMIT_MS, -0.75, "1 ms criterion", fontsize=6, color=MUTED, ha="right")
    a.set_yticks(range(len(timed)), [A.NAMES[f] for f in timed])
    a.set_ylim(len(timed) - 0.5, -0.9)
    a.set_xlim(lo, hi)
    a.set_xlabel("Guardian latency, fourth campaign (ms)")
    a.set_title("(a)", loc="left")
    axis(a)
    words = [w for _, _, w, _ in CAMPAIGNS]
    for i, (name, _, word, _) in enumerate(CAMPAIGNS):
        x = np.array([r["latency_ms"] for r in C[word]["rows"] if r["condition"] == "guardian"
                      and r["fault"] == "unstable" and r["detected"] == 1 and r["t_cond_s"] >= 0])
        x = x[x >= 0]
        late = x >= A.LATENCY_LIMIT_MS
        y = i + rng.uniform(-0.25, 0.25, len(x))
        b.scatter(x[~late], y[~late], s=3, color=COLOR["guardian"], alpha=0.35, linewidths=0,
                  rasterized=True)
        b.scatter(x[late], y[late], s=14, color=COLOR["baseline"], linewidths=0, zorder=3)
    b.axvline(A.LATENCY_LIMIT_MS, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
    b.set_yticks(range(len(words)), [f"{n} campaign" for n, *_ in CAMPAIGNS])
    b.set_ylim(len(words) - 0.5, -0.9)
    b.set_xlim(left=0)
    b.set_xlabel("Unstable-loop latency (ms)")
    b.set_title("(b)", loc="left")
    axis(b)
    fig.tight_layout()
    fig.savefig(path, facecolor=WHITE, metadata={"CreationDate": None})
    plt.close(fig)


def fig_traces(plt, LineCollection, d, rows, fault, path):
    """Protocol, section 7: every run's traces aligned at the onset (handle
    force and speed, with and without the guardian), as in analyze.py but
    sized for the page and saved as PDF."""
    t = np.arange(A.TRACE_BINS) * A.TRACE_DT - A.TRACE_PRE + A.TRACE_DT / 2
    keep = t <= A.WINDOW
    fig, axes = plt.subplots(2, 2, figsize=(PAGE_W, 3.6), sharex=True, sharey="row")
    ymax = [A.F_MAX * 1.15, A.V_MAX * 1.15]
    for j, cond in enumerate(A.CONDITIONS):
        seeds = [r["seed"] for r in rows if r["condition"] == cond and r["fault"] == fault]
        tr = A.load_traces(d, cond, fault, seeds)
        alpha = min(0.6, 40.0 / max(len(tr), 1))
        for i, (lo, hi, label) in enumerate(((0, 1, "Handle force (N)"), (2, 3, "Handle speed (m/s)"))):
            ax = axes[i, j]
            for s in ("top", "right"):
                ax.spines[s].set_visible(False)
            ax.grid(True, color=GRID, linewidth=0.5)
            ax.set_axisbelow(True)
            if len(tr):
                lo_v, hi_v = tr[:, keep, lo], tr[:, keep, hi]
                y = np.where(np.abs(hi_v) >= np.abs(lo_v), hi_v, lo_v)
                if np.isfinite(y).any():
                    ymax[i] = max(ymax[i], 1.05 * float(np.nanmax(np.abs(y))))
                segs = np.stack([np.broadcast_to(t[keep], y.shape), y], axis=-1)
                ax.add_collection(LineCollection(segs, colors=COLOR[cond], linewidths=0.5,
                                                 alpha=alpha, rasterized=True))
            ax.axvline(0, color=AXIS, linewidth=0.8)
            if j == 0:
                ax.set_ylabel(label)
            if i == 1:
                ax.set_xlabel("Time since the onset (s)")
            if i == 0:
                title = "With the guardian" if cond == "guardian" else "Software limits only"
                ax.set_title(f"{title}, {len(tr):,} runs", loc="left")
    for i, (limit, name) in enumerate(((A.F_MAX, "$F_{max}$"), (A.V_MAX, "$v_{max}$"))):
        for j in range(2):
            ax = axes[i, j]
            for s in (1, -1):
                ax.axhline(s * limit, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
            ax.text(A.WINDOW, limit, f" {name}", color=MUTED, fontsize=7, va="bottom", ha="right")
            ax.set_ylim(-ymax[i], ymax[i])
            ax.set_xlim(-A.TRACE_PRE, A.WINDOW)
    fig.tight_layout()
    fig.savefig(path, facecolor=WHITE, dpi=300, metadata={"CreationDate": None})
    plt.close(fig)


def sf8_late_run(d):
    """The third campaign's late unstable-loop run, as the diagnostic copy of
    the bench (D10's code) reproduced it. ev/ holds, for 115 runs, the
    reversals each detector counted from the start of the motion; run497.csv
    holds every sample of both detectors from 0.2 s before the onset in the
    late run. Rows: R (reference) or G (guardian), time (s), force (N),
    direction before the sample (1 rising), extreme (N), reversal (1), and
    whether the oscillation condition held."""
    late = []
    for out in sorted((d / "ev").glob("*.out")):
        for p in csv.reader(out.read_text().splitlines()):
            if (len(p) > 9 and p[0] == "guardian" and p[1] == "unstable"
                    and float(p[9]) >= A.LATENCY_LIMIT_MS):
                late.append((out, float(p[4]), float(p[7]), float(p[8])))
    assert len(late) == 1, f"{d}/ev: expected one late run, found {len(late)}"
    out, onset, t_cond, t_trip = late[0]
    with open(out.with_suffix(".csv"), newline="") as f:
        pre = [r for r in csv.reader(f) if r[0] in ("R", "G") and float(r[1]) < onset]
    with open(d / "run497.csv", newline="") as f:
        full = [r for r in csv.reader(f) if r[0] in ("R", "G")]
    assert abs(float(full[0][1]) - (onset - 0.2)) < 2e-4, "run497.csv is not the late run"
    # The reversal that only the guardian counted: no reference reversal within 10 ms
    only = [r for r in pre if r[0] == "G" and not any(
        q[0] == "R" and abs(float(q[1]) - float(r[1])) < 0.01 for q in pre)]
    assert len(only) == 1, f"expected one reversal counted by the guardian alone, found {len(only)}"
    return {"onset": onset, "t_cond": t_cond, "t_trip": t_trip, "pre": pre,
            "R": [r for r in full if r[0] == "R"], "G": [r for r in full if r[0] == "G"],
            "only_t": float(only[0][1]) - onset,
            "only_swing": abs(float(only[0][2]) - float(only[0][4])),
            "only_before": onset - float(only[0][1])}


def fig_sf8(plt, L, path):
    """(a) The direction of the last swing each detector counted, around the
    only reversals before the onset; (b) the oscillation, with the reversals
    each detector counted, numbered, the reference condition and the trip."""
    onset = L["onset"]
    fig, (a, b) = plt.subplots(2, 1, figsize=(COL_W, 3.6), gridspec_kw={"height_ratios": [1, 2]})
    pre = L["pre"]
    t0 = min(float(r[1]) for r in pre) - onset - 0.02
    t1 = max(float(r[1]) for r in pre) - onset + 0.06
    a.axvline(L["only_t"], color=GRID, linewidth=3, zorder=0)
    for kind, name, color, y0, dy in (("R", "Reference", INK, 1.0, 0.45),
                                      ("G", "Guardian", COLOR["guardian"], 0.0, -0.45)):
        ev = [r for r in pre if r[0] == kind]
        s = 1 if ev[0][3] == "1" else -1
        ts, ss = [t0], [s]
        for r in ev:
            s = -s
            ts.append(float(r[1]) - onset)
            ss.append(s)
            swing = abs(float(r[2]) - float(r[4]))
            a.text(ts[-1] + 0.002, y0 + dy, f"{swing:.2f} N", fontsize=6, color=color, va="center")
        ts.append(t1)
        ss.append(s)
        a.step(ts, y0 + 0.25 * np.array(ss), where="post", color=color, linewidth=1.0)
        a.text(t1 - 0.002, y0 + 0.25 * s + 0.06, "rising" if s > 0 else "falling", fontsize=6,
               color=color, va="bottom", ha="right")
    a.text(L["only_t"] + 0.002, 1.45, "not counted", fontsize=6, color=MUTED, va="center")
    a.set_yticks([1.0, 0.0], ["Reference", "Guardian"])
    a.set_ylim(-0.75, 1.75)
    a.set_xlim(t0, t1)
    a.set_xlabel("Time since the onset (s)")
    a.set_title("(a)", loc="left")
    axis(a)

    R, G = L["R"], L["G"]
    tr = (np.array([float(r[1]) for r in R]) - onset) * 1e3
    fr = np.array([float(r[2]) for r in R])
    tg = (np.array([float(r[1]) for r in G]) - onset) * 1e3
    fg = np.array([float(r[2]) for r in G])
    rev_r = tr[np.array([r[5] == "1" for r in R])]
    rev_g = tg[np.array([r[5] == "1" for r in G])]
    tc, tt = (L["t_cond"] - onset) * 1e3, (L["t_trip"] - onset) * 1e3
    x0, x1 = rev_r[0] - 8.5, tt + 2.5
    kr, kg = (tr >= x0) & (tr <= x1), (tg >= x0) & (tg <= x1)
    b.plot(tr[kr], fr[kr], color=INK, linewidth=0.8, label="Exact force (reference)")
    b.plot(tg[kg], fg[kg], color=COLOR["guardian"], linewidth=0.8, label="Guardian's reading")
    top = float(np.abs(fr[kr]).max())
    for ys, ts, color, name in ((1.62 * top, rev_r, INK, "Reference"),
                                (1.28 * top, rev_g, COLOR["guardian"], "Guardian")):
        ts = ts[ts <= tt + 1e-6]          # up to the trip
        b.plot(ts, np.full(len(ts), ys), linestyle="none", marker="|", markersize=6, color=color)
        for i, t in enumerate(ts, 1):
            b.text(t, ys + 0.07 * top, str(i), fontsize=5.5, color=color, ha="center", va="bottom")
        b.text(x0 + 0.3, ys, name, fontsize=6, color=color, va="center")
    y = -1.32 * top
    b.vlines(tc, y, 1.12 * top, color=INK, linewidth=0.7, linestyle=(0, (4, 3)))
    b.vlines(tt, y, 1.12 * top, color=COLOR["guardian"], linewidth=0.8)
    b.annotate("", xy=(tt, y), xytext=(tc, y), arrowprops={"arrowstyle": "<->", "color": MUTED,
               "linewidth": 0.6, "shrinkA": 0, "shrinkB": 0})
    b.text(tc - 0.3, y, "criterion", fontsize=6, color=INK, ha="right", va="center")
    b.text(tt + 0.3, y, "trip", fontsize=6, color=COLOR["guardian"], ha="left", va="center")
    b.text((tc + tt) / 2, y - 0.08 * top, f"{tt - tc:.2f} ms", fontsize=6, color=MUTED,
           ha="center", va="top")
    step = 10 if top < 40 else 20
    b.set_yticks(np.arange(-step * (top // step), top + 1e-9, step))
    b.set_xlim(x0, x1)
    b.set_ylim(-1.62 * top, 1.9 * top)
    b.set_xlabel("Time since the onset (ms)")
    b.set_ylabel("Handle force (N)")
    b.set_title("(b)", loc="left")
    b.legend(loc="lower left", frameon=False, fontsize=6, handlelength=1.5)
    axis(b)
    fig.tight_layout()
    fig.savefig(path, facecolor=WHITE, metadata={"CreationDate": None})
    plt.close(fig)


def main():
    results = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "results"
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else ROOT / "paper" / "generated"
    out.mkdir(parents=True, exist_ok=True)
    C = {word: load_campaign(results / folder) for _, folder, word, _ in CAMPAIGNS}
    numbers = macros(C)
    late = sf8_late_run(results / DIAG)
    numbers["DiagOnlySwing"] = fmt(late["only_swing"], 2)
    numbers["DiagOnlyBefore"] = fmt(late["only_before"], 2)
    tab_campaigns(C, out / "tab_campaigns.tex")
    tab_detection(C, out / "tab_detection.tex")
    tab_latency(C, out / "tab_latency.tex")
    tab_baseline(C, out / "tab_baseline.tex")
    for c in tab_synthesis(ROOT / "syn" / "build", out / "tab_synthesis.tex"):
        numbers[f"Syn{c['word']}Share"] = c["pct"]
        numbers[f"Syn{c['word']}Fmax"] = c["fmax"]
    write_numbers(numbers, out / "numbers.tex")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    paper_style(plt)
    fig_latency(plt, C, out / "fig_latency.pdf")
    final_dir = results / dict((w, f) for _, f, w, _ in CAMPAIGNS)[FINAL]
    for f in C[FINAL]["faults"]:
        fig_traces(plt, LineCollection, final_dir, C[FINAL]["rows"], f, out / f"fig_traces_{f}.pdf")
    fig_sf8(plt, late, out / "fig_sf8.pdf")
    print(f"wrote numbers, tables and figures to {out}/")


if __name__ == "__main__":
    main()
