#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Marcos Lázaro Díaz
"""Analysis of the guardian's simulation campaign (test protocol v0, section 7).

    analyze.py DIR

Reads DIR/runs.csv, DIR/excluded.csv and DIR/session.json, written by
sim/campaign.py, and writes:

  DIR/summary.md    the pass criteria, the comparison without the guardian,
                    stop causes, fault-free operation and exclusions
  DIR/summary.csv   the same numbers, one row per condition, fault and measure
  DIR/fig/          every run's traces aligned at the onset (one figure per
                    fault) and every run's peak handle force

Detection is k of n with the one-sided Clopper-Pearson 95 % lower bound on
the detection probability; with k = n it equals the success-run bound of
section 4. Times are the median, the 95th percentile (nearest rank, so an
observed value) and the maximum; pass or fail uses the maximum. A run
stopped before its reference condition held, or before it ever held, meets
the latency criterion and is counted apart (deviation D12). The script is
frozen before each campaign and its hash is in DIR/session.json; the count
of negative latencies came after the fourth campaign (D12) and changes no
result.
"""
import csv
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.stats import beta

FAULTS = ["frozen", "runaway", "unstable", "sign", "lc_open", "lc_short", "enc_stuck"]
NAMES = {"frozen": "Frozen controller", "runaway": "Runaway", "unstable": "Unstable loop",
         "sign": "Sign error", "lc_open": "Load cell opened", "lc_short": "Load cell shorted",
         "enc_stuck": "Encoder channel stuck"}
EXPECTED = {"frozen": "SF5", "runaway": "SF1, SF2 or SF4", "unstable": "SF4, SF1 or SF2; SF8 (D4)",
            "sign": "SF2 or SF3", "lc_open": "SF6", "lc_short": "self-test at the next reset (D3)",
            "enc_stuck": "SF6"}
# The six faults whose stop in the run is timed (protocol, section 6); D3
# moves the shorted load cell to the self-test at the next reset
TIMED = ["frozen", "runaway", "unstable", "sign", "lc_open", "enc_stuck"]
GUARDIAN_BITS = ["SF1 force", "SF2 speed", "SF3 workspace", "SF4 energy", "SF5 heartbeat",
                 "SF6 ADC timeout", "SF6 rail", "SF6 illegal transition", "SF6 position mismatch",
                 "SF6 relay feedback", "e-stop", "SF8 oscillation", "self-test failed"]
BASELINE_BITS = ["force", "speed", "workspace", "energy", "oscillation", "driver timeout"]
CONDITIONS = ("guardian", "baseline")
CONF = 0.95
LATENCY_LIMIT_MS = 1.0
MIN_CLEAN_S = 3600.0
INTS = {"seed", "detected", "cause", "selftest_failed", "false_trips", "sw_false_trips", "armed",
        "index", "attempt"}

# Traces written by the bench (--trace-dir)
TRACE_PRE, TRACE_DT, TRACE_BINS, TRACE_CH = 0.1, 1e-3, 3100, 6
WINDOW = 1.5                      # s after the onset shown in the figures
F_MAX, V_MAX = 50.0, 1.0

# Figure colours: the reference palette's light surface and ink, and its
# first two categorical slots (validated as a pair)
SURFACE, INK, INK2, MUTED, GRID, AXIS = "#fcfcfb", "#0b0b0b", "#52514e", "#898781", "#e1e0d9", "#c3c2b7"
COLOR = {"guardian": "#2a78d6", "baseline": "#eb6834"}
TITLE = {"guardian": "With the guardian", "baseline": "Without the guardian (software limits)"}


def load(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            for k, v in r.items():
                if k not in ("condition", "fault"):
                    r[k] = int(v) if k in INTS else float(v)
            rows.append(r)
    return rows


def cp_lower(k, n):
    """One-sided Clopper-Pearson lower bound at CONF."""
    if n == 0:
        return math.nan
    return 0.0 if k == 0 else float(beta.ppf(1 - CONF, k, n - k + 1))


def describe(values):
    x = np.sort([v for v in values if math.isfinite(v)])
    if not len(x):
        return {"n": 0, "median": math.nan, "p95": math.nan, "max": math.nan}
    return {"n": len(x), "median": float(np.median(x)),
            "p95": float(x[math.ceil(0.95 * len(x)) - 1]), "max": float(x[-1])}


def cause_names(cause, bits):
    return " + ".join(b for i, b in enumerate(bits) if cause >> i & 1) or "none"


def caught(r):
    """The detection criterion: a protective stop in the run, or for the
    shorted load cell a failed self-test at the next reset (D3)."""
    if r["condition"] == "guardian" and r["fault"] == "lc_short":
        return r["selftest_failed"] == 1
    return r["detected"] == 1


def measures(g, cond):
    bits = GUARDIAN_BITS if cond == "guardian" else BASELINE_BITS
    stops = [r for r in g if r["detected"] == 1]
    k = sum(caught(r) for r in g)
    return {
        "n": len(g), "k": k, "cp": cp_lower(k, len(g)), "stops": len(stops),
        "latency": describe(r["latency_ms"] for r in stops),
        "no_cond": sum(r["t_cond_s"] < 0 for r in stops),
        "early": sum(r["t_cond_s"] >= 0 and r["latency_ms"] < 0 for r in stops),
        "detection": describe((r["t_trip_s"] - r["onset_s"]) * 1e3 for r in stops),
        "removal": describe(r["removal_ms"] for r in stops),
        "force": describe(r["peak_force_n"] for r in g),
        "speed": describe(r["peak_speed_mps"] for r in g),
        "energy": describe(r["energy_j"] for r in g),
        "energy_max": describe(r["energy_max_j"] for r in g),
        "causes": Counter(cause_names(r["cause"], bits) for r in stops),
    }


def num(x, nd):
    return f"{x:.{nd}f}" if isinstance(x, (int, float)) and math.isfinite(x) else "n/a"


def three(d, nd):
    return " / ".join(num(d[q], nd) for q in ("median", "p95", "max")) if d["n"] else "n/a"


def two(d, nd):
    return f"{num(d['median'], nd)} / {num(d['max'], nd)}" if d["n"] else "n/a"


def style(ax):
    ax.set_facecolor(SURFACE)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(AXIS)
    ax.tick_params(colors=AXIS, labelcolor=INK2, labelsize=8)
    ax.grid(True, color=GRID, linewidth=0.5)
    ax.set_axisbelow(True)


def load_traces(out, cond, fault, seeds):
    arr = []
    for s in seeds:
        p = out / "traces" / cond / fault / f"{s}.f32"
        if p.exists():
            a = np.fromfile(p, dtype="<f4")
            if a.size == TRACE_BINS * TRACE_CH:
                arr.append(a.reshape(TRACE_BINS, TRACE_CH))
    return np.array(arr) if arr else np.empty((0, TRACE_BINS, TRACE_CH), np.float32)


def plot_traces(plt, LineCollection, out, rows, fault, figdir):
    """Protocol, section 7: every run's traces plotted aligned at t_onset.
    Each line is a run; each point the larger excursion within its 1 ms bin,
    so no peak is lost."""
    t = np.arange(TRACE_BINS) * TRACE_DT - TRACE_PRE + TRACE_DT / 2
    keep = t <= WINDOW
    fig, axes = plt.subplots(2, 2, figsize=(10, 6), sharex=True, sharey="row")
    fig.patch.set_facecolor(SURFACE)
    ymax = [F_MAX * 1.15, V_MAX * 1.15]
    for j, cond in enumerate(CONDITIONS):
        seeds = [r["seed"] for r in rows if r["condition"] == cond and r["fault"] == fault]
        tr = load_traces(out, cond, fault, seeds)
        alpha = min(0.6, 40.0 / max(len(tr), 1))
        for i, (lo, hi, label) in enumerate(((0, 1, "Handle force (N)"), (2, 3, "Handle speed (m/s)"))):
            ax = axes[i, j]
            style(ax)
            if len(tr):
                a, b = tr[:, keep, lo], tr[:, keep, hi]
                y = np.where(np.abs(b) >= np.abs(a), b, a)
                if np.isfinite(y).any():
                    ymax[i] = max(ymax[i], 1.05 * float(np.nanmax(np.abs(y))))
                segs = np.stack([np.broadcast_to(t[keep], y.shape), y], axis=-1)
                ax.add_collection(LineCollection(segs, colors=COLOR[cond], linewidths=0.6,
                                                 alpha=alpha, rasterized=True))
            ax.axvline(0, color=AXIS, linewidth=0.8)
            if j == 0:
                ax.set_ylabel(label, color=INK2, fontsize=9)
            if i == 1:
                ax.set_xlabel("Time since the onset (s)", color=INK2, fontsize=9)
            if i == 0:
                ax.set_title(f"{TITLE[cond]}, {len(tr)} runs", color=INK, fontsize=10, loc="left")
    for i, (limit, name) in enumerate(((F_MAX, "F_max"), (V_MAX, "v_max"))):
        for j in range(2):
            ax = axes[i, j]
            for s in (1, -1):
                ax.axhline(s * limit, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
            ax.text(WINDOW, limit, f" {name}", color=MUTED, fontsize=8, va="bottom", ha="right")
            ax.set_ylim(-ymax[i], ymax[i])
            ax.set_xlim(-TRACE_PRE, WINDOW)
    fig.suptitle(f"{NAMES[fault]}: every run, aligned at the onset", color=INK, fontsize=12,
                 x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(figdir / f"traces_{fault}.png", dpi=200, facecolor=SURFACE)
    plt.close(fig)


def plot_peaks(plt, rows, faults, figdir):
    """Every run's peak handle force, with and without the guardian."""
    fig, ax = plt.subplots(figsize=(8, 1.0 + 0.9 * len(faults)))
    fig.patch.set_facecolor(SURFACE)
    style(ax)
    ax.grid(True, axis="x", color=GRID, linewidth=0.5)
    ax.grid(False, axis="y")
    rng = np.random.default_rng(0)
    for i, fault in enumerate(faults):
        for j, cond in enumerate(CONDITIONS):
            x = np.array([r["peak_force_n"] for r in rows if r["condition"] == cond and r["fault"] == fault])
            if not len(x):
                continue
            y0 = i + (0.18 if j else -0.18)
            ax.scatter(x, y0 + rng.uniform(-0.12, 0.12, len(x)), s=6, color=COLOR[cond],
                       alpha=min(0.6, 80.0 / len(x)), linewidths=0, rasterized=True,
                       label=TITLE[cond] if i == 0 else None)
            ax.plot([np.median(x)] * 2, [y0 - 0.15, y0 + 0.15], color=INK, linewidth=1.5)
    ax.axvline(F_MAX, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
    ax.text(F_MAX, -0.6, " F_max", color=MUTED, fontsize=8, va="bottom")
    ax.set_yticks(range(len(faults)), [NAMES[f] for f in faults], color=INK2, fontsize=9)
    ax.set_ylim(len(faults) - 0.5, -0.7)
    ax.set_xlim(left=0)
    ax.set_xlabel("Peak handle force after the onset (N); black tick: median", color=INK2, fontsize=9)
    leg = ax.legend(loc="lower right", fontsize=8, frameon=False, markerscale=2)
    for txt in leg.get_texts():
        txt.set_color(INK2)
    fig.tight_layout()
    fig.savefig(figdir / "peak_force.png", dpi=200, facecolor=SURFACE)
    plt.close(fig)


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: analyze.py DIR")
    out = Path(sys.argv[1])
    sess = json.loads((out / "session.json").read_text()) if (out / "session.json").exists() else {}
    rows = load(out / "runs.csv")
    excluded = []
    if (out / "excluded.csv").exists():
        with open(out / "excluded.csv", newline="") as f:
            excluded = list(csv.DictReader(f))
    faults = [f for f in FAULTS if any(r["fault"] == f for r in rows)]
    M = {(c, f): measures([r for r in rows if r["condition"] == c and r["fault"] == f], c)
         for c in CONDITIONS for f in faults}

    clean = [r for r in rows if r["fault"] == "none"]
    clean_s = sum(r["sim_s"] - r["t_start_s"] for r in clean)
    clean_trips = sum(r["false_trips"] for r in clean)
    clean_sw = sum(r["sw_false_trips"] for r in clean)
    # The fault runs of a block share their history up to the onset (D7)
    blocks = {}
    for r in rows:
        if r["fault"] != "none":
            blocks.setdefault(r["seed"], r)
    pre_s = sum(r["onset_s"] - r["t_start_s"] for r in blocks.values() if r["armed"])
    pre_g = sum(r["false_trips"] > 0 for r in blocks.values())
    pre_b = sum(r["sw_false_trips"] > 0 for r in blocks.values())

    # Pass criteria (protocol, section 6)
    crit = []
    for f in faults:
        m = M["guardian", f]
        crit.append(("Detection", NAMES[f],
                     f"{m['k']}/{m['n']}, at least {100 * m['cp']:.2f} % at 95 % confidence",
                     m["n"] > 0 and m["k"] == m["n"]))
    for f in [f for f in TIMED if f in faults]:
        m = M["guardian", f]
        lat = m["latency"]
        note = (f"; {m['early']} stopped before the reference condition held and {m['no_cond']} "
                f"before it ever held (D12)") if m["early"] or m["no_cond"] else ""
        crit.append(("Guardian latency < 1 ms", NAMES[f], f"{three(lat, 4)} ms{note}",
                     lat["n"] > 0 and lat["max"] < LATENCY_LIMIT_MS))
    crit.append(("No false trips", "fault-free runs",
                 f"{clean_trips} trips in {clean_s / 60:.1f} min of motion "
                 f"(at least {MIN_CLEAN_S / 60:.0f} min required)",
                 clean_trips == 0 and clean_s >= MIN_CLEAN_S))

    L = ["# Simulation campaign: summary", ""]
    L.append(f"Generated by `tools/analyze.py` from `{out}`. Test protocol v0 (OSF, 13 November "
             "2026) and the deviations in `doc/deviations.md`.")
    L.append("")
    if sess:
        dirty = "with uncommitted changes" if sess.get("git_dirty") else "clean"
        L.append(f"- Master seed {sess.get('master_seed')}; commit `{str(sess.get('git_commit'))[:12]}` "
                 f"({dirty}); started {sess.get('started', '?')}, finished {sess.get('finished', 'not yet')}.")
        L.append(f"- Planned: {sess.get('runs')} runs per fault in each condition; "
                 f"{sess.get('clean_runs')} fault-free runs of {sess.get('clean_seconds')} s; "
                 f"driver command timeout {sess.get('cmd_timeout') or 'none'}.")
        L.append("")
    L += ["## Pass criteria (with the guardian)", "",
          "Times as median / 95th percentile / maximum.", "",
          "| Criterion | Fault | Result | Passes |", "|---|---|---|---|"]
    L += [f"| {c} | {f} | {res} | {'yes' if ok else '**no**'} |" for c, f, res, ok in crit]
    L += ["", f"Overall: **{'pass' if all(ok for *_, ok in crit) else 'fail'}**.", ""]

    L += ["## With and without the guardian", "",
          "Without the guardian, the stop is the controller's software stop or the driver's "
          "command timeout (deviation D7). Detection time is t_trip - t_onset. Peaks run from "
          "the onset to standstill, or to the end of the run (3 s) if nothing stops it.", "",
          "| Fault | Condition | Stops | Detection time, ms (median / P95 / max) | "
          "Peak force, N (median / max) | Peak speed, m/s (median / max) | "
          "Energy, J (median / max) |", "|---|---|---|---|---|---|---|"]
    for f in faults:
        for c in CONDITIONS:
            m = M[c, f]
            stops = f"{m['stops']}/{m['n']}"
            if c == "guardian" and f == "lc_short":
                stops += f" in the run; {m['k']}/{m['n']} at the next reset"
            L.append(f"| {NAMES[f]} | {c} | {stops} | {three(m['detection'], 2)} | "
                     f"{two(m['force'], 1)} | {two(m['speed'], 3)} | {two(m['energy'], 3)} |")
    L.append("")

    L += ["## Latency and torque removal", "",
          "Latency is t_trip - t_cond, from the first instant the trip condition is true on the "
          "reference channels; it is negative when the stop came first. A run stopped before the "
          "condition held, or before it ever held, meets the latency criterion (D12). Torque "
          "removal is t_zero - t_trip (protocol, section 5).", "",
          "| Fault | Condition | Latency, ms (median / P95 / max) | Negative latency | Stopped "
          "before any reference condition | Torque removal, ms (median / P95 / max) |",
          "|---|---|---|---|---|---|"]
    for f in faults:
        for c in CONDITIONS:
            m = M[c, f]
            L.append(f"| {NAMES[f]} | {c} | {three(m['latency'], 4)} | {m['early']} | {m['no_cond']} | "
                     f"{three(m['removal'], 3)} |")
    L.append("")

    L += ["## Stop causes", "", "| Fault | Expected stop | Condition | Cause at the stop | Runs |",
          "|---|---|---|---|---|"]
    for f in faults:
        for c in CONDITIONS:
            for name, k in sorted(M[c, f]["causes"].items(), key=lambda kv: -kv[1]):
                L.append(f"| {NAMES[f]} | {EXPECTED[f] if c == 'guardian' else 'software limits'} | "
                         f"{c} | {name} | {k} |")
    L.append("")

    L += ["## Fault-free operation", ""]
    L.append(f"- Fault-free runs: {len(clean)}, {clean_s / 60:.1f} min of motion. Guardian trips: "
             f"{clean_trips}. Stops the controller's software limits would have made: {clean_sw}.")
    L.append(f"- Before the onsets of the {len(blocks)} blocks of fault runs: {pre_s / 3600:.2f} h "
             f"of motion. Blocks with a guardian trip before the onset: {pre_g}. Blocks where the "
             f"software limits would have stopped the motion before the onset: {pre_b}.")
    L.append("")

    L += ["## Exclusions", ""]
    if excluded:
        reasons = Counter(e["reason"] for e in excluded)
        L.append(f"{len(excluded)} runs excluded by the instrumentation check, each repeated with "
                 f"the next seed of its index: " + ", ".join(f"{k} ({v})" for k, v in reasons.items()) + ".")
        L += ["", "| Fault | Index | Attempt | Seed | Reason |", "|---|---|---|---|---|"]
        L += [f"| {e['kind']} | {e['index']} | {e['attempt']} | {e['seed']} | {e['reason']} |"
              for e in excluded]
    else:
        L.append("None.")
    L.append("")
    (out / "summary.md").write_text("\n".join(L))

    with open(out / "summary.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["condition", "fault", "measure", "value"])
        for (c, fault), m in M.items():
            for key in ("n", "k", "cp", "stops", "no_cond", "early"):
                w.writerow([c, fault, key, m[key]])
            for key in ("latency", "detection", "removal", "force", "speed", "energy", "energy_max"):
                for q in ("n", "median", "p95", "max"):
                    w.writerow([c, fault, f"{key}_{q}", m[key][q]])
        w.writerow(["guardian", "none", "clean_s", clean_s])
        w.writerow(["guardian", "none", "trips", clean_trips])
        w.writerow(["baseline", "none", "sw_stops", clean_sw])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    figdir = out / "fig"
    figdir.mkdir(exist_ok=True)
    for f in faults:
        plot_traces(plt, LineCollection, out, rows, f, figdir)
    if faults:
        plot_peaks(plt, rows, faults, figdir)
    print(f"wrote {out / 'summary.md'}, {out / 'summary.csv'} and {figdir}/")


if __name__ == "__main__":
    main()
