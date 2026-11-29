#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Marcos Lázaro Díaz
"""Simulation campaign of the FPGA guardian (test protocol v0, sections 4 and 5).

    campaign.py --out DIR --master-seed N [--runs 1000] [--clean-runs 16]
                [--clean-seconds 240] [--jobs 8] [--cmd-timeout 0]
                [--allow-dirty] [--poweroff]

The fault runs go in blocks (deviation D7). One bench invocation per block
runs the history up to the onset once, then branches into every fault, with
and without the guardian, so that the fourteen runs of a block share the
same history up to the fault. Each block has its own seed, so the 1,000
blocks give 1,000 runs per fault and condition. The fault-free runs go
first, as they are the longest. Writes:

  DIR/session.json   master seed, commit, hashes of the code and of the
                     bench binary, settings, start and end times
  DIR/seeds.csv      every job's seed, derived from the master seed and
                     written before the first run
  DIR/runs.csv       one line per run: index, attempt, then the bench's line
  DIR/excluded.csv   jobs excluded by the instrumentation check
  DIR/traces/        the bench's 1 ms traces around the onset
  DIR/progress.log

The campaign can be stopped (Ctrl-C) and started again with the same
command: finished jobs are kept. The exclusion check never looks at the
outcome (protocol, section 7): a job is excluded only if the bench failed or
timed out, printed the wrong lines, or never armed. An excluded job is
repeated with the next seed of its index, at most MAX_ATTEMPTS times.
"""
import argparse
import csv
import hashlib
import json
import os
import platform
import shutil
import signal
import subprocess
import sys
import threading
import time
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BENCH = ROOT / "sim" / "build" / "bench"
FAULTS = ["frozen", "runaway", "unstable", "sign", "lc_open", "lc_short", "enc_stuck"]
CONDITIONS = ("guardian", "baseline")
MAX_ATTEMPTS = 3
BLOCK_TIMEOUT_S = 900                 # a block takes well under a minute
HASHED = ["rtl/sync2.v", "rtl/quad_decoder.v", "rtl/pos_tracker.v", "rtl/adc_front.v",
          "rtl/guardian_core.v", "rtl/guardian_top.v", "rtl/guardian_params.vh",
          "tools/params.py", "sim/bench.cpp", "sim/campaign.py", "tools/analyze.py",
          "sim/build/bench"]

_procs = set()
_lock = threading.Lock()
_stopping = threading.Event()


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def git(*args):
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True).stdout.strip()


def job_seed(master, kind, index, attempt):
    """A job's seed, from the master seed alone (protocol, section 4)."""
    d = hashlib.sha256(f"{master}/{kind}/{index}/{attempt}".encode()).digest()
    return int.from_bytes(d[:8], "little") >> 1


def fmt(seconds):
    if seconds != seconds or seconds == float("inf"):
        return "?"
    m = int(seconds) // 60
    return f"{m // 60}h{m % 60:02d}m"


def cpu_model():
    try:
        with open("/proc/cpuinfo") as f:
            for line in f:
                if line.startswith("model name"):
                    return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return platform.processor()


def session_info(args):
    verilator = shutil.which("verilator")
    version = (subprocess.run([verilator, "--version"], capture_output=True, text=True).stdout.strip()
               if verilator else "unknown")
    return {
        "protocol": "Guardian Bench test protocol v0, registered on OSF on 2026-11-13: "
                    "simulation campaign; deviations in doc/deviations.md",
        "master_seed": args.master_seed,
        "runs": args.runs,
        "faults": FAULTS,
        "clean_runs": args.clean_runs,
        "clean_seconds": args.clean_seconds,
        "cmd_timeout": args.cmd_timeout,
        "git_commit": git("rev-parse", "HEAD"),
        "git_branch": git("rev-parse", "--abbrev-ref", "HEAD"),
        "git_dirty": bool(git("status", "--porcelain", "--untracked-files=no")),
        "hashes": {p: sha256(ROOT / p) for p in HASHED},
        "verilator": version,
        "host": {"cpu": cpu_model(), "cores": os.cpu_count(), "os": platform.platform(),
                 "python": platform.python_version()},
    }


def run_one(kind, index, attempt, seed, args, header, traces):
    """Runs one bench invocation; returns (reason to exclude or None, rows,
    end of stderr). Never looks at the outcome."""
    if kind == "none":
        cmd = [str(BENCH), "none", str(seed), repr(args.clean_seconds)]
        expect = {("guardian", "none")}
        timeout = 20 * args.clean_seconds + 600
    else:
        cmd = [str(BENCH), "block", str(seed), "--trace-dir", str(traces)]
        expect = {(c, f) for f in FAULTS for c in CONDITIONS}
        timeout = BLOCK_TIMEOUT_S
    if args.cmd_timeout > 0:
        cmd += ["--cmd-timeout", repr(args.cmd_timeout)]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                         start_new_session=True)
    with _lock:
        _procs.add(p)
    try:
        out, err = p.communicate(timeout=timeout)
        code = p.returncode
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
        out, err = p.communicate()
        code = "timeout"
    finally:
        with _lock:
            _procs.discard(p)
    if _stopping.is_set():
        return "stopped", [], ""
    rows, reason = [], None
    if code != 0:
        reason = f"exit {code}"
    else:
        rows = [line.split(",") for line in out.splitlines() if line.strip()]
        got = [(r[0], r[1]) for r in rows if len(r) == len(header)]
        if len(got) != len(rows) or len(rows) != len(expect) or set(got) != expect:
            reason = "wrong output"
        elif any(r[header.index("armed")] != "1" for r in rows):
            reason = "never armed"
    return reason, rows, err.strip()[-300:]


def main():
    ap = argparse.ArgumentParser(description="Simulation campaign of the FPGA guardian "
                                             "(test protocol v0, sections 4 and 5).")
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--master-seed", required=True, type=int)
    ap.add_argument("--runs", type=int, default=1000,
                    help="blocks, so runs per fault and condition (default 1000)")
    ap.add_argument("--clean-runs", type=int, default=16, help="fault-free runs (default 16)")
    ap.add_argument("--clean-seconds", type=float, default=240.0,
                    help="motion time of each fault-free run in s (default 240; 16 x 240 s = 64 min)")
    ap.add_argument("--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--cmd-timeout", type=float, default=0.0,
                    help="the driver's command timeout in s; 0 = none (default: driver not chosen)")
    ap.add_argument("--allow-dirty", action="store_true",
                    help="allow uncommitted changes: dry runs only, as the log could not name the code")
    ap.add_argument("--poweroff", action="store_true", help="power the computer off at the end")
    args = ap.parse_args()

    if not BENCH.exists():
        sys.exit("build the bench first: make sim")
    header = subprocess.run([str(BENCH), "header"], capture_output=True, text=True,
                            check=True).stdout.strip().split(",")
    info = session_info(args)
    if info["git_dirty"] and not args.allow_dirty:
        sys.exit("uncommitted changes: commit first, so that the session log names the code "
                 "(or pass --allow-dirty for a dry run)")
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    sess_path = out / "session.json"
    if sess_path.exists():
        old = json.loads(sess_path.read_text())
        for key in ("master_seed", "runs", "faults", "clean_runs", "clean_seconds",
                    "cmd_timeout", "hashes"):
            if old.get(key) != info[key]:
                sys.exit(f"{out} was started with a different {key}; use another --out")
        old.setdefault("resumed", []).append(utc_now())
        info = old
    else:
        info["started"] = utc_now()
        info["command"] = sys.argv
    sess_path.write_text(json.dumps(info, indent=2) + "\n")

    # Seeds, fixed before the first run (protocol, section 4: Seeds)
    jobs = [("none", i) for i in range(args.clean_runs)] + [("block", i) for i in range(args.runs)]
    seeds_path = out / "seeds.csv"
    if not seeds_path.exists():
        with open(seeds_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["kind", "index", "attempt", "seed"])
            for kind, index in jobs:
                for attempt in range(MAX_ATTEMPTS):
                    w.writerow([kind, index, attempt, job_seed(args.master_seed, kind, index, attempt)])

    traces = out / "traces"
    for c in CONDITIONS:
        for fault in FAULTS:
            (traces / c / fault).mkdir(parents=True, exist_ok=True)

    runs_path, excl_path = out / "runs.csv", out / "excluded.csv"
    done = set()
    if runs_path.exists():
        with open(runs_path, newline="") as f:
            done = {("none" if r["fault"] == "none" else "block", int(r["index"]))
                    for r in csv.DictReader(f)}
    else:
        runs_path.write_text(",".join(["index", "attempt"] + header) + "\n")
    next_attempt = {}
    if excl_path.exists():
        with open(excl_path, newline="") as f:
            for r in csv.DictReader(f):
                key = (r["kind"], int(r["index"]))
                next_attempt[key] = max(next_attempt.get(key, 0), int(r["attempt"]) + 1)
    else:
        excl_path.write_text("kind,index,attempt,seed,reason,stderr\n")

    todo = [(k, i) for k, i in jobs if (k, i) not in done]
    total = len(jobs)
    log = open(out / "progress.log", "a")

    def say(msg):
        line = f"[{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}] {msg}"
        print(line, flush=True)
        log.write(line + "\n")
        log.flush()

    say(f"{total - len(todo)}/{total} jobs already done ({args.clean_runs} fault-free runs and "
        f"{args.runs} blocks of {2 * len(FAULTS)} fault runs); {len(todo)} to run on {args.jobs} "
        f"cores; master seed {args.master_seed}, commit {info['git_commit'][:12]}"
        f"{' with uncommitted changes' if info['git_dirty'] else ''}")

    def on_term(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)

    ex = ThreadPoolExecutor(max_workers=args.jobs)
    pending = {}

    def submit(kind, index, attempt):
        seed = job_seed(args.master_seed, kind, index, attempt)
        fut = ex.submit(run_one, kind, index, attempt, seed, args, header, traces)
        pending[fut] = (kind, index, attempt, seed)

    for kind, index in todo:
        submit(kind, index, next_attempt.get((kind, index), 0))

    n_done, n_excl, n_failed, n_new = total - len(todo), 0, 0, 0
    t0, last = time.monotonic(), 0.0
    try:
        with open(runs_path, "a", newline="") as runs_f, open(excl_path, "a", newline="") as excl_f:
            runs_w, excl_w = csv.writer(runs_f), csv.writer(excl_f)
            while pending:
                finished, _ = wait(list(pending), return_when=FIRST_COMPLETED)
                for fut in finished:
                    kind, index, attempt, seed = pending.pop(fut)
                    reason, rows, err = fut.result()
                    if reason:
                        n_excl += 1
                        excl_w.writerow([kind, index, attempt, seed, reason, err.replace("\n", " | ")])
                        excl_f.flush()
                        say(f"excluded {kind} #{index} (seed {seed}): {reason}")
                        if attempt + 1 < MAX_ATTEMPTS:
                            submit(kind, index, attempt + 1)
                        else:
                            n_failed += 1
                            say(f"gave up on {kind} #{index} after {MAX_ATTEMPTS} attempts")
                        continue
                    for r in rows:
                        runs_w.writerow([index, attempt] + r)
                    runs_f.flush()
                    n_done += 1
                    n_new += 1
                now = time.monotonic()
                if now - last > 60 or not pending:
                    last = now
                    rate = n_new / (now - t0)
                    left = (total - n_done) / rate if rate > 0 else float("nan")
                    say(f"{n_done}/{total} jobs, {n_excl} excluded, "
                        f"{fmt(now - t0)} so far, about {fmt(left)} left")
    except KeyboardInterrupt:
        _stopping.set()
        ex.shutdown(wait=False, cancel_futures=True)
        with _lock:
            for p in list(_procs):
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        say(f"stopped at {n_done}/{total}; run the same command again to continue")
        sys.exit(130)
    ex.shutdown(wait=True)

    info = json.loads(sess_path.read_text())
    info["finished"] = utc_now()
    info["jobs_done"] = n_done
    info["gave_up"] = n_failed
    sess_path.write_text(json.dumps(info, indent=2) + "\n")
    say("campaign done" if n_failed == 0 else f"campaign done; {n_failed} jobs could not be completed")
    subprocess.run([sys.executable, str(ROOT / "tools" / "analyze.py"), str(out)])
    if args.poweroff:
        say("powering off")
        subprocess.run("sudo -n poweroff 2>/dev/null || systemctl poweroff", shell=True)


if __name__ == "__main__":
    main()
