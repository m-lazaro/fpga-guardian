# FPGA Guardian: the four simulation campaigns of preprint 0

Raw results of the closed-loop simulation campaigns reported in *An Independent, Formally Verified FPGA Safety Monitor for a Rehabilitation Robot: Design and Preregistered Fault-Injection Simulation* (preprint 0), and the logs of the diagnostic behind its Fig. 5. Each campaign ran the guardian's RTL (Verilator) inside a model of a single-joint rehabilitation robot bench, under the test protocol registered on OSF on 13 November 2026 and the deviations logged in the repository's `doc/deviations.md`.

| File | Campaign | Started | Includes deviations up to | Verdict |
|---|---|---|---|---|
| `campaign1_2026-11-18_D8.zip` | First | 2026-11-18 | D8 | fail: unstable-loop latency |
| `campaign2_2026-11-20_D9.zip` | Second | 2026-11-20 | D9 | fail: unstable-loop latency |
| `campaign3_2026-11-22_D10.zip` | Third | 2026-11-22 | D10 | fail: unstable-loop latency |
| `campaign4_2026-11-27_D11.zip` | Fourth | 2026-11-27 | D11 | pass |

Each campaign has 1,000 blocks of 14 runs (seven faults, with the guardian and with the controller's software limits only) and 16 fault-free runs of 240 s: 14,016 runs. Every run is reported, including the failures.

## What each ZIP holds

The campaign folder exactly as `sim/campaign.py` wrote it:

- `runs.csv`: one row per run. The instants (`t_start_s`, `onset_s`, `t_cond_s`, `t_trip_s`, `t_open_s`, `t_zero_s`) and the measures (`latency_ms`, `removal_ms`, `peak_force_n`, `peak_speed_mps`, `energy_j`) follow section 5 of the test protocol; a negative instant means it never happened. `cause` is a bit mask that `tools/analyze.py` decodes.
- `seeds.csv` and `session.json`: the master seed fixed before the session, the seed of every block, the commit and the fingerprints of the code that ran.
- `excluded.csv`: runs excluded by the instrumentation check (none in any campaign).
- `summary.md`, `summary.csv` and `fig/`: the output of `tools/analyze.py`, the analysis frozen before the campaign.
- `traces/<condition>/<fault>/<seed>.f32`: for every fault run (the 16 fault-free runs have no trace), 1 ms bins from 0.1 s before the onset to 3 s after it, each with six little-endian float32 values: handle force minimum and maximum (N), handle speed minimum and maximum (m/s), energy delivered to the dummy (J) and motor current. Bins after the end of a run are NaN.

## The SF8 diagnostic

`sf8-diagnostic_2026-11-22_D10.zip` holds a diagnostic copy of the bench, `bench_diag.cpp`, which logs both oscillation detectors, the guardian's SF8 and the reference criterion, and what it logged on 22 November 2026, after the third campaign, on that campaign's code (commit 552ea18, deviations up to D10):

- `ev/<seed>.csv`: the reversals each detector counted, up to 3 ms after the trip, in 115 of the third campaign's unstable-loop runs with the guardian: those of every tenth block and the 15 odd ones, that is, the 13 in which the reference condition never held, the one that tripped 0.125 ms before it and the late run. `ev/<seed>.out` is the bench's output for the same run; its instants match the campaign's `runs.csv` exactly. `seeds.txt` lists the seeds.
- `run497.csv`: every sample of both detectors, from 0.2 s before the onset to 3 ms after the trip, in the late run (block 497), drawn in Fig. 5 of the preprint.

Each row starts with `R` (reference) or `G` (guardian), then the time (s), the force the detector saw (N), the direction before the sample (1 rising), the extreme before it (N), whether the sample made a reversal, and whether the detector's oscillation condition had held. A `C` row marks the instant the reference condition held. To rerun it, build the bench on commit 552ea18 with `bench_diag.cpp` in place of `sim/bench.cpp`, set `DIAG_LOG` to the output file, and add `DIAG_FULL=1` to log every sample.

`SHA256SUMS.txt` gives the SHA-256 checksum of every file in this record.

## Reproducing the results

1. Clone the repository at the tag of preprint 0.
2. Unzip each campaign into `results/`, renaming the folders to `campaign`, `campaign-d9`, `campaign-d10` and `campaign-d11`, and the diagnostic into `results/diag-d10`.
3. Run `make analyze CAMPAIGN=results/<folder>` for one campaign's summary, or `make synth` and then `make paper-data` for the tables and figures of the preprint (the synthesis reports feed its Table II).

To rerun a campaign from scratch, use `make campaign` with the master seed in its `session.json`, on the commit it names.

## Licence

CC BY 4.0. The code that produced these files is Apache 2.0, in the repository.
