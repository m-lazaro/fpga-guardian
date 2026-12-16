# Deviation log

Changes to the documents registered on OSF on 13 November 2026: FPGA
Guardian specification v0, Guardian Bench hazard analysis v1 and test
protocol v0 (PDFs in `doc/registered/`). Each entry gives its date, what
changed, why and what it affects. The log is reported with the results
(protocol, section 7).

## D1 (15 November 2026): bypass monitor input

- **Change:** a new guardian input, `bypass_mon`, read through a
  synchroniser. It only drives the state light, which shows amber while the
  guardian is bypassed.
- **Why:** R7 asks the light to show a bypassed guardian, but section 6 lists
  no input from which the guardian could know it.
- **Affects:** specification, section 6 (signal table). No safety function
  reads it.

## D2 (15 November 2026): load-cell self-test at every reset

- **Change:** a calibration resistor, switched across one arm of the
  load-cell bridge by a new guardian output, `cal_en`. Every reset runs a
  self-test: a baseline reading, the resistor switched in, a step of 16 to
  24 N equivalent expected, the resistor switched out, and the reading back
  within 1 N. Each reading is the sum of 8 samples taken 5 ms after its
  switch; the test takes about 13 ms. Only a passed test clears the latch,
  and any trip condition during the test aborts it.
- **Properties:** P4 now requires a passed self-test. New P13: the resistor
  is switched in only while tripped; each reading is taken after its wait,
  with the resistor in the right state; a pass needs the step inside its
  band and the return inside its tolerance.
- **Why:** a load-cell signal shorted across the bridge reads 0 N, not a
  rail, so SF6 as registered could not detect the registered fault "load
  cell lost: signal ... shorted". The self-test also catches an open
  bridge, a stuck switch and a dead ADC before every run.
- **Limit:** a short that appears during a run is found at the next reset,
  not within the run. In-run detection of an opened signal still rests on
  the rail check of SF6.
- **Affects:** specification, sections 5 (SF6, SF7), 6 (new output; new
  parts: one resistor and one transistor) and 7 (P4, new P13); the hazard
  analysis rows on load-cell faults; the test protocol (see D3).
- Decided by the author on 15 November 2026.

## D3 (15 November 2026): the load-cell fault, run as two cases

- **Change:** the registered fault "load cell lost: signal opened or
  shorted by an analogue switch, expected stop SF6" is run as two cases.
  Opened: the ADC reads a rail, expected stop SF6 within the budget.
  Shorted across the bridge: the run is expected to continue, and the next
  reset's self-test must fail. Both are reported.
- **Why:** follows from the limit of D2. Counting the shorted case only as a
  miss of SF6 would be true but would hide where it is caught.
- **Affects:** test protocol, sections 3 and 6.
- Approved by the author on 16 November 2026.

## D4 (16 November 2026): SF8, force oscillation

- **Change:** a new safety function, SF8. It trips on 8 reversals of the
  handle force within 100 ms, each a swing of more than 10 N from the last
  extreme. A normal reach reverses the force two or three times. New
  property P14; the oscillation is cause bit 11. The three values are
  placeholders until the hazard analysis and the bench noise data.
- **Why:** in the first simulation runs, an unstable controller (gain raised
  60 times) chattered at about 250 Hz with +-27 N and almost no motion,
  under every limit of SF1 to SF7; the registered protocol expects that
  fault to be stopped. With SF8 it is stopped 0.25 ms after the reference
  oscillation criterion holds (seed 1).
- **Affects:** specification, sections 5 (new SF8), 6 and 7 (P14); the
  hazard analysis (vibration on the hand); test protocol, section 3 (SF8 is
  added to the expected stops of the unstable loop, and the oscillation
  criterion to its reference channels).
- Approved by the author on 16 November 2026.

## D5 (16 November 2026): the encoder fault, timed from when it can be seen

- **Change:** for "encoder lost: one channel opened, or held stuck", the
  guardian latency is timed from the first instant the incremental count
  that the faulty channel leaves differs from the absolute reading by more
  than the tolerance (8 counts), computed on the reference channels. The
  registered protocol timed it from the switch's marker. The detection
  criterion is unchanged.
- **Why:** a stuck channel cannot be seen while the link is still. In the
  first runs the fault came during a pause between reaches and was found
  509 ms after the marker, when the link moved again; timed from when it
  could be seen, the latency was 0.04 ms (seed 1).
- **Affects:** test protocol, sections 3 (latency timed from) and 6.
- Approved by the author on 16 November 2026.
- **Corrected on 16 November 2026, before the campaign:** a dry run with
  another master seed (1) showed two faults in the reference channel, not in
  the guardian. The reference decoder started from the stuck channel, so it
  missed the one step that the fault itself causes, and it compared with the
  true position every microsecond instead of with the absolute readings. The
  latency came out at 1.52 ms in one run and -0.24 ms in another. The
  reference decoder now starts from the channels the guardian saw last, and
  the comparison is made at each absolute reading (10 kHz), as this entry
  says. The same two runs give 0.0002 ms.

## D6 (16 November 2026): passive dynamic braking and padded stops

- **Change:** two additions to the bench.
  - The relay on the motor's phase wires becomes a changeover relay. When
    it drops, its normally closed contacts short the motor phases through
    braking resistors (0.1 ohm, a placeholder), so the motor brakes in
    proportion to its speed. It is passive and also works unpowered.
  - Each hard stop gets a 25 mm pad (5 kN/m, a placeholder) in front of it.
- **Why:** in the first sign-error run the guardian stopped the drive
  0.25 ms after the speed limit was crossed, but the link and the dummy
  coasted into the rigid stop at about 1 m/s: 253 N at the load cell. With
  braking and pads the same run peaked at 43 N (seed 1).
- **Consequences:** the safe state changes from "stop category 0, no
  braking" to "stop category 0 with passive dynamic braking". The tripped
  handle is no longer free: moving it by hand meets a resistance that grows
  with speed, about 17 N at 1 m/s with these placeholders. Torque removal
  is measured on the driver's side of the relay, since the braking current
  is not driver current.
- **Affects:** specification, section 4 (safe state), R6 and the bench part
  list; the hazard analysis, H22 (controls) and H11 (back-driving is braked
  while tripped); test protocol, section 9 (coast-down test) and the
  position of the current probe.
- Approved by the author on 16 November 2026.

## D7 (16 November 2026): how the simulation campaign is run

- **Change:** five points that the protocol leaves open for the simulation
  campaign, fixed before its first run.
  1. **Blocks.** One bench invocation per block runs the history up to the
     onset once, then forks one branch per fault and condition, so the
     fourteen runs of a block share the same history up to the fault. Each
     block has its own seed, derived from the master seed; the 1,000 blocks
     give 1,000 runs per fault and condition, independent from one block to
     the next. As the faults of a block start from the same state, the
     order within a block (section 4: Order) has no meaning in simulation.
     The guardian and the baseline runs of a block also share their history,
     as section 4 asks ("the same runs, with the same seeds").
  2. **The baseline.** From the onset the guardian is disconnected: STO
     stays enabled and the relay closed, so there is no dynamic braking. The
     controller enforces the guardian's force, speed, workspace, energy and
     oscillation limits (SF8 included, since D4 added it to the guardian) at
     its 1 kHz rate, on its own encoder and its filtered speed. It has no
     load cell (specification, section 3), so its force and energy limits
     use the force it commands. When a limit is crossed it latches a stop
     and commands zero torque. The faults in the controller are injected in
     its control law, upstream of these checks, which stay intact: the most
     favourable case for the baseline. A frozen controller also freezes its
     checks. The driver keeps its current limit. It is not chosen yet, so
     the comparison runs without a command timeout; `--cmd-timeout` repeats
     it with one once the driver is known. The faults in the guardian's own
     sensors do not reach the controller, which does not read them; the
     baseline runs them as registered and reports that nothing stops them.
  3. **The guardian runs** keep the controller without software limits, so
     that every stop in them is the guardian's.
  4. **Fault-free time:** 16 runs of 240 s of motion, 64 min in all. The
     histories before the onsets add about 1.7 h, reported apart.
  5. **Stopping rule:** section 8 is a rule for the bench. The simulation
     runs every block even after a miss, and every run is reported.
- **Also, before the campaign:** the bench model's t_trip now follows
  section 5 to the letter (run_sto low and the last edge of run_relay,
  whichever comes later); this moves it by at most one 83 ns tick.
- **Why:** section 4 says what the comparison measures, but not how the
  controller's limits and the faults meet. These choices favour the
  baseline, so the comparison cannot overstate what the guardian adds.
  Blocks also cut the campaign from about fourteen hours to about four.
- **Affects:** test protocol, sections 4, 6 and 8. Nothing in the guardian.
- Approved by the author on 17 November 2026.

## D8 (16 November 2026): SF8 restarts at each arming

- **Change:** while the guardian is tripped, the reversal detector of SF8
  is held at rest: it counts no reversals and its history is cleared, so it
  restarts at each arming. A new assertion under P14 checks that a cycle
  after being tripped the detector is at rest.
- **Why:** SF8 counts alternating swings, so its state carries a direction
  (expecting a fall or a rise). The load-cell self-test at each reset (D2)
  adds a 20 N step that only the guardian sees. The detector counts it and
  is left expecting a rise, while the force itself has not moved. If no
  large swing realigns it before an oscillation starts, the guardian misses
  the oscillation's first reversal and trips one reversal late. In a timing
  run with master seed 2, before the campaign, one unstable-loop run of 16
  tripped 1.375 ms after the reference criterion, against the 1 ms
  criterion. With the change, that run and 55 others (master seeds 2 and 3)
  trip 0.250 ms after it, the delay of the ADC's filter.
- **Tried and dropped:** a swing setpoint 0.5 N below the 10 N criterion,
  as an allowance for the guardian's measurement error. It left runs out of
  phase instead of fewer: swings between 9.5 and 10 N in normal reaching
  flip the guardian's direction but not the reference's.
- **Limit:** a swing within the ADC noise of 10 N can still be counted on
  one side and not the other; none was in the 56 runs.
- **Affects:** specification, sections 5 (SF8) and 7 (P14). Nothing in the
  protocol.
- Approved by the author on 17 November 2026.

## D9 (18 November 2026): SF8 counts only fast swings

- **Change:** with no reversal, SF8's last extreme fades towards the force
  at 400 N/s without passing it (a placeholder; in the RTL, 13 force LSBs per
  sample at 8 kSPS, 406.25 N/s). A swing of more than 10 N therefore counts
  only if it comes within about 25 ms. The protocol's oscillation criterion
  on the reference channels (D4) and the controller's software check in the
  baseline (D7) use the same rule. A new assertion under P14 checks the fade.
- **Why:** the simulation campaign of 18 November 2026 (commit 584eb2b,
  master seed in `sim/master_seed.txt`) failed one criterion. In the
  unstable loop, 3 of 1,000 runs tripped more than 1 ms after the reference
  criterion held: 1.375, 2.25 and 7.25 ms. In 3 more the guardian tripped
  first: at -0.62 and -1.12 ms, and in one run where the criterion never
  held. A diagnostic copy of the bench that logs both detectors reproduced
  all six. Without the fade, SF8 counted the slow force changes of normal
  reaching as reversals, 33 to 40 a minute in fault-free runs, each at the
  instant its swing passed 10 N. At that instant 0.05 N of ADC noise moves
  the count by milliseconds, or decides whether it happens.
  - In the three late runs the guardian counted a reversal of normal
    reaching 4.5 to 32 ms before the reference did. When the oscillation
    came, that reversal had just left the guardian's 100 ms window but was
    still inside the reference's, so the guardian needed one reversal more.
  - In the three early runs a swing of 10.03 or 10.04 N, counted by the
    guardian only, left the two detectors facing opposite directions at the
    onset, so the guardian counted one reversal more.
- **The rate:** in 4 min of simulated fault-free reaching, the largest swing
  from a fading extreme was 4.5 N at 400 N/s, with no reversal; at 200 N/s it
  reached 10 N, with up to 2 reversals a minute. At 400 N/s the extreme fades
  by about 5 N over a half period at 40 Hz, so the slowest oscillations SF8
  is meant for need a larger swing to count. In the simulation the unstable
  loop chatters at about 100 to 300 Hz, with swings of 20 to 50 N.
- **Checked:** all formal jobs pass. Two broken copies fail the new
  assertion in bmc: an extreme that does not fade, and one that fades at
  every clock tick instead of at each sample. With D9 the six runs trip
  0.250 ms after the reference criterion, as two unchanged runs still do.
  On the iCE40 it takes 94 more logic cells (2,077) and no flip-flop; both
  parts still meet the 12 MHz clock. A rerun of the unstable loop on the
  histories of the first campaign was stopped after 38 blocks, to free the
  computer for the second campaign. In those 38, with D9, every run was
  detected, the latency was 0.250 ms in 37 and 0.375 ms in one (one ADC
  sample, as in 4 of the same 38 before D9), and the stop moved by -2.9 to
  +1.9 ms with the same peak force.
- **Affects:** specification, sections 5 (SF8) and 7 (P14); test protocol,
  section 3 (the oscillation criterion of D4); the baseline of D7. The
  campaign of 18 November 2026 is reported as run, with the criterion it
  failed. A second campaign with D9 uses a new master seed,
  `sim/master_seed_d9.txt`, fixed before its run.
- Approved by the author on 20 November 2026.

## D10 (21 November 2026): SF8 counts from a setpoint below the criterion

- **Change:** the guardian counts a reversal from a swing of more than
  9.5 N (2,432 force LSBs). The oscillation criterion on the reference
  channels stays at 10 N. The 0.5 N between them is ten times the ADC noise
  of the model (0.05 N rms). The controller's software check in the baseline
  (D7) uses the same 9.5 N, so that it keeps the guardian's limits.
- **Why:** the second campaign (20 November 2026, commit 690f4c7, master seed
  in `sim/master_seed_d9.txt`) failed the same criterion as the first. In
  the unstable loop, 3 of 1,000 runs tripped more than 1 ms after the
  reference criterion held: 3.125, 3.25 and 3.375 ms. In one more the
  guardian tripped and the criterion never held. D9 had done its job: none
  of the four counted a reversal before the onset. The diagnostic copy of
  the bench showed a new cause, at the start of the oscillation.
  - In the three late runs a first swing of 10.02, 10.02 or 10.11 N was
    counted by the reference and not by the guardian, because of the noise.
    As SF8 alternates direction, the guardian then missed the next reversal
    too, and reached the eighth two reversals late.
  - In the fourth run the guardian counted two swings, of 10.02 and 10.10 N,
    that the reference did not.
- **Why a setpoint:** a threshold on a noisy reading, compared with the same
  threshold on the exact force, will disagree with it close to the threshold.
  Safety instrumentation handles this with a trip setpoint below the limit by
  more than the measurement error. With it, a swing that meets the criterion
  is counted by the guardian, and a swing between 9.5 and 10 N can only make
  it trip earlier.
- **Why it works now:** D8 tried the same 0.5 N and dropped it, because
  swings between 9.5 and 10 N in normal reaching flipped the guardian's
  direction. Since D9 slow changes no longer build a swing: the largest in
  4 min of simulated reaching was 4.5 N.
- **Checked:** all formal jobs pass with the new setpoint. The ten odd runs of
  the first two campaigns and 14 ordinary runs of the second were rerun with
  D10. All 24 were detected, with no false trip and a latency of at most
  0.25 ms; in one the guardian stopped the oscillation before the reference
  criterion held. The baseline stopped all 24. On the iCE40 the design takes
  2,084 logic cells and no new flip-flop; both parts still meet the 12 MHz
  clock.
- **Limit:** the margin is set from the noise of the model. The bench noise
  data (protocol, section 9) must confirm it before the hardware campaign.
- **Affects:** specification, sections 5 (SF8) and 7 (P14, whose swing is now
  the setpoint); the baseline of D7. The criterion in the protocol does not
  change. The campaigns of 18 and 20 November 2026 are reported as run, with
  the criterion they failed. A third campaign with D10 uses a new master
  seed, `sim/master_seed_d10.txt`, fixed before its run.
- Proposed on 21 November 2026. Approved by the author on 22 November 2026,
  with the order to run the third campaign.

## D11 (22 November 2026): SF8 counts the first swing either way

- **Change:** after more than 100 ms (T_osc) with no reversal, a swing of more
  than the setpoint the other way also counts as a reversal. It leaves the
  direction and its extreme as they were. For this the detector keeps a second
  extreme, which restarts at each reversal and otherwise fades like the first.
  The oscillation criterion on the reference channels (D4) and the
  controller's software check in the baseline (D7) use the same rule, each
  with its own swing (10 N and 9.5 N).
- **Why:** the third campaign (22 November 2026, commit 552ea18, master seed
  in `sim/master_seed_d10.txt`) failed the same criterion as the first two.
  In the unstable loop, 1 of 1,000 runs tripped 1.875 ms after the reference
  criterion held. In 14 more the guardian tripped first: 13 before the
  criterion ever held and one 0.125 ms before it. A diagnostic copy of the
  bench, logging both detectors from the start of the motion, reproduced
  115 runs exactly: the 15 odd ones and every tenth block.
  - In the late run (block 497) a normal reach moved the force by between 9.5
    and 10 N, 6.49 s before the fault. Only the guardian counted it, so the
    two detectors reached the fault expecting opposite directions. The
    reference counted the oscillation's first swing. The guardian, expecting
    the other direction, did not, and reached the eighth reversal one late.
  - All 100 ordinary runs reached the fault with both detectors expecting
    the same direction. The late run and one early run (block 441) did not.
- **The root:** D8, D9 and D10 each removed one way for the detectors to fall
  out of step. All of them come from the same place: SF8 kept the direction of
  its last reversal with no time limit, so an event seconds old could decide
  whether the first swing of an oscillation counted. D10 also relied on normal
  reaching not reaching 9.5 N, from 4 min of simulated motion. In the 11.7 min
  before the faults of these 115 runs, the guardian counted 5 reversals and
  the reference 3.
- **Why the reference follows the same rule:** otherwise the guardian would
  count the first swing of every oscillation and the reference only when it
  came the way it expected. The guardian would often stop before the criterion
  held, and the latency would measure nothing. With the same rule the criterion
  holds at the same time or earlier, so the requirement on the guardian does
  not loosen. In the 101 runs where it held both with D10 and with D11, it held
  earlier in 51 and at the same time in 50.
- **What it cannot do:** D11 only adds reversals, so it cannot delay a trip.
  Each reversal of the earlier rule still counts. A swing the other way needs
  100 ms without a reversal, so at most the first of the eight in a window can
  be one.
- **Checked:** all formal jobs pass. New assertions under P14 include a shadow
  of the earlier rule, which proves for every input that the direction and its
  extreme follow it and that each of its reversals still counts. Seven broken
  copies fail in bmc, with the window shortened to 6 ticks: a detector that
  never forgets, one that always counts the other way, a swing the other way
  that turns the direction or moves the extreme, a second extreme that does
  not fade or does not restart, and one with the wrong sign.
  - 125 runs of the unstable loop in both conditions: the 25 odd runs of the
    three campaigns and 100 ordinary ones of the third. All were detected,
    with no false trip and a latency of at most 0.25 ms. In 15 the guardian
    stopped before the criterion held, or the criterion never held.
  - Against D10, in the 115 runs of the third campaign, the guardian tripped
    at the same time in 57 and earlier in 58, never later. In 17 full blocks
    the other six faults gave the same results in both conditions.
  - On the iCE40 the design takes 2,276 logic cells (192 more) and 554
    flip-flops (16 more). Both parts still meet the 12 MHz clock.
- **Limit:** a swing between the setpoint and the criterion in the 100 ms
  before an oscillation can still leave the guardian one reversal behind, if
  the eight reversals then span almost the whole window. None of the 125 runs
  shows it.
- **Affects:** specification, sections 5 (SF8) and 7 (P14); test protocol,
  section 3 (the oscillation criterion of D4); the baseline of D7. The
  campaigns of 18, 20 and 22 November 2026 are reported as run, with the
  criterion they failed. A fourth campaign with D11 uses a new master seed,
  `sim/master_seed_d11.txt`, fixed before its run.
- Proposed on 22 November 2026. Approved by the author on 27 November 2026,
  with the order to run the fourth campaign.

## D12 (28 November 2026): trips that come before the reference condition

- **Change:** the log now states how the analysis counts a run in which the
  guardian trips before its trip condition holds on the reference channels.
  If the condition holds later, the latency is negative. If the trip stops
  the fault before the condition ever holds, there is no latency to time.
  Both meet the latency criterion, and both are counted and reported for
  each fault. The summary now gives the two counts apart.
- **Why:** the protocol (sections 5 and 6) times the latency from t_cond and
  does not foresee a trip before it. The guardian reads its own sensor, with
  an SF8 setpoint on the safe side of the criterion (D10, D11), so it can
  trip first. A trip before the condition holds stops the hazard sooner than
  the criterion asks.
- **When:** the rule has been in the analysis script since the first
  campaign (commit 584eb2b, frozen before its run), so no campaign was
  judged by a rule chosen after its results. It was not written down until
  now.
- **Counts,** in the campaigns of 18, 20, 22 and 27 November 2026:
  - Unstable loop: 2, 0, 1 and 3 runs with a negative latency; 1, 1, 13 and
    6 where the condition never held.
  - Encoder channel stuck: 10, 10, 12 and 12 runs with a negative latency,
    down to -365.9 ms, all stopped by the position check of SF6. All 44
    were rerun on 29 November 2026 and reproduce exactly. In 43, the model
    gives the guardian each absolute reading at once, while the incremental
    count first passes the synchroniser, the decoder and the tracker (4
    clock ticks, 0.33 µs). When a reading lands on a count change, the
    guardian sees a mismatch one count larger and trips one count before
    the reference, which waits for the next count: 0.3 to 366 ms later,
    depending on how slowly the link moves. This is on the safe side and
    cannot cause a false trip, since normal motion leaves a mismatch of 0
    or 1 count against a tolerance of 8. The other run came from an error
    in the reference decoder, corrected by D14.
  - No other fault has either.
- **Affects:** test protocol, sections 5 and 7. No criterion and no campaign
  result changes.
- Approved by the author on 28 November 2026. The cause of the encoder runs
  was added on 29 November 2026.

## D13 (28 November 2026): choices the specification leaves open

- **Change:** none in behaviour. Six choices made when the RTL was written
  (15 November 2026), until now listed only in the README, are recorded here.
  1. R2 leaves the charge pump's frequency open; it is driven at 25 kHz.
  2. SF5: after power-on the heartbeat timer starts at T_hb_min, so the
     first edge from a controller that is already running is not taken as
     too fast.
  3. SF2: a gap of T_min with no count ends a run of fast counts, so a speed
     trip can be reset once the link has stopped.
  4. P8 is proved as two step properties: the bucket gains at most one unit
     (P_avg dt) per tick and loses at least the work charged. The bound over
     any interval, B_max + P_avg T plus one count of work, follows by summing
     them; that sum is an argument on paper, not part of the machine proof.
  5. If absolute readings stop for three periods, the position is no longer
     valid, so SF3 trips.
  6. While tripped, each absolute reading reloads the incremental count, so
     a repaired channel can be re-armed; while running, readings only check
     it, with a tolerance of 8 counts (SF6).
- **Why:** the specification does not fix these points. Recording them lets
  every behaviour of the RTL be traced either to the registered documents or
  to this log.
- **Affects:** specification, sections 5 (SF2, SF3, SF5, SF6), 6 (R2) and 7
  (P8). No result changes.
- Approved by the author on 28 November 2026.

## D14 (29 November 2026): the reference counts the encoder fault's own step at the onset

- **Change:** when the stuck channel holds a level other than the one it
  had, the fault itself makes one step of the count. The bench's reference
  decoder now counts that step at the onset; before, it counted it at the
  next 1 µs sample.
- **Why:** D5 has the reference decoder start from the channels the
  guardian saw last, so that it counts this step. At the next sample,
  though, the step can coincide with a count from the motion. The decoder
  then sees both channels change at once, which a quadrature decoder
  cannot count, and counts neither. This happened in one run of the fourth
  campaign: the guardian, which samples 12 times per microsecond, counted
  both steps, so the reference condition held 0.3 ms late and the latency
  came out at -0.2998 ms (D12).
- **Check:** the corrected bench reran the 12 blocks of the fourth campaign
  with an encoder trip before the reference condition, and 6 other blocks:
  252 rows. 250 are identical to the campaign's. The other two are that
  run, with and without the guardian: the reference condition now holds
  0.3 ms earlier, and the guardian's latency goes from -0.2998 ms to
  0.0002 ms, the value in the 6 other blocks. The 11 other early trips do
  not change; D12 gives their cause.
- **Affects:** test protocol, section 3 (latency timed from), through the
  reference decoder of D5. Nothing in the guardian. The four campaigns
  stand as run; that run already met the latency criterion under D12, and
  later campaigns use the corrected decoder.
- Approved by the author on 29 November 2026.

## D15 (12 December 2026): the model's hard stops sit 12.9 mm beyond the workspace

- **Change:** none in the guardian, in what the bench model does or in the
  results. This entry records where the model's hard stops are, and the
  comment in `sim/bench.cpp` now says so: each pad of D6 begins 96 counts
  beyond the workspace limit, 12.9 mm at the handle, and the rigid stop is
  25 mm further on.
- **Why:** the specification gives the bench's workspace as ±60° about the
  centre, 2 cm inside the hard stops, until the bench geometry exists, and
  the hazard analysis (H3) has SF3 trip 2 cm before them. The bench model
  was written with the stops 96 counts beyond the workspace limit, and its
  comment said 2 cm. The difference was found while the preprint's model
  table was checked against the code.
- **Affects:** the simulation model only. The guardian, its limits, the
  protocol and the analysis do not change, and the four campaigns stand as
  run. The forces measured when the link reaches a stop depend on where the
  stop is, as they depend on the pads' placeholder values (D6). The bench
  design will set the real stops, as the specification foresees.
- Approved by the author on 12 December 2026.

## D16 (16 December 2026): three more choices found in the final review

- **Change:** none in behaviour. Three choices made when the RTL and the
  bench were written, and found in the final review of preprint 0, are
  recorded here.
  1. The protocol (section 3) times the runaway and the unstable loop from
     the first of force, speed or energy, and the sign error from the first
     of speed or workspace. The bench times all three from the first of five
     conditions: force, speed, workspace, energy and, after D4, oscillation.
     An earlier t_cond can only lengthen a latency.
  2. SF6 (R3) trips when relay_fb has disagreed with the relay command for
     20 ms, the protocol's placeholder for T_drop. The specification does
     not say how long a disagreement may last while the relay moves.
  3. SF6 counts a reading within 16 codes of either end of the converter's
     range as a rail, about 0.4 mN at 200 N full scale. The specification
     says only "at either rail".
- **Why:** as in D13, so that every behaviour of the RTL and the bench can
  be traced either to the registered documents or to this log.
- **Affects:** specification, sections 5 (SF6) and 6 (R3); test protocol,
  section 3. No result changes.
- Approved by the author on 16 December 2026.
