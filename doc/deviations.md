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
