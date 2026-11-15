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
