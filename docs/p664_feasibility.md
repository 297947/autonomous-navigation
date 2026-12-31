# P6.6.4 | Offline diagnosis of rejected long previews

[Results](../results/p664_feasibility.json) use the three [P6.6.3 cases](p663_adaptive.md).
Use Python 3.11 with the project extras.

    python -m pip install -e ".[dev,mpc-casadi,feasibility]"
    OPENBLAS_NUM_THREADS=1 python -m pytest -q tests/test_p664_feasibility.py
    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p664_feasibility > results/p664_feasibility.json

## Scope and isolation

The standalone harness records the inputs of the last rejected 100 s call
using a process-local wrapper. The wrapper always calls the strict solver
and does not alter its arguments, result or exceptions. The archived halt
time selects which call to record and never enters control decisions.
Diagnostics run after the halt, outside the closed loop. For the recorded
runs all simulation fields including attempt traces match P6.6.3 exactly.

Keep the observed state, P5 guide, four target branches, reserve and final
2 s tail grid fixed. Change the full strip width only. Widths of 140 and
300 m are counterfactual checks at the 200 m halt state, not fresh voyages.
Diagnostic output contains metrics only. Neither the normal solver nor the
preview API accepts a relaxation switch. Never interpret diagnostic states
as executable or as passage successes.

## Two distinct tests

1. The HiGHS linear program gives a necessary geometric test. Keep the fixed
   starting point, disk strip bound and fixed segment planes. Replace the
   speed ball with eight outer half-spaces and own domain support with its
   inscribed radius plus the heading error padding. Drop the MMG equations,
   turn terms and actuator dynamics. Minimize the common nonnegative plane
   slack. A positive lower bound rules out the specified fixed planes at
   that reserve, up to numerical tolerances. Zero leaves feasibility open.
2. A separate CasADi phase-I solve retains the original motion, MMG, servo,
   bank, heading and four-branch model. Only the traffic inequalities receive
   one common nonnegative slack in meters. Minimize it plus 0.0001 times the
   tracking cost using centered initialization. Allow 300 iterations and
   tolerance 1e-6 offline. The strict solver retains 100 and 1e-8. The
   result is a local, regularized estimate, not a global lower bound.
   The original numeric replay and unrelaxed P5 checks are reported separately.

Residuals are signed excesses above the optimizer threshold including the
reserve and 0.1 m buffer. Positive means a violated inequality. Each branch
reports its worst segment start relative to the snapshot, taking the worse
of the two endpoint headings. Counts use a 1e-5 m tolerance. Subtracting
the reserve or buffer in the report decomposes a residual on the same
trajectory. No acceptance threshold changes. The guide bank margin uses
the projected hull and disk envelopes before the optimizer-only 0.01 m buffer.

## Width sensitivity

Entries are local plane slacks in meters. Initial spacing and halt time
identify the frozen state. A slack is neither a collision distance nor
permission to reduce a safety margin.

| Initial spacing | Peer | Halt | 140 m strip | 200 m strip | 300 m strip |
|---:|---|---:|---:|---:|---:|
| 140 m | steady | 0 s | 59.49 | 33.59 | 17.87 |
| 300 m | steady | 110 s | 23.04 | 2.75 | 2.75 |
| 400 m | slows | 100 s | 31.04 | 1.26 | <0.000001 |

The geometric LP gives positive lower bounds only at 140 m width for the
second and third states, 8.34 m and 24.82 m respectively. In the original
200 m strip all three lower bounds are zero.

* At 140 m initial spacing all three numeric replays trigger the traffic
  veto. Even the widest strip leaves a large local violation on slowdown.
* At 300 m initial spacing widening from 200 to 300 m changes little.
  The original-width replay gives 12.85 m against a required 14.65 m.
  At 300 m width there is 48.72 m of bank margin and the reserve is still
  missed. Investigate traffic geometry and maneuver timing.
* At 400 m initial spacing widening to 300 m gives near-zero local slack.
  At 200 m the replay passes the independent gap check with 36.67 m against
  31.13 m but retains only 0.010 m of buffered bank margin. This warrants
  an axis audit, not an execution or robustness claim.

## Same-trajectory audit at the 100 s halt

The slowing peer in the original 200 m strip showed a discrepancy between
fixed-plane and independent checks. Re-score exactly the same numeric replay
with the same target predictions, P5 reserve, tolerance and optimizer buffer.
For the scan, compare both original and reselected axes plus one-degree
directions. Choose one direction per segment and branch by minimizing the
larger endpoint residual. A finite scan does not prove axis optimality.

| Domain sizing | Plane selection | Worst signed excess (m) |
|---|---|---:|
| Speed limit | Original P5 axes | +1.264 |
| Speed limit | Reselect with existing start-based rule | +5.150 |
| Speed limit | Whole-segment scan | +1.254 |
| Segment speed | Original P5 axes | -0.488 |
| Segment speed | Whole-segment scan | -7.016 |

The solve sizes the domain at the scenario maximum of 6 m/s. The independent
screen sizes each segment from the maximum of both endpoint ground speeds
and center chord speed. The latter changes forward braking distance and the
angular padding radius. With the original axes, this sizing change alone
reverses the sign of the worst residual on this one sample. Scanning alone
does not. These excesses use smoothed plane support and need not equal
the independent screen's raw minimum gap.

No production sizing rule has changed. A follow-up should bound speed
over each interval conservatively inside the solver, check uncertainty
and compare against the unchanged maximum-speed baseline before considering
any change to runtime behavior.
