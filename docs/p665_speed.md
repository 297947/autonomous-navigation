# P6.6.5 | Interpolated speed ablation

Reproduce the [rolling data](../results/p665_speed.json) with Python 3.11
and the same CasADi version as [P6.6.3](p663_adaptive.md).

    python -m pip install -e ".[dev,mpc-casadi]" casadi==3.7.2
    OPENBLAS_NUM_THREADS=1 python -m pytest -q tests/test_p665_speed.py
    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p665_speed > results/p665_speed.json

The experiment temporarily binds the one-contact long preview in the serial
simulation process. Default previews still use the configured speed limit.
Both arms retain the P5 guide axes, reserve, four hypotheses, bank checks,
servo and MMG constraints, independent numeric replay and review stops.
No phase-I slack is available here.

## Bound and scope

For a one-second zero-current step let v0 and v1 be endpoint ground velocity
vectors and d the centre displacement divided by one second. The derivative
of the cubic Hermite interpolant is a quadratic Bezier curve with controls
v0, 3d - v0 - v1 and v1. Its weights are nonnegative and sum to one.
The triangle inequality therefore bounds speed by the largest control norm.
This also bounds chord speed since d is the mean of the three controls.

Each interval gets a sizing variable bounded above by the original speed
limit. Every control norm plus 0.100 m/s scenario padding and 0.005 m/s
replay allowance must fit below it. The variable need not reach its lower
bound. The objective is unchanged. The P5 response and braking terms use
this variable, as does the angular padding radius via a smooth upper maximum.
Independent numeric replay rebuilds the controls and vetoes any segment that
does not retain the full 0.100 m/s padding under the solved bound.

This proves a speed bound for the interpolant only. It cannot certify
continuous physical MMG motion, current effects or substep bank clearance.
The two allowances are synthetic sensitivities with no empirical calibration.
The P5 verifier keeps its own chord geometry and separating directions.

## Independent snapshot checks

Use the P6.6.3 prepare function, no warm commands, floor zero and an
eight-second tail. These are separate first fixes, outside the rolling runs.

| Fixture | Width (m) | IPOPT iterations | Required (m) | Independent gap (m) | Bank margin (m) | Decision |
|---|---:|---:|---:|---:|---:|---|
| slow | 200 | 38 | 19.127 | 18.990 | 12.688 | veto |
| head | 320 | 25 | 37.825 | 39.312 | 15.821 | verified preview |

The slow snapshot passed with maximum-speed sizing in P6.6.3. Keeping
the independent reserve check catches a regression even after IPOPT
converges. An optimizer plane and the screen's own finite set of axes
can give different gap bounds. The discrepancy deserves separate analysis.

## Closed loop against archived maximum-speed runs

The full width is 200 m in all runs. Times refer to review stops. Peak
cross-track errors and truth hull gap bounds cover executed prefixes only.

| Start and peer | Halt s, old / new | Peak m, old / new | Minimum hull gap m, old / new |
|---|---:|---:|---:|
| 140 m steady | 0 / 0 | 0 / 0 | no execution |
| 300 m steady | 110 / 110 | 10.67 / 10.67 | 98.99 / 98.99 |
| 400 m slowing | 100 / 90 | 16.34 / 10.99 | 170.69 / 187.27 |

Both steady cases reach the iteration cap on both attempts. At 90 s
in the slowing case both tail grids (8 and 4 s) reach the combined
bank/reserve veto. The trace cannot distinguish which term failed.
The run stops before the earlier 100 s diagnostic state. The smaller
peak and larger minimum gap reflect unequal execution windows and give
no evidence of an improvement. All three retain overtaking responsibility.
Keep maximum-speed sizing as default. A follow-up should report both
veto components and compare the optimizer and verifier axes on the same
replayed segments before changing any acceptance rule.

## Follow-up veto replay

    OPENBLAS_NUM_THREADS=1 python -m scripts.audit_p665_veto > results/p665_veto.json

The [read-only replay](../results/p665_veto.json) repeated the full 400 m
run and compared every output field and trace entry with the archived
segment-speed run. They matched. The gap vector order is CV, negative
turn, positive turn and slowdown. Both solves converged at simulation
time 90 s. Both failed on the negative-turn prediction, even though the
scripted truth case involved slowing.

| Tail hold | Iterations | Bank margin (m) | Required (m) | Worst gap (m) | Shortfall (m) |
|---|---:|---:|---:|---:|---:|
| 8 s | 42 | 0.010145 | 28.059 | 27.417 | 0.642 |
| 4 s | 43 | 0.010276 | 28.059 | 27.408 | 0.650 |

The bank margins are positive but tiny. These are preview bounds, not
observed physical clearances. The next comparison should isolate the
separating directions at the limiting segment of the negative-turn branch.
