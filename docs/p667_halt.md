# P6.6.7 | Frozen-state diagnosis of the 110 s review halt

[Input run](../results/p666_axes.json) and [probe results](../results/p667_halt.json).
Use the P6.6.6 slowing peer at 400 m in a 200 m channel. The runner first
compares every rolling output field with the archive, including failed
attempts. The halted snapshot and earlier preview are used only after
replay. No changes to preview acceptance or execution are enabled.

    python -m pip install -e ".[dev,mpc-casadi,feasibility]" casadi==3.7.2
    export OPENBLAS_NUM_THREADS=1
    python -m pytest -q tests/test_p667_halt.py
    python -m scripts.run_p667_halt > results/p667_halt.json

## Sensitivity at 90 s

Hold the accepted trajectory, peer predictions and 28.058755 m reserve
fixed. Increase the own position uncertainty bound from 1 m by the same
amount in the channel and independent replay. Do not reoptimize.

| Additional bound (mm) | Gap surplus (mm) | Bank margin (mm) | Both pass |
|---:|---:|---:|---|
| 0 | 2.296 | 10.225 | yes |
| 2 | 0.296 | 8.225 | yes |
| 3 | -0.704 | 7.225 | no |
| 10 | -7.704 | 0.225 | no |
| 20 | -17.704 | -9.775 | no |
| 100 | -97.704 | -89.775 | no |

These are remaining modeled margins under a changed error bound. They
do not specify sensor accuracy or a probability of collision.

## At 110 s

The full 100 s P5 guide peaks at 91.745 m cross-track. The buffered
disk limit before the extra 0.01 m optimizer allowance is 71.380 m.
Keep the guide's fixed axes and the full 29.948722 m reserve, including
for truncated diagnostics. The two original grids exhausted 100 IPOPT
iterations. Compare the complementary guide initialization (centered for
8 s, raw for 4 s) and the earlier 90 s solution shifted 20 s with its last
command repeated. The latter is re-integrated from the measured 110 s
state. These strict attempts keep the original iteration cap, servo,
speed bound, bank constraints and independent replay.

The separate phase-I runs allow 300 iterations, a centered initial guess
and one common nonnegative plane slack plus 0.0001 times tracking cost.
The 0.1 m/s speed padding and interpolated speed constraints remain active.
The geometric LP keeps the original axes but uses the zero-speed minimum
body support and radius as lower bounds for variable speed sizing. It
drops dynamics. A positive LP value would exclude those fixed planes
at the specified reserve. A zero value leaves the question open.
Phase-I estimates are local. Neither the short prefixes nor the relaxed
results can enter the controller.

## Observed results

Both new starts on both grids hit the strict iteration limit. Including
the two original attempts, none of six produced a verified solution.
All ten geometric lower bounds were zero.

| Tail hold (s) | Horizon (s) | Local plane slack (m) | Phase-I iterations |
|---:|---:|---:|---:|
| 4 | 60 | <0.000001 | 43 |
| 4 | 80 | <0.000001 | 259 |
| 4 | 90 | <0.000001 | 215 |
| 4 | 95 | <0.000001 | 177 |
| 4 | 96 | <0.000001 | 174 |
| 4 | 97 | <0.000001 | 193 |
| 4 | 98 | <0.000001 | 106 |
| 4 | 99 | 1.673029 | 93 |
| 4 | 100 | 1.912508 | 75 |
| 8 | 100 | 2.274211 | 84 |

The first substantial local miss in the 4 s sweep occurs on adding
[208, 209] s. The negative-turn guide direction changes from 80.204
degrees to 85.000 degrees at 208 s. This coincides with the miss.
It does not establish causality. On both 100 s grids the largest residual
is in the same branch on [209, 210] s. A follow-up should keep the full
horizon and compare direction choices under the same reserve and
independent checks. A 98 s cut would hide the limiting intervals.
No result establishes global infeasibility or successful overtaking.
