# P6.6.2 | Full-horizon NMPC with move blocking

[Recorded comparison](../results/p662_blocking.json). Use the existing
mpc-casadi extra. Run from the repository root with the package installed.

    OPENBLAS_NUM_THREADS=1 python -m pytest -q tests/test_p662_blocking.py
    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p662_blocking > results/p662_blocking.json

## Method

Extend the P6.5 direct multiple shooting formulation. Optimize two setpoints
per second over the first 12 seconds. Hold one pair over each of eleven
8 s blocks thereafter. This changes the number of scalar control decisions
from 200 to 46. Both grids retain 101 nodes of eight states and exactly 100
one-second RK4 transitions. Actual rudder and shaft values evolve throughout
a hold. No coarse integration or sparse traffic sampling is used.

At every second enforce the P6.6.1 channel limits and the existing MMG stage
bounds. At every segment use the P5 guide's separating planes against CV,
two finite turns and slowdown, retaining the reserve and existing 0.1 m
optimization buffer. The fixed planes can be conservative. A solver failure
does not establish that all physically possible trajectories are unsafe.

Bound the difference between setpoint and current actuator by time constant
times maximum rate, including at block boundaries. This restricts the solve
to the exponential region of the servo model. Use the smooth exponential
graph inside IPOPT and replay the original saturated servo numerically.
Check both channel envelopes, motion, static water, rule proxy and four
dynamic screens again. The worst expanded gap must reach the larger of the
tracked and preferred P5 reserves. The independent replay determines acceptance.

## Experiments

Use the P6.5 snapshot fixtures for paired controls with identical channel and
traffic constraints. Report peak absolute cross-track distance in meters
over the prediction, distinct from executed motion. Timing covers verification,
construction, solve and replay after P5 planning. Recorded cases shared CPU
resources and ran once each. Elapsed times are diagnostics only.

Use the separate P6.6.1 rolling fixtures with 200 m width, synthetic early
risk evidence, no clearance and the same 24-cycle cap. The long_preview
option requires channel NMPC. Only after all short tracker proposals fail,
attempt a full solve on the first ranked eligible guide, requiring lateral
intent on the first switch. Commit at most the existing prefix under the
normal monitor. If rejected, retain the previous temporary following checks
and halt when no verified prefix exists. Defaults remain unchanged.

## Snapshot observations

| Encounter | Width (m) | Tail hold (s) | IPOPT iterations | Peak cross-track (m) | Minimum expanded gap (m) | Required (m) |
|---|---:|---:|---:|---:|---:|---:|
| Head-on | 320 | 1 | 29 | 115.56 | 39.39 | 37.83 |
| Head-on | 320 | 8 | 31 | 115.74 | 39.26 | 37.83 |
| Overtaking | 200 | 1 | 66 | 58.08 | 19.73 | 19.13 |
| Overtaking | 200 | 8 | 35 | 58.08 | 19.74 | 19.13 |
| Crossing | 340 | 1 | cap | — | — | — |
| Crossing | 340 | 8 | cap | — | — | — |
| Overtaking | 140 | 8 | cap | — | — | — |

The cap is 100 iterations. Missing uncertainty and immediate intrusion
both stop at P5 before optimization. The blocked schedule reduces iterations
for the 200 m overtaking fixture and increases them for head-on. The
comparison gives no general speedup claim.

For the crossing fixture the P5 guide reaches 167.44 m of cross-track
displacement. In a separate sensitivity run, scale the initial guess for
lateral displacement relative to the initial position by 0.9 times the disk
limit divided by peak guide displacement when the guide exceeds that limit.
Keep original states for the cost and separating planes. Only the starting
guess for future positions changes. It may be dynamically inconsistent
before optimization. Every acceptance test stays in effect.

| Centered crossing tail hold (s) | Control pairs | Iterations | Peak cross-track (m) | Minimum expanded gap (m) |
|---:|---:|---:|---:|---:|
| 1 | 100 | 31 | 125.72 | 37.06 |
| 2 | 56 | 30 | 126.16 | 36.82 |
| 4 | 34 | 36 | 130.79 | 36.19 |
| 8 | 23 | cap | — | — |

The three accepted centered cases clear the same 29.07 m reserve.
A fixed 8 s hold is not reliable for this crossing. The experiment does
not distinguish loss of feasible controls from numerical nonconvergence.
Centered initialization remains an explicit sensitivity option.

## Closed-loop observations

| Initial spacing (m) | Peer | Previous halt (s) | New halt (s) | Accepted long previews | Peak executed XTE (m) |
|---:|---|---:|---:|---:|---:|
| 140 | steady | 0 | 0 | 0 | 0 |
| 300 | steady | 110 | 110 | 0 | 10.67 |
| 400 | slows 20% at 35 s | 90 | 100 | 1 | 16.34 |

The 400 m trial accepts one long preview at 90 s after 47 iterations.
Its worst expanded gap is 28.98 m against 28.06 m required. The minimum
predicted margin to the buffered bank limit is just 0.010 m. The next
solve reaches the iteration cap. The extra ten seconds also increase
executed peak deviation from 10.99 m to 16.34 m. The two steady trials
also reach the iteration cap in the long fallback. All three retain duty
and halt for review. No passing success or real-time capability is claimed.
