# P6.6.6 | Comparing separating directions after a reserve veto

The [paired audit](../results/p666_baseline.json) holds position, velocity,
domain sizing, heading, uncertainty and target predictions fixed. It scores
the optimizer's original guide direction with the independent screen's
relative chord and body supports. This isolates the direction effect.
The fixed-direction number below is a replay score, not an IPOPT residual.
The independent value must match the original screen minimum on every
branch within 1e-8 m. Branch order is CV, negative turn, positive turn,
slowdown. Angles are measured from the simulation x axis.

## Original rejected previews

At 90 s both grids have a 28.058755 m reserve. Both attain their smallest
screen gap in the negative-turn hypothesis on [177, 178] s of simulation
time, 87 s into the prediction. This is a forecast and does not use the
future motion of the simulated peer.

| Tail (s) | Missed segments | Guide angle | Screen angle | Guide score (m) | Screen score (m) |
|---|---:|---:|---:|---:|---:|
| 8 | 9 | 80.352° | 83.268° | 28.409 | 27.417 |
| 4 | 8 | 80.352° | 83.277° | 28.402 | 27.408 |

Across the full negative-turn branch the minimum replay score using each
segment's guide direction exceeds 28.18 m in both solves. The independent
finite set omits some useful directions. This accounts for the changed
reserve decision under identical replay geometry. Neither projection is
a physical measurement of hull clearance.

## One extra solve in a serial experiment

The [runner](../scripts/run_p666_axes.py) wraps the P6.6.5 solve in a
process-local context. Only a numeric replay with nonnegative bank margin
that passes the motion, static, rule and traffic checks but misses the
required reserve can trigger a retry. Each deficient segment and branch
gets one additional fixed plane using its best independent screen direction.
All original planes, safety margins, initial guesses, move grids, speed
padding and solver settings stay in place. At most one extra solve per
grid is allowed. The replay geometry can change again, so the original
channel preview still checks every returned trajectory. A solver failure
or veto remains a rejection. No direction is added to the independent
acceptance screen. Default simulation settings are unchanged.

## Reproduction

Use Python 3.11 and the project extras.

    python -m pip install -e ".[dev,mpc-casadi]" casadi==3.7.2
    export OPENBLAS_NUM_THREADS=1
    python -m pytest -q tests/test_p53_dynamic_domain.py tests/test_p66{5,6}_*.py
    python -m scripts.audit_p666_axes > results/p666_baseline.json
    python -m scripts.run_p666_axes > results/p666_axes.json

## Rolling results

[All traces](../results/p666_axes.json) use a 200 m strip. Compare with
the archived P6.6.5 segment-speed arm. All runs end in review.

| Scenario | Previous halt (s) | New halt (s) | New peak cross-track (m) | Executed minimum hull gap bound (m) |
|---|---:|---:|---:|---:|
| 140 m steady | 0 | 0 | 0 | no execution |
| 300 m steady | 110 | 110 | 10.67 | 98.99 |
| 400 m slowing | 90 | 110 | 21.87 | 154.85 |

The steady cases never reach a reserve retry. At 90 s in the slowing
case, the eight-second tail took 42 iterations before rejection, then
35 more with nine added planes. The usual trace lists the final solve.
The retries array records both costs. The new minimum of 28.061052 m
exceeds the reserve by only 0.002296 m. Buffered bank margin is 0.010225 m.
The unchanged short lateral solution passes at 100 s. At 110 s both
eight- and four-second long attempts hit the iteration cap. No further
direction retry is possible without a valid numeric candidate.

The previous peak was 10.99 m over a shorter prefix. This does not
establish improved tracking or a robust pass. The maximum-speed
P6.6.3 baseline halted at 100 s. Preserve that default. Next isolate
feasibility versus convergence at the new 110 s state and test
sensitivity to the tiny predicted margins before considering wider use.
