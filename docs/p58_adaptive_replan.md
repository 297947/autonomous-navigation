# P5.8 reciprocal passage and residual-triggered replanning

The offline fleet supervisor can request fresh observations and independent
replanning before a fixed execution prefix ends. Set
`FleetConfig.residual_replan_fraction` to a number strictly between 0 and 1.
The default `None` preserves P5.7 fixed-prefix scheduling and cycle-based rejoin.

Each directed forecast is checked against both endpoints of each replay step.
The supervisor compares position error with the existing padded position bound
and wrapped heading error with the existing heading bound. A positive bound
can trigger early replanning when its configured fraction is reached. A zero
bound retains the original hard check. Any failed hard check still rejects the
sample fleet-wide, even when another observer requested an early refresh.
Only after a successful atomic commit can a remaining prefix be discarded.
The cycle trace records the largest triggering ratio, observer, peer, error type
and sample time. At a normal prefix boundary the next decision is already due.
Cycle limits still apply. A refresh in the final cycle can exhaust the budget.

Adaptive mode checks route recovery on each committed step. The required
consecutive sample count is rejoin_cycles times the nominal execution_steps.
Any departure from the cross-track or course tolerance resets the count.
Outstanding duties preclude rejoin. The benchmark requires 20 consecutive
one-second samples within 15 m and 8 degrees for each ship.

## Reproduction

Run from the repository root with the project installed.

    python -m pytest -q tests/test_p57_reciprocal_colav.py tests/test_p58_adaptive_replan.py
    python -m scripts.run_p58_adaptive_replan --json-out results/p58_adaptive_replan.json

The paired control and adaptive scenarios share a 720 m initial separation,
10 s maximum prefix, 100 s forecast horizon, 12 m and 12 degree peer error
bounds and a synthetic open-water rectangle enlarged to accommodate the
recovery lookahead. The adaptive cases refresh at 60% of either bound.
This experimental fraction has no real-vessel calibration. Ground velocity
and heading are still forecast as constant between observations. The simulator
uses truth for monitoring, while each local planner receives current observations.
Real sensors would require independent residual estimation and latency handling.

| Scenario | Last committed epoch | Minimum hull-circle gap | Outcome |
| --- | ---: | ---: | --- |
| Fixed, sample 0 on both ships | 19 s | 500.84 m | Heading bound exceeded at proposed 20 s |
| Adaptive, sample 0 on both ships | 314 s | 170.61 m | Both rejoined |
| Adaptive, samples 0 and 1 | 285 s | 179.60 m | Both rejoined |

The fixed case ends early, so its gap cannot be compared as a passing distance.
The two adaptive cases exercise the same provisional cargo geometry under
different empirical hydrodynamic samples. Their peak lateral excursions reach
roughly 196 and 223 m respectively. The benchmark checks that longitudinal
ordering reverses before bilateral clearance. Independent synthetic confirmation
is supplied from 100 s onward, subject to the existing clearance guards.
This leaves autonomous clearance inference, confined waters, mixed encounters
and independently validated vessel geometries for further work. Results apply
only to the specified numerical simulation.
