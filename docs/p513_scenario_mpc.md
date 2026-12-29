# P5.13 — Cooperative two-vessel scenario MPC experiment

Run `python -m scripts.run_p513_scenario_mpc --json-out results/p513_scenario_mpc.json`.
Independent planning remains the default. Only the synthetic fleet supervisor
can opt in with `FleetConfig.cooperative_mpc=True`. No radio link, handshake,
or operational fallback is modeled. Never use the contract with ordinary
traffic or interpret a simulation halt as a vessel command.

## Algorithm

Adapt the finite set of course/propulsion behaviors and repeated scenario
evaluation in [Johansen, Cristofaro and Perez (2016)](https://doi.org/10.1016/j.ifacol.2016.10.315).
Existing MMG rollouts, dynamic domains, local rule proxies and rank costs
are reused. The 11-candidate grid per vessel is small enough for exact
enumeration. No continuous relaxation, IPOPT or extra solver is required.
The two-party agreement and minimax choice below are project-specific.

1. Evaluate both independent plans. Negotiate only when the give-way ship
   has eligible actions and the stand-on ship has none. Require current exact
   observations, matching time grids, no review flag and complementary roles.
2. Consider stand-on candidates blocked by a traffic conflict alone. Retain
   all motion, static and rule gates. Check both vessels against CV and
   available CTRV over the **execution prefix** (10 s maximum in this fixture).
   With a single observation CTRV falls back to CV. Other unavailable turn
   forecasts prevent an agreement. No averaged trajectory grants clearance.
3. Pair each remaining stand-on candidate with eligible give-way rollouts.
   Check full 100 s MMG proposals in both directions with the observer's
   existing error bounds. For each pairing use the worse of the give-way
   CV and paired costs, plus the paired stand-on cost.
4. For a common stand-on action require two distinct feasible give-way
   rollouts. Minimize worst paired cost across selectable two-offer sets,
   then the lower cost, then IDs. Simulate the first (lower cost) offer.
   Record both IDs and the conditional choice alongside the original local
   decisions. Replan on the next cycle or earlier residual refresh.
5. Retain bilateral encounter checks, stepwise MMG replay, domain and hull
   checks, residual limits and atomic updates. Stop on an unresolved review.
   With two independently ranked plans the independent logic remains active.

## Interpretation

The stand-on ship can advance despite its full-window CV conflict only under
the simulated agreement. A peer ignoring the agreement beyond the prefix
is **not covered**. The alternatives are selected controls, not a distribution
of independent disturbances. Neither recursive feasibility nor safety under
communication loss is established. The synthetic external clearance schedule
from P5.11 remains in place. Reported gaps are bounding-circle separations
over committed simulation steps, not measured ship clearances.

| Fixture | Independent halt | Cooperative result | Agreement cycles | Min committed gap |
|---|---:|---|---:|---:|
| Crossing | 0 s | Rejoined at 242 s | 4 | 25.51 m |
| Overtaking | 0 s | Review at 15 s | 2 | 57.40 m |

At 15 s the overtaker retains its duty, but its nominal screen no longer
supplies potential-risk evidence. The existing assessment requests review.
This partial run is not a completed pass. The crossing case uses external
synthetic clearance evidence available from 120 s.
