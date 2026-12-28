# P5.5 — Offline receding-horizon COLAV simulation

## Scope and interfaces

This is a **research simulation**, not an onboard decision or control system.
It moves one own ship through the existing parameterized cargo MMG model, with
other vessels independently following scripted, piecewise-linear ground
velocity and explicit heading histories. No particular real ship is treated as
the calibrated model. Seawater and shallow freshwater profile fixtures use
the previous P5.4 conditional parameter package unchanged. No wind or current
is an explicit required scenario assumption. International open-water,
in-sight, ordinary power-driven encounter assessment remains the P5.2 scope;
the freshwater case tests dynamics, not inland navigation rules.

Implementation: `src/shipnav/simulation/closed_loop_colav.py`.

- `SimulationSetup` binds vessel/loading/condition, MMG initial state, current
  actuators, route, chart, profile-specific domain, rule and ranking parameters.
- `ScriptedVessel` defines independent simulation truth, with continuous centre
  positions and explicit velocity/heading switches.
- `SensorSnapshot` provides only current, timestamped observations and external
  risk/clearance evidence. The known synthetic-world roster is cross-checked
  for completeness. This is a simulation oracle, not a real sensor capability.
- `ClosedLoopConfig` sets a finite positive number of execution steps strictly
  shorter than the prediction horizon, cycle budget, optional shorter recovery
  prefix, prediction model and explicitly supplied numerical tolerances.
- `ClosedLoopResult` retains committed actual states, per-cycle planning,
  observation, encounter, clearance and execution-monitor records. State is
  independently replayed with the same profile/model: **not independent
  hydrodynamic validation**.

## Cycle

1. Observe the present world; ingest with the persistent P5.1 tracker and
   predict onto the exact P5.4 grid. Delayed, rejected, missing or incomplete
   observations must not be passed as fresh data. Freshness, completeness and
   scenario context are separate from nominal CPA/domain clearance.
2. Use the persistent P5.2 encounter assessor and the current actual own-ship
   state/actuators, with active route segment, for P5.4 finite candidate rollout,
   static, motion, P5.3 dynamic-domain and rule-proxy gates. Accept only a fresh
   conditionally eligible preferred candidate. Multiple simultaneous duties
   requiring joint review stay in review; a shortlist is not permission.
3. Maintain pending responsibilities across cycles. A nominally clear screen
   or opening range is not enough to release them. Require explicit current
   independent no-risk and past-and-clear evidence, complete fresh observations,
   supported scope, clear static/hold-baseline gates for the target, positive
   opening speed and distance above combined circumscribed hull bounds plus
   scenario margin. For a Rule 13 latch, additionally require the overtaker to
   be demonstrably ahead along the overtaken vessel's explicit heading and
   reassess after releasing the latch. The benchmark's no-risk/clearance
   events are supplied by the synthetic fixture; no autonomous confirmation
   algorithm is implied. No pending responsibility is discarded solely
   because the instantaneous classification has changed.
4. Independently re-integrate the selected **prefix**, using its sampled
   actuators, and compare the replay to the corresponding planned states within
   the numerical tolerance. Recheck state/actuator limits and actual chord
   static-water gate. An independent synthetic truth monitor checks target
   position prediction residuals against the declared error/covariance bound,
   heading residuals when such bounds are available, and circumscribed
   circular hull separating gaps. Split relative chords at target velocity
   change times. These conservative circle/chord checks are not exact physical
   hull motion or a collision classifier; they may reject admissible geometry.
   A monitor violation is recorded without committing the proposed step.
5. Re-observe, replan and recheck from the committed state; never reuse an
   expired preferred candidate when a new plan is unavailable. Recovery begins
   only after pending responsibilities clear; use a separately configured
   recovery prefix and consecutive cycles meeting the cross-track and actual
   ground-course error thresholds. Rejoin is not route completion.

Halt statuses distinguish review, no eligible candidate, replay discrepancy
and simulated truth/execution monitor violations. A halt freezes the simulation
clock at the last committed state; **it does not physically stop a vessel,
generate a safe emergency command or show real-world collision avoidance**.

## Regression fixtures

Run from repository root after installing the normal development dependencies:

```sh
python -m pytest -q tests/test_p55_closed_loop_colav.py
python scripts/run_p55_closed_loop_benchmark.py --json-out results/p55_closed_loop_synthetic_summary.json
```

Fixture cases include repeated no-traffic tracking in salt/fresh water,
two benign observed contacts, two active encounters requiring review, head-on
and overtaking with explicit external clearance then route recovery, premature
overtaking release, missing/delayed observations, position/heading prediction
violations, initial hull overlap and a conservative truth hull monitor halt.
The benchmark tests expected **outcomes**, including expected halts, not a
collision-avoidance success rate. It records actual committed time/steps,
cross-track/progress/course, per-cycle trace, and minimum conservative
truth-hull gap over committed chords (not DCPA or an exact collision distance).
The short-prefix head-on case is expected to halt when the role proxy changes
to unresolved; no old command is reused. Recovery prefix and thresholds
(15 m, 8 degrees, two consecutive cycles in fixture) are illustrative and not
validated manoeuvring or legal limits.

## Remaining work

- Improve history-consistent reassessment during an ongoing manoeuvre (short
  replanning intervals), rather than automatically reclassifying duties from
  changed geometry. Keep external review where ambiguity remains.
- Examine feasible candidate diversity and conservative hull-monitor
  discrepancies; investigate joint planning for multiple active encounters
  and reciprocal target decisions instead of scripted actors.
- Extend independently validated vessel dynamics/uncertainty, disturbances,
  chart integration, coordinated traffic, safety contingencies and
  inland/channel-specific navigation rules. Physical collision prevention,
  emergency control and real sensor validation remain unproven.
- P6 MPC/NMPC should build on these explicit constraints and verification
  interfaces; P5 as a whole is not accepted for operations.

## References

- IMO, Convention on the International Regulations for Preventing Collisions
  at Sea, 1972 (COLREGs): https://www.imo.org/en/About/Conventions/Pages/COLREG.aspx
- US Coast Guard, Navigation Rules Amalgamated, International Rules 7, 8, 13,
  16 and 17: https://navcen.uscg.gov/navigation-rules-amalgamated
  (continued assessment and overtaking duty until finally past and clear;
  these fixture guards are not a legal implementation of the rules).
- Johansen, Perez and Cristofaro (2016), Ship collision avoidance and COLREGS
  compliance using simulation-based control behavior selection with predictive
  hazard assessment, IEEE Transactions on Intelligent Transportation Systems.
  Receding-horizon scenario evaluation is a methodological reference, not
  evidence of compliance by this model.
