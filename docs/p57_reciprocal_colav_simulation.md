# P5.7 reciprocal multi-vessel MMG simulation

Research simulation only. A result is not a command to a real vessel or proof of
operational compliance or safety.

## Interface and execution semantics

`run_reciprocal_colav(participants, fleet)` uses a roster of
`FleetParticipant(setup, config, tracking, encounter, sensor)` objects. Each
participant supplies its own P5.4 profile, MMG model, route, motion/actuator
constraints, dynamic domain, tracking and encounter policy. Profiles are not
hard-coded to one vessel. Published parameter identity, loading and constraints
must remain internally consistent. Distinct participants may use the same
profile or distinct profiles; reusing one profile ID for different numeric
parameters is rejected. A shared simulation clock, calculation step, execution
prefix and cycle budget are required, as are a common declared water density and
depth (depth is reconstructed from the profile draft and H/T when supplied).
This is not a spatially varying water-field model.

1. Freeze the common current observation epoch; each sensor receives only its
   own copied state and the other vessels' **current** immutable truth poses.
   Sensors can simulate missing, stale or biased measurements. The example
   sensors are synthetic, not AIS/radar fusion.
2. Each participant independently tracks and predicts its peers, assesses
   encounters, applies P5.6 continuation/clearance, evaluates local MMG
   candidates and selects its conditional preference. No peer's chosen
   command, candidate path or next state is supplied to another planner.
3. The separate supervisor checks roster completeness and conditional
   eligibility, then bilateral encounter/responsibility consistency, including
   overtaker identity for overtaking. Unresolved or contradictory decisions
   trigger review rather than an arbitrary winner or command exchange.
4. For each proposed common execution sample, independently replay each
   selected actuator input through its own MMG backend. Check numeric replay,
   own motion limits and P5.6 committed history bounds.
5. Check every pair's minimum relative-centre separation along the step's
   linear chords, less circumscribing hull radii, against an explicit truth
   margin. Check each vessel's actual two-node path against static water
   constraints and both directions of the expanded P5.3 domain screen. Check
   the realised peer positions/headings at the step endpoints against each
   observer's own forecast grid and stated uncertainty bounds.
6. Commit the common sample to every history or to none; never advance one
   vessel's executed trajectory ahead of another. Stop on review, absent
   eligible action, replay failure or independent monitor failure. A failed
   sample is timestamped separately from the last committed epoch. A simulator
   halt is not a real-world fail-safe manoeuvre.

All participating histories have the same committed timestamps. The result
records per-vessel selected candidates, per-peer roles/gates, clearance and
continuation history, committed steps, route error, minimum committed truth hull
gap (including the initial state), per-cycle forecast residual maxima over
committed steps, and a typed halt event with actor/peer where available.
Full route recovery is reported only if all pending duties are cleared and all
previously avoiding vessels satisfy their individual rejoin criteria. Sensor or
configuration programming errors are not treated as a certified contingency
policy. Model integrations are discrete numerical approximations; the chord
monitor does not prove continuous-time exact curved-hull clearance.

## Deterministic regression evidence

Run:

```bash
python -m scripts.run_p57_reciprocal_colav_benchmark --json-out results/p57_reciprocal_colav_synthetic_summary.json
python -m pytest -q tests/test_p57_reciprocal_colav.py
```

| Scenario | Expected and observed status | Last committed time |
| --- | --- | ---: |
| Two independent profile samples, reciprocal head-on | budget completed; both vessels manoeuvre | 20 s |
| Head-on, longer 10 s planning prefix | heading forecast residual monitor halt at proposed 20 s | 19 s |
| Three independent participants, separated parallel routes | budget completed | 10 s |
| Freshwater H/T=1.5, separated parallel routes | budget completed | 10 s |
| Missing peer observation at t=5 s | review halt | 5 s |
| Biased peer observation | position residual monitor halt | 0 s |
| Initially overlapping circumscribed hulls | truth margin halt | 0 s |
| Close head-on without eligible candidate | no eligible action | 0 s |

The two heterogeneous prior samples use the same provisional cargo design
geometry/loading in a given water condition, with distinct empirical-prior
hydrodynamic coefficients, not two calibrated real ships of different sizes.
The benchmark records loading, derivatives and profile references. The
three-vessel case demonstrates roster handling and synchronization, not
resolution of three simultaneous active conflicts. No complete reciprocal
head-on pass/rejoin is claimed. The nominal successful prefix still has both
avoidance responsibilities pending at t=20 s. Forecast bounds, time budgets,
synthetic hull sizes and domain scenarios are explicit research fixture
assumptions, not validated physical or regulatory safety thresholds.

## Next development

P5.8: sustained multi-vessel interaction through pass-and-clear and route
rejoin, mixed crossing/overtaking duty consistency, forecast adaptation with
conservative residual budgets, and regression on independently prepared
profiles across dimensions, loading and propulsion. Extend validity evidence
against independently sourced manoeuvring data before considering operational
integration. Current shallow-water option still changes resistance only,
not full shallow-water manoeuvring, squat or bank effects.
