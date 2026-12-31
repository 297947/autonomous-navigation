# P5.4 — finite MMG trajectory candidates and independent conditional gates

Status: offline research implementation; not onboard software, a full NMPC
optimizer, a manoeuvring assessment, regulatory compliance or certified safety.

## Motivation and scope

Johansen et al. (2016), [Ship Collision Avoidance Using Scenario-Based Model
Predictive Control](https://doi.org/10.1016/j.ifacol.2016.10.315), describes
alternative course-offset/propulsion behaviours evaluated over a prediction
horizon. P5.4 implements an independent, smaller finite scenario lattice
with explicit **forward-only** shaft targets, actual project MMG integration,
and separate rejection and ranking. It is not a reproduction of that algorithm,
does not implement reverse/emergency stopping, and does not execute or authorize
an action. P6 symbolic MMG/MPC/NMPC and P5.5 receding-horizon closed-loop
simulation remain separate work.

The [International Navigation Rules](https://www.navcen.uscg.gov/navigation-rules-amalgamated)
and [IMO COLREG overview](https://www.imo.org/en/ourwork/safety/pages/preventing-collisions.aspx)
motivate the limited Rules 13–17 proxy conditions below. Rules 7–8 require
actual assessment and checking of effectiveness; finite horizon/threshold
checks are not their implementation. Scope is explicitly international open
water, ordinary power-driven underway vessels, in sight, zero current and no
wind for the current dynamics integration. Inland/narrow-channel/TSS,
special vessel statuses, restricted visibility, uncertain context, actuated
emergencies, squat/UKC and environmental effects require separate work.

## Interfaces and algorithm

`shipnav.local_planner.trajectory_planner.plan_local_trajectories` requires:

- P5.1 immutable `VesselProfile`, explicit consistent navigation geometry,
  P5.3 `DynamicDomainProfile`, and `ResearchLimits` bound to the same
  profile/loading/condition ID. Limits are source-labelled; any profile
  documented rudder upper limit is enforced, not silently exceeded.
- Initial MMG pose, current rudder/shaft actuator sample, scenario-specific
  speed/sway/yaw limits, own explicit applicability, and caller-asserted
  traffic snapshot completeness (not inferred from absence of targets).
- P4 `PathCandidate` converted using `RouteReference.from_path_candidate`,
  or explicit local polyline in ENU. Caller supplies correct current route
  segment. Reuses existing `lookahead_target`/projection/rate-limit helpers.
  Route projection on self-intersecting paths is not resolved by this step.
- Matched `PlanningContact` raw P5.2 observation and P5.1 prediction path
  (same ID/observation timestamp), including explicit heading or unknown
  orientation, model error bounds and exact common integration time grid.
  Tracker may predict a filtered pose; raw rule evidence remains separate.
  All trajectory inputs use ENU, and through-water body velocity is rotated
  to ENU only under the explicitly declared zero-current scenario.
- Explicit `StaticWater` source bound to profile/loading/condition, own
  pose error bounds, domain-screen configuration, rule-proxy and cost
  coefficients. A missing static-water source blocks recommendation.

### Finite candidate rollouts

1. Maintain-current-heading/shaft baseline; then Cartesian product of bounded
   heading offsets and nominal-shaft factors, including zero offset and factor
   one for route-following. A nonzero offset targets initial heading plus
   offset for the specified hold time, then the existing LOS reference.
   The latter phase is a return **attempt**, not confirmed recovery. The
   shaft target remains fixed for the horizon. Each candidate starts from
   the same actual initial state and uses a fresh backend from the selected
   profile; no history or actuator state leaks from another candidate.
2. Heading PD, rudder clipping, sampled rudder and shaft rate limits and
   backend `step` at every integration sample. Forward shaft factors in
   (0,1] scale nominal shaft speed, **not vessel speed or power**. Backend
   validity-domain failures, state limits and malformed integration outputs
   block/review candidates rather than substituting point-mass dynamics.
3. Recheck stored timestamps, initial state, motion/actuator limits, sampled
   actuator-rate change, ENU velocity, chord speed and own domain speed/condition
   scope. This is a separate output check, not independent re-integration of
   the dynamics or a proof of constraints between samples. Sample updates
   are zero-order held commands, not fully simulated continuous actuator
   servodynamics. P5.3 checks declared centre chords between samples; curvature
   and unmodelled dynamics require independently supplied residual bounds.
4. Static water: raw rectangular synthetic safe-water extent is shrunk by
   circumscribed hull + reference offset + own position error + explicit
   clearance; convex containment covers each centre chord. Alternatively,
   P4's source-provided prebuffered Polygon/MultiPolygon can be checked using
   optional Shapely: declared buffer must cover the same margin, and the
   whole centre polyline must be strictly covered without touching boundary.
   Actual buffer provenance, tide, depths, datum consistency, chart age,
   traffic/obstruction completeness, squat and UKC are external, not proven
   by a buffer label. Invalid/absent geometry or optional dependency => review,
   never automatic clearance.
5. Dynamic checks: feed each completed simulated own path and **every**
   contact path on its exact timestamp grid into P5.3; hull, own-domain and
   uncertainty-expanded layers all must be nominally clear. Any possible
   intrusion blocks candidate, unknown requires review. No least-bad fallback
   permitted, even if all paths are currently intersecting. The axis-gap bound
   is not actual DCPA or a collision probability.
6. Rule applicability is assessed once per real/synthetic snapshot using
   persistent P5.2 `EncounterAssessor` and the maintain-heading/shaft
   baseline screen. Potential or unknown baseline evidence overrides an
   incompatible external nominal/no-risk label; nominal clear does not
   establish absence of collision risk. The planner never evaluates or
   releases a Rule 13 latch at future simulated time. Missing latched contact,
   ambiguous rules, conservative-assumption flags, unsupported scope and
   unconfirmed completeness prevent a recommendation. Rule 17 escalation
   is explicitly referred for external review.

### Rule proxies (not full rule compliance)

| P5.2 responsibility | Nominal P5.4 check |
| --- | --- |
| Mutual head-on | Early realized ground-course change to starboard (negative ENU), without initial port deviation beyond a configured tolerance before reaching the threshold. Merely commanding a negative heading offset is insufficient. Does not prove port-to-port passing or completion. |
| Crossing give-way | Early realized course change or speed reduction and moving straight-target-track crossing check. A crossing ahead/near the target line is blocked; crossing astern or no crossing observed within horizon is a conditional proxy only. Turning/ambiguous target track => review. |
| Overtaking give-way | Retain duty, check all trajectory margins, no prescribed side or automatic past-and-clear release. |
| Initial stand-on | Retain nominal ground course and speed within explicit scenario tolerances; do not derive Rule 17 escalation from CPA or change the supplied stage. |
| Independently assessed no-risk / uncertain | Preserve explicit independent no-risk evidence only when not contradicted by baseline, otherwise require review for unresolved applicability. |

Course change, action timing, pass-astern margin, stand-on tolerances and
minimum course speed are engineering fixture settings, **not legal or
calibrated thresholds**. The crossing calculation uses the target's initial
ground-track axis on a straight-target scenario, not its actual heading,
and interpolates relative crossing coordinates inside each chord. No crossing
observed is not proof of an eventual safe passage. Rule checks are nominal,
not a robust proof under heading/position uncertainty or future target actions.
No emergency manoeuvre selection; continuing to assess beyond the horizon and
until past-and-clear remains required externally.

### Candidate ranking

Only candidates that pass the conditional motion, static water, all dynamic
layers and all rule proxies are scored, with explicit nonnegative weights:
mean and terminal cross-track errors, deficit from nominal along-route
progress, mean rudder magnitude as fraction of its bound, mean absolute
shaft deviation from nominal, and lower-bound clearance penalty. Distance
terms normalized by distance scale. Shaft deviation is **not** estimated
fuel or energy. Use deterministic ID tie-breaks. Report all rejection/review
reasons, actual sampled states and control values, score components, contacts
and per-contact screen results. Multiple active duties may have ranked
jointly-screened candidates for research analysis but never a preferred
candidate without external joint review. No eligible => no preference.
Even a returned preferred ID is a conditional research ranking, not authority
to apply the simulated sampled controls.

## Synthetic reproductions

```bash
PYTHONPATH=src:. python -m unittest discover -s tests -p 'test_p54_trajectory_planner.py' -v
PYTHONPATH=src:. python scripts/run_p54_trajectory_benchmark.py \
  --json-out results/p54_trajectory_synthetic_summary.json
```

12 deterministic named fixtures, each seven candidates: maintain baseline and
3 heading offsets (0, -35, +35 degrees) crossed with 2 shaft factors (1, 0.8).
Main fixtures use the existing conditional approximately 1,000 t seawater
single-screw backend, 100 s horizon, 1 s integration. Geometry LOA 51.5 m and
max beam 9 m are explicitly assumed for fixtures; domain and rate/limit/error
parameters not calibrated to real traffic. The optional freshwater H/T=1.2
resistance-only profile runs a separate 20 s no-traffic fixture through same
interface. No old MMG equations changed. No new claims about stopping,
shallow-water turning, safe passing or real traffic accuracy.

| Scenario | Conditional eligible candidates | Preferred ID returned? |
| --- | ---: | --- |
| No traffic in declared complete test snapshot | 7 | yes |
| Head-on | 2 | yes |
| Crossing give-way | 3 | yes |
| Head-on + independently assessed clear target | 2 | yes |
| Two active head-on duties | 2 | no, joint review |
| Initial stand-on / baseline conflict | 0 | no |
| Overtaking | 4 | yes, duty retained |
| Initial domain/hull intrusion | 0 | no |
| Missing uncertainty | 0 | no, review |
| Missing static water | 0 | no, review |
| Unknown navigation regime | 0 | no, review |
| Freshwater shallow-resistance no-traffic | 7 | yes |

The tests also include sampled actuator bounds, chart corridor rejection,
mutated data revalidation, attempted route return, missing latched contact,
scope rejection, optional Chart Polygon hole check, and preservation of
unknown/no-risk distinctions. All named scenarios are constructed simulations,
not real AIS or operational validation. The next work package P5.5 is recurrent
prediction, replanning and actuator execution **in simulation only** with route
recovery and multi-vessel interactions; uncertainty calibration, inland rule
applicability and independent model verification remain separate gates.
