# ENC Route Geometry Optimization and Nominal MMG Screen

**Date:** 2026-12-04  
**Branch:** `work/enc-enu-navigation-graph`  
**Workflow:** [run 47258991813](https://github.com/297947/autonomous-navigation/actions/runs/47258991813)  
**Artifact:** `15804188738` (`mmg-route-geometry-optimization-3`)  
**Source ENC/MMG artifact:** run `46598254923`, artifact `15462784121`  
**Model:** pymaneuvering 2.0.1 real MMG `Vessel.pstep()`, KVLCC2_L64

## 1. Objective and compute control

The original ten ENC candidates had identical route lengths (2,954.163 m) and 46 grid nodes each. Their paths differed mainly near the start and goal, while their internal discrete turn counts ranged from four to nine 45° course changes. The initial route search used a distance-only objective and did not explicitly price either heading changes or distance to the safe-water boundary.

Three new paths were generated from the archived ENC safe-water WKB and route metadata. The original ENC source data, original route candidates and 270 MMG runs were not regenerated. The safe-water geometry already includes the KVLCC2_L64 clearance buffer; no second hull buffer was applied.

The new routes use candidate IDs 11–13. Their cell sequences are checked against all ten archived candidates and against one another; none is an exact duplicate.

## 2. Route-search variants

Clearance risk is a distance-equivalent quadratic penalty below a target clearance:

`penalty = weight × edge_length × max(0, (target_clearance - edge_clearance) / target_clearance)^2`

A separate turn penalty is added for each discrete heading-bin change. All variants preserve the 45° maximum heading-change constraint and require every route segment to be covered by the original pre-buffered navigable geometry.

| Candidate | Variant | Turn penalty (m/rad) | Clearance weight | Target clearance | Internal turns | Route boundary clearance |
|---|---|---:|---:|---:|---:|---:|
| 11 | Clearance bias | 0 | 1 | 150 m | 5 | 151.355 m |
| 12 | Turn-smooth + clearance | 10 | 1 | 150 m | 2 | 151.355 m |
| 13 | Wide-clearance + smooth | 100 | 2 | 300 m | 2 | 229.679 m |

All three paths remain 2,954.163 m long. The improvement is geometric: fewer discrete turns and/or more distance from the buffered boundary, not a shorter route.

## 3. Nominal real-MMG results

All three new routes were run once under the same nominal benchmark settings: KVLCC2_L64, initial speed 3.568 m/s, heading offset 0°, Kp=0.8, Kd=1.5, 0.5 s integration step, 1,500 s maximum duration, 150 m lookahead and 75 m cross-track limit.

**3/3 routes reached the goal and were feasible.**

| Metric | Candidate 11 | Candidate 12 | Candidate 13 |
|---|---:|---:|---:|
| Feasible / reached goal | Yes | Yes | Yes |
| Simulation time | 900.5 s | 865.5 s | **863.5 s** |
| Maximum cross-track error | 48.057 m | 48.057 m | **33.644 m** |
| Minimum signed trajectory clearance | 129.949 m | 129.949 m | **211.997 m** |
| Maximum outside excursion depth | 0 m | 0 m | 0 m |
| Total outside chord length | 0 m | 0 m | 0 m |
| Unsafe chord intervals | 0 | 0 | 0 |
| Unsafe duration | 0 s | 0 s | 0 s |
| Maximum rudder angle | 28.487° | 28.487° | **18.152°** |
| Maximum yaw rate | 0.02378 rad/s | 0.02378 rad/s | **0.02015 rad/s** |

Candidate 13 is the strongest nominal result: compared with candidates 11 and 12, it has lower cross-track error, larger signed trajectory clearance, lower rudder demand and a slightly shorter simulation time.

For context, the original ten candidates also passed their nominal screen. Candidate 13's nominal cross-track error (33.644 m) is below the original ten-route nominal maximums; its 863.5 s simulation time is slightly shorter than the fastest original nominal result (867.0 s). This is a benchmark comparison, not a robust-route acceptance claim.

## 4. Multi-condition robustness validation and decision

Candidate 13 was evaluated against all **26 unique run configurations** represented by the original three OFAT campaign matrices. The validation reused the original speed, heading-offset and controller-profile settings, 0.5 s integration step, cross-track threshold and campaign-specific duration caps.

**26/26 unique configurations passed.**

| Metric | Candidate 13 |
|---|---:|
| Feasible configurations | 26/26 |
| Pass rate | 100% |
| Maximum cross-track error | 48.749 m |
| Minimum signed safe-water clearance | +206.627 m |
| Maximum outside excursion depth | 0 m |
| Total outside chord length | 0 m |
| Unsafe chord intervals | 0 |
| Unsafe duration | 0 s |
| Geometry metric coverage | 26/26 |

Candidate 13 is the only one of the eleven compared routes that passes all three hard gates: every unique configuration feasible, maximum cross-track error no greater than 75 m, and no sampled excursion outside the pre-buffered safe-water geometry.

The candidate-13 robustness workflow executed 26 calls. One 1,500 s nominal call exactly duplicated the initial candidate-13 nominal screen from run `47258991813`; the raw outputs were verified identical. Thus there are 26 unique candidate-13 run configurations, 25 unique additional configurations beyond the initial nominal screen, and one redundant nominal call. The duplicate fine-campaign nominal configuration from the original 270-case matrix was also skipped. The redundant result is retained for audit but is not treated as independent evidence.

The final common-matrix comparison [run 47261114903](https://github.com/297947/autonomous-navigation/actions/runs/47261114903), artifact `15806775703`, merged candidate 13 with the original ten routes on the same 26 unique configurations. It rebuilt 33 speed plans and three Pareto rankings without executing any MMG simulations. Candidate 13 is the only hard-gate accepted route and is priority order 1 in all three preference rankings.

Candidate 13 is therefore the leading **KVLCC2_L64 benchmark route** under the declared deterministic test matrix. This is not target-vessel physical validation, an operational navigation recommendation or a safety certificate.

## 5. Provenance and limitations

- Route generation reused the original ENC metadata and `navigable_water_enu.wkb`; no ENC re-download or reprocessing was required.
- The three nominal MMG simulations were new because the route geometries are new. No original route simulation was repeated.
- The original 270-case OFAT results remain unchanged.
- The paths are grid-based polylines. A turn penalty reduces discrete course changes but does not create continuous-curvature or actuator-feasible paths by itself.
- The MMG results are KVLCC2_L64 benchmark evidence on static ENC geometry, not thesis target-vessel physical validation.
- No moving traffic, COLREGs, environmental disturbances, tide, squat, dynamic UKC or oriented swept-hull check is included.
- These are offline research simulations, not a navigation product or safety certificate.
