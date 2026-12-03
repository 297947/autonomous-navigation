# MMG Route-Following Robustness Report

**Date:** 2026-12-01  
**Project:** 297947/autonomous-navigation  
**Branch:** work/enc-enu-navigation-graph  
**Evidence:** [GitHub Actions run 46576434915](https://github.com/297947/autonomous-navigation/actions/runs/46576434915), artifact 15452123926

## 1. Objective and scope

This campaign tests whether the ten ENC-derived heading-constrained A*/Yen route candidates remain trackable when one operating parameter is changed at a time. It uses the real pymaneuvering 2.0.1 Vessel.pstep() MMG integrator through the project adapter.

This is a deterministic one-factor-at-a-time (OFAT) sensitivity campaign. It is not a Monte Carlo campaign, a combined-factor study, target-vessel physical validation or a navigation safety certification.

## 2. Fixed model, controller and constraints

| Parameter | Setting |
|---|---:|
| Benchmark model | KVLCC2_L64 (1:5 KVLCC2 fixture) |
| Initial nominal speed | 3.568 m/s |
| Integration step | 0.5 s |
| Look-ahead distance | 150 m |
| Goal radius | 75 m |
| Maximum simulation time | 1,200 s |
| Baseline controller | Kp=0.8, Kd=1.5 |
| Rudder angle limit | ±35° |
| Rudder command slew limit | 5.14296°/s |
| Yaw-rate limit | 0.05 rad/s |
| Speed bounds | 1.0–5.5 m/s |
| Cross-track limit | 75 m |
| Water constraint | Exact ENC-derived buffered safe-water WKB geometry |

The speed controller gains remain fixed at Kp=0.15 and Ki=0.01. The heading controller uses the existing PymaneuveringColavController. Rudder slew limiting is a command-rate constraint, not an independently identified physical rudder actuator model.

## 3. OFAT scenario matrix

| Scenario | Speed (m/s) | Heading offset | Controller gains |
|---|---:|---:|---|
| Nominal | 3.568 | 0° | Kp=0.8, Kd=1.5 |
| Speed low | 2.8 | 0° | Kp=0.8, Kd=1.5 |
| Speed high | 4.2 | 0° | Kp=0.8, Kd=1.5 |
| Heading -15° | 3.568 | -15° | Kp=0.8, Kd=1.5 |
| Heading -10° | 3.568 | -10° | Kp=0.8, Kd=1.5 |
| Heading +10° | 3.568 | +10° | Kp=0.8, Kd=1.5 |
| Heading +15° | 3.568 | +15° | Kp=0.8, Kd=1.5 |
| Low heading gain | 3.568 | 0° | Kp=0.6, Kd=1.5 |
| High heading gain | 3.568 | 0° | Kp=1.0, Kd=1.5 |
| High yaw damping | 3.568 | 0° | Kp=0.8, Kd=2.0 |

Each scenario was executed against all ten candidate routes: **10 scenarios × 10 routes = 100 real MMG simulations**.

## 4. Results

**88 / 100 simulations feasible (88%).**

| Scenario | Feasible | Pass rate | Dominant failure |
|---|---:|---:|---|
| Nominal | 10/10 | 100% | None |
| Speed 2.8 m/s | 10/10 | 100% | None |
| Speed 4.2 m/s | 10/10 | 100% | None |
| Heading -15° | 1/10 | 10% | 9 cross-track-limit violations |
| Heading -10° | 10/10 | 100% | None |
| Heading +10° | 10/10 | 100% | None |
| Heading +15° | 10/10 | 100% | None |
| Kp=0.6 | 7/10 | 70% | 3 safe-water geometry violations |
| Kp=1.0 | 10/10 | 100% | None |
| Kd=2.0 | 10/10 | 100% | None |

### 4.1 Candidate-level pass rate

| Candidate | Feasible scenarios | Pass rate | Failed scenarios |
|---|---:|---:|---|
| 1 | 9/10 | 90% | Kp=0.6 |
| 2 | 8/10 | 80% | Heading -15°, Kp=0.6 |
| 3 | 8/10 | 80% | Heading -15°, Kp=0.6 |
| 4–10 | 9/10 each | 90% | Heading -15° |

### 4.2 Failure analysis

**Initial heading -15°**

- Candidate 1 reached the goal.
- Candidates 2–10 exceeded the 75 m cross-track limit; maximum measured cross-track error was 76.369 m.
- These failures occurred after 29 s in the simulated runs.
- The sampled trajectories remained inside the buffered safe-water polygon. This is a route-tracking error, not a grounding/geometry violation.
- The +15° case passed 10/10. The directional asymmetry indicates that initial heading error interacts with local route geometry and available water; absolute heading error alone is not a sufficient descriptor.

**Reduced heading gain Kp=0.6**

- Candidates 1–3 left the buffered safe-water geometry.
- The maximum length of the first violating 0.5 s trajectory segment outside the polygon was 0.9979 m.
- Candidates 4–10 passed.
- Kp=1.0 passed 10/10 under the same nominal speed and heading condition.

**Speed sensitivity**

- All routes passed at 2.8, 3.568 and 4.2 m/s.
- At 2.8 m/s, candidate 2 required 1,193 s to reach the 75 m goal radius, only 7 s below the configured 1,200 s simulation cap. Rerun boundary cases with a longer cap before making claims about schedule robustness.
- At 4.2 m/s, the maximum yaw rate across routes was 0.0298 rad/s, below the 0.05 rad/s limit.

### 4.3 Geometry metric semantics

min_buffer_margin_m is an unsigned point-to-boundary distance. It is not a signed clearance measure if a trajectory segment crosses outside the polygon.

Each trajectory row records outside_segment_length_m for its sampled integration segment; route-level unsafe_segment_length_m accumulates outside lengths up to termination. The simulation stops at the first detected hard-constraint violation. This is a sampled centreline check; it is not an oriented swept-hull calculation.

## 5. Reproducibility

Run the campaign with the pinned optional dependencies and the command shown in README.md, section 10.

The workflow artifact includes:

- robustness_summary.csv
- robustness_by_scenario.csv
- robustness_by_candidate.csv
- trajectory_index.csv
- robustness_pass_matrix.png
- Per-scenario MMG trajectories, GeoJSON, metadata and route-following plots
- The exact ENC-derived buffered safe-water WKB geometry

## 6. Interpretation and next experiments

The first OFAT sweep shows that the baseline route-following result is not invariant to operating conditions. The strongest failure mode is the -15° initial heading offset; a reduced heading gain also causes three candidates to leave safe water. Candidate ranking must therefore consider route-tracking tolerance, controller dependence and water-boundary margin in addition to graph cost and route length.

Next steps:

1. Refine the negative-heading boundary using -5°, -7.5°, -12.5° and -15°.
2. Refine heading-gain sensitivity using Kp=0.65, 0.70, 0.75 and 0.80.
3. Increase the low-speed simulation cap to 1,500 s.
4. Run selected combined heading/gain cases after the individual boundaries are understood.
5. Repeat after the thesis-target-vessel parameters and their sources/uncertainties are established.

## 7. First-order boundary refinement

The follow-up 80-simulation campaign is documented separately in [MMG route robustness boundary refinement report](mmg_route_robustness_refinement_report.md), run [46579017290](https://github.com/297947/autonomous-navigation/actions/runs/46579017290), artifact `15453564394`.

## 8. Limitations

- KVLCC2_L64 is a 1:5 KVLCC2 benchmark fixture, not the thesis target ship.
- The chart, static obstacle geometry and controller are fixed; no moving targets, COLREGs, wind/current, tide, squat or dynamic UKC are included.
- The sweep is deterministic and one-factor-at-a-time; no random disturbances or factor interactions were tested.
- The rudder slew limiter is not an identified actuator model; propeller dynamics are not independently modelled.
- No independent MARIN time histories or thesis-target-ship trials are used for physical validation.
- The Kartverket ENC fixture is CC BY 4.0 and is used for offline research simulation only; this system is not a navigation product.


## 9. Three-campaign and geometry-metric correction

The 80-case refinement and 90-case fine-boundary campaign are now consolidated with this original 100-case sweep. The combined deterministic matrix contains 270 simulations (209 feasible). The unsigned `min_buffer_margin_m` is no longer interpreted as a signed safety margin.

The archived trajectories have been reprocessed against the original already-buffered ENC WKB without rerunning MMG. See [MMG route-robustness fine-boundary and geometry-metric report](mmg_route_robustness_fine_boundary_report.md) for corrected signed clearance, excursion depth, outside length/duration, candidate pass rates, duplicate-condition accounting and observation-window limitations.
