# Candidate 14: G2 continuous-curvature smoothing and 26-configuration MMG validation

**Date:** 2026-12-07  
**Branch:** work/enc-enu-navigation-graph  
**Source route:** candidate 13 from geometry optimization run [47258991813](https://github.com/297947/autonomous-navigation/actions/runs/47258991813), artifact 15804188738  
**Candidate 14 geometry and nominal MMG:** run [47283589380](https://github.com/297947/autonomous-navigation/actions/runs/47283589380), artifact 15815959465  
**Candidate 13 robustness baseline:** run [47259764821](https://github.com/297947/autonomous-navigation/actions/runs/47259764821), artifact 15806415285  
**Candidate 14 robustness and paired comparison:** run [47737708292](https://github.com/297947/autonomous-navigation/actions/runs/47737708292), artifact 16024807083  
**Model:** pymaneuvering 2.0.1 real MMG Vessel.pstep(), KVLCC2_L64

## 1. Scope and compute control

Candidate 14 is a continuous-curvature geometry derived from the previously accepted candidate 13. It is not a new ENC route search and does not modify the source ENC, original buffered safe-water polygon or candidate-13 data.

The smoothing workflow:
- reused candidate 13 route points, source metadata and pre-buffered safe-water WKB;
- did not re-read or reprocess the source ENC;
- did not apply a second hull buffer;
- executed zero MMG simulations during geometry generation.

The subsequent robustness workflow evaluated candidate 14 against the same 26 unique deterministic run configurations used for candidate 13. It executed 25 new MMG simulations and reused the already completed candidate-14 nominal result as the remaining configuration. Candidate 13's 26-run baseline artifact was downloaded read-only; no candidate-13 MMG run, original 270-case OFAT run, 32-run interaction study or six-run boundary refinement was repeated.

## 2. Continuous-curvature construction

Candidate 13 was a grid-derived polyline with two internal 45° course changes. Candidate 14 replaces each corner with a symmetric clothoid–circular-arc–clothoid fillet.

The resulting path is G2-continuous: position, tangent and curvature are continuous at the straight/transition/arc joins. Curvature rate is bounded and piecewise constant within the clothoid ramps; it may jump at ramp boundaries and is not claimed to be continuous.

| Parameter | Candidate 14 |
|---|---:|
| Parent candidate | 13 |
| Candidate ID | 14 |
| Source route length | 2,954.163 m |
| Smoothed design length | 2,930.157 m |
| Length change | -24.006 m (-0.813%) |
| Maximum deviation from candidate 13 | 22.401 m |
| Internal corners | 2 |
| Turn angles | +45°, -45° |
| Clothoid setback at each corner | 154.176 m |
| Maximum curvature | 0.004 m⁻¹ |
| Minimum turn radius | 250 m |
| Maximum curvature rate | 0.000040 m⁻² |
| Sample spacing | 2 m |
| Maximum chord-approximation error bound | 0.002 m |
| Initial-heading / first-tangent difference | 7.960° |

The initial-heading difference remains explicit; this change did not add a goal-heading constraint or change the initial ship state.

## 3. Continuous geometry and safe-water validation

The route and its conservative discretization envelope were checked against the exact pre-buffered safe-water geometry reused from candidate 13.

| Geometry check | Result |
|---|---:|
| Minimum sampled route-boundary clearance | +229.679 m |
| Conservative minimum clearance after chord-error allowance | +229.677 m |
| Conservative numerical envelope covered by safe water | Yes |
| Additional hull buffer | None |
| Source safe-water WKB reused | Yes |

The 0.002 m chord-error bound accounts for the sampled representation of the designed curve. It is not an additional vessel-hull margin. The reported clearance is relative to the KVLCC2_L64 pre-buffered chart geometry, not a dynamic or operational safety distance.

## 4. Nominal real-MMG screen

Candidate 14 passed one nominal real-MMG run under the same benchmark controller and integration settings used for the route-feasibility screen.

| Metric | Candidate 14 |
|---|---:|
| Initial speed | 3.568 m/s |
| Time step | 0.5 s |
| Simulation time to goal | 842.0 s |
| Reached goal | Yes |
| Maximum cross-track error | 31.628 m |
| Minimum signed safe-water clearance | +218.044 m |
| Maximum outside excursion depth | 0 m |
| Total outside chord length | 0 m |
| Unsafe chord intervals | 0 |
| Unsafe duration | 0 s |
| Maximum rudder angle | 18.676° |
| Maximum rudder rate | 5.14296°/s |
| Maximum yaw rate | 0.018119 rad/s |

This nominal result is a single KVLCC2_L64 benchmark screen, not a robustness result by itself.

## 5. Candidate-14 26-configuration validation

The candidate-14 matrix matches the candidate-13 matrix on all six configuration fields:

- speed;
- initial heading offset;
- heading-controller Kp;
- yaw-rate damping Kd;
- integration time step;
- maximum simulation duration.

The matrix contains 26 unique run configurations and 24 unique parameter conditions. The two additional run configurations arise because nominal and -15° heading conditions occur under different duration caps; these are not exact duplicate run configurations.

**Candidate 14 passed all 26/26 unique configurations.**

| Metric | Candidate 14 |
|---|---:|
| Feasible configurations | 26/26 |
| Pass rate | 100% |
| Maximum cross-track error | 46.921 m |
| Minimum signed safe-water clearance | +211.385 m |
| Maximum outside excursion depth | 0 m |
| Total outside chord length | 0 m |
| Unsafe chord intervals | 0 |
| Unsafe duration | 0 s |
| Geometry-metric coverage | 26/26 |

The robustness workflow completed 25 new MMG calls. The 1200 s nominal condition was reused from the previously completed candidate-14 nominal screen rather than rerun. Candidate 13's source matrix was not rerun.

## 6. Paired candidate-13 / candidate-14 comparison

Both route candidates were compared on exactly the same 26 unique deterministic configurations. The comparator rejects a missing, extra or duplicate configuration before producing results.

| Metric | Candidate 13 | Candidate 14 | Candidate 14 − 13 |
|---|---:|---:|---:|
| Feasible configurations | 26/26 | 26/26 | — |
| Maximum cross-track error | 48.749 m | 46.921 m | -1.828 m |
| Minimum signed clearance | +206.627 m | +211.385 m | +4.757 m |
| Mean simulation time | 866.962 s | 846.904 s | -20.058 s |

Feasibility transitions:
- both candidates passed: 26;
- candidate 13 only passed: 0;
- candidate 14 only passed: 0;
- both failed: 0.

Both candidates pass all three benchmark hard gates:
1. every unique configuration feasible;
2. maximum cross-track error no greater than 75 m;
3. no sampled excursion outside the pre-buffered safe-water geometry.

Under this paired deterministic matrix, candidate 14 has a lower maximum cross-track error, a larger minimum signed clearance and a lower mean simulation time than candidate 13. These are measured benchmark differences, not evidence of a stochastic success probability or a general performance guarantee.

## 7. Reproducibility

- Candidate 13 source geometry: run 47258991813, artifact 15804188738.
- Candidate 14 geometry and nominal MMG screen: run 47283589380, artifact 15815959465.
- Candidate 13 26-configuration baseline: run 47259764821, artifact 15806415285.
- Candidate 14 26-configuration robustness and paired comparison: run 47737708292, artifact 16024807083.
- Candidate-14 geometry implementation: src/shipnav/global_planner/route_smoothing.py.
- Candidate-14 generation script: scripts/run_route13_continuous_curvature_optimization.py.
- Paired comparator: scripts/compare_mmg_route_robustness_candidates.py.

## 8. Limitations and research boundary

- All MMG evidence in this report uses the KVLCC2_L64 benchmark fixture, not the thesis target-vessel model.
- The 26 configurations are deterministic OFAT conditions, not Monte Carlo, stochastic sea-state or statistical reliability coverage.
- Trajectory geometry is evaluated from saved piecewise-linear centreline samples; it is not an unsampled continuous MMG curve or an oriented swept-hull check.
- The rudder slew limiter is a command-rate constraint, not an identified physical actuator model.
- Static ENC geometry is used. Moving traffic, COLREGs, wind/current, tide, squat and dynamic UKC are not included.
- Candidate 14's G2 geometry and 26/26 KVLCC2_L64 benchmark result do not constitute target-vessel physical validation, an operational navigation recommendation or a real-vessel safety certificate.

## 9. Next work

The next offline comparison should rebuild the three speed-preference plans using candidate 14's route points and 26-configuration robustness summary, then compare candidate 14 against the existing routes under a common matrix. Target-vessel MMG parameter identification and validation remain separate, later research tasks.
