# MMG Route-Robustness Fine-Boundary and Geometry-Metric Report

**Date:** 2026-12-03  
**Branch:** `work/enc-enu-navigation-graph`  
**Source evidence:** [GitHub Actions run 46598254923](https://github.com/297947/autonomous-navigation/actions/runs/46598254923), artifact `15462784121`  
**Model:** pymaneuvering 2.0.1 real `Vessel.pstep()`, KVLCC2_L64 benchmark fixture

## 1. Scope and processing decision

This report consolidates the three completed deterministic OFAT campaigns and corrects the interpretation of the buffered-safe-water geometry metrics.

The 270 original MMG simulations were **not rerun**. The post-processing reused the archived campaign summaries, 27 saved trajectory CSVs (398,173 recorded state points in total), per-scenario metadata, and the original ENC-derived `navigable_water_enu.wkb`. The original artifact files were left unchanged. The new derived files are written separately under `results/mmg_route_geometry_metrics/`.

The safe-water WKB already includes the conservative KVLCC2_L64 hull-clearance buffer. No second hull buffer is applied.

## 2. Three-campaign consolidation

| Campaign | Conditions | Routes per condition | Simulations | Feasible | Pass rate | Max duration |
|---|---:|---:|---:|---:|---:|---:|
| Main OFAT | 10 | 10 | 100 | 88 | 88.00% | 1,200 s |
| Boundary refinement | 8 | 10 | 80 | 64 | 80.00% | 1,500 s |
| Fine boundary | 9 | 10 | 90 | 57 | 63.33% | 1,500 s |
| **Combined** | **27 campaign conditions** | **10** | **270** | **209** | **77.41%** | — |

Failure categories across the 270 saved outcomes:

| Failure reason | Count |
|---|---:|
| `cross_track_limit_exceeded` | 45 |
| `trajectory_left_buffered_safe_water` | 16 |
| **Total failures** | **61** |

The campaign-scoped condition rows are retained for provenance. Deduplication metadata identifies 24 unique parameter operating points and 26 unique run configurations when the maximum-duration cap is included. The nominal scenario appears in all three campaigns; the two 1,500 s nominal entries are an exact repeated run configuration. The -15° heading point also appears in two campaigns, but with different maximum-duration caps (1,200 s and 1,500 s). These are deterministic repeated/sensitivity conditions, not independent random samples.

Therefore, 209/270 (77.41%) is a descriptive pooled pass rate for this fixed OFAT matrix. It is not a Monte Carlo estimate or a real-vessel success probability.

### 2.1 Candidate-level pass rates

| Candidate | Feasible conditions | Pass rate | Geometry observations |
|---|---:|---:|---|
| 1 | 25/27 | 92.59% | 2 recorded safe-water excursions; max depth 0.174 m |
| 2 | 15/27 | 55.56% | 7 excursions; max depth 0.692 m |
| 3 | 15/27 | 55.56% | 7 excursions; max depth 0.692 m |
| 4 | 22/27 | 81.48% | No recorded safe-water excursion |
| 5 | 22/27 | 81.48% | No recorded safe-water excursion |
| 6 | 22/27 | 81.48% | No recorded safe-water excursion |
| 7 | 22/27 | 81.48% | No recorded safe-water excursion |
| 8 | 22/27 | 81.48% | No recorded safe-water excursion |
| 9 | 22/27 | 81.48% | No recorded safe-water excursion |
| 10 | 22/27 | 81.48% | No recorded safe-water excursion |

No candidate passed all 27 campaign conditions.

## 3. Corrected geometric metric definitions

The previous `min_buffer_margin_m` was an unsigned point-to-boundary distance. It remains positive outside a polygon and therefore cannot indicate the sign of a safe-water violation. It is retained only as a legacy diagnostic and is not used as a safety decision metric.

The corrected metrics are:

| Metric | Definition |
|---|---|
| `signed_buffer_clearance_m` | Positive inside the already-buffered navigable geometry; zero on its boundary; negative outside |
| `min_signed_buffer_clearance_m` | Minimum signed clearance over recorded trajectory points and sampled straight-chord intervals |
| `max_outside_excursion_depth_m` | Maximum sampled distance outside the safe-water geometry along violating chord components |
| `outside_segment_length_m` | Exact length of one sampled straight chord outside the safe-water geometry |
| `total_unsafe_segment_length_m` | Sum of outside chord lengths over the saved trajectory observation window |
| `unsafe_segment_count` | Number of sampled chord intervals with positive outside length |
| `unsafe_duration_s` | Estimated outside time: outside chord length / chord length × observed interval duration |
| `first_violation_time_s` | Interpolated time of first exterior entry along the first violating sampled chord |
| `min_in_water_clearance_m` | Minimum boundary distance among recorded state points strictly inside safe water |

For fully covered chords, the minimum chord-to-boundary distance is evaluated geometrically. Outside excursion depth is sampled along the exterior part of each chord with a maximum sample spacing of 0.25 m. Exact line-difference lengths are used for outside length.

**Observation-window limitation:** the MMG runner terminates on the first hard geometry violation or another hard failure. Accordingly, `total_unsafe_segment_length_m` and `unsafe_duration_s` describe the saved trajectory up to the original termination; they do not extrapolate the vessel path after termination or estimate a counterfactual full-route excursion.

**Trajectory limitation:** these metrics describe the piecewise-linear centreline formed by recorded MMG state points. They do not reconstruct the continuous MMG curve between solver outputs and are not an oriented swept-hull collision check.

## 4. Recomputed geometry results

Across all 270 saved trajectories:

| Metric | Recomputed result |
|---|---:|
| Geometry metrics available | 270/270 |
| Minimum signed buffer clearance | **-0.6920 m** |
| Maximum outside excursion depth | **0.6920 m** |
| Total observed unsafe chord length | **8.2051 m** |
| Unsafe chord count | **16** |
| Estimated unsafe duration | **2.8733 s** |
| Geometry-failing simulations | **16** |

The signed values confirm that the earlier positive unsigned boundary distances did not represent safe clearance. For example:

- Candidate 2 and 3 under fine-boundary `Kp=0.68`: legacy unsigned minimum = +0.1971 m; corrected signed minimum = -0.6920 m.
- Candidate 1 under refinement `Kp=0.65`: legacy unsigned minimum = +0.0421 m; corrected signed minimum = -0.0421 m.

The geometry failures are concentrated in reduced/near-boundary heading-gain conditions. Candidate 1 has two geometry excursions across the campaigns; candidates 2 and 3 have seven each. Candidates 4–10 have no recorded centreline excursion outside the buffered safe-water geometry in these 27 conditions.

### 4.1 Distinguishing cross-track failures from geometry failures

The heading-offset failures are not grounding-geometry failures in the saved trajectories:

- Both -15° campaigns: 9 candidates failed the 75 m cross-track limit; the minimum signed clearance across the ten recorded tracks remained positive at approximately 36.33 m.
- Fine-boundary -13.5°, -14° and -14.5°: each had 9 cross-track failures; minimum signed clearances across the ten tracks were approximately 38.47 m, 37.81 m and 37.10 m respectively.
- The geometry failures occurred in the low/near-boundary controller-gain cases and were correctly identified by negative signed clearance.

Thus the two failure mechanisms remain separate: cross-track constraint violation does not imply leaving buffered safe water, and a geometry violation is not inferred from cross-track error alone.

## 5. Numerical and unit-test coverage

The new geometry tests cover:

1. Interior, boundary and exterior points.
2. MultiPolygon components and polygon holes.
3. Fully internal segments.
4. Segments crossing the outer boundary.
5. Segments whose endpoints are both inside but which cross a hole.
6. Very short exterior segments without an arbitrary metre-scale cutoff.
7. Strictly increasing time and finite-coordinate validation.
8. Synthetic smooth-curve clearance convergence at nominal sample intervals of 0.5 s, 0.25 s and 0.1 s.

The convergence test is a geometry-unit regression using an analytic curve. The historical MMG artifact contains only 0.5 s integration trajectories; no 0.25 s or 0.1 s MMG campaign was run in this post-processing task. Actual MMG step-size sensitivity therefore remains a separate future experiment and was not claimed from the synthetic test.

## 6. Reproducible offline workflow

The pipeline is now:

1. Run the MMG campaigns only when a new simulation campaign is explicitly required.
2. Use `scripts/enrich_mmg_route_geometry.py` to enrich the saved campaign trajectories against the original WKB.
3. Use `scripts/summarize_mmg_route_robustness.py` with all three enriched campaign directories.
4. Retain campaign-specific outputs and the namespaced 27-condition combined matrix.
5. Feed the updated candidate summary to speed planning and route ranking without collapsing failure mechanisms into an unsupported weighted score.

The enrichment script records `mmg_simulations_executed: 0`, source hashes, the pre-buffered geometry declaration, and the 0.25 m excursion sampling interval.

The PR workflow now runs the lightweight geometry regression on pull requests. The full real-MMG campaign is not run on every PR update; manual full-campaign execution requires explicitly enabling `run_full_mmg_campaigns`. This prevents routine code review from automatically consuming another 270 simulations.

## 7. Interpretation and remaining limitations

- These results remain deterministic OFAT benchmark evidence using KVLCC2_L64, not a calibrated thesis target-vessel model.
- The safe-water geometry is static ENC-derived geometry; no moving traffic, COLREGs, wind/current, tide, squat or dynamic UKC is added.
- A 0.25 m spatial sample interval bounds the numerical sampling of outside excursion depth along each saved chord, but does not remove the underlying 0.5 s MMG trajectory discretization.
- The 8.205 m aggregate outside length and 2.873 s aggregate unsafe duration are totals across recorded observations, not a risk rate or exposure probability.
- No weighted composite route score is introduced. Pass rate, cross-track error, signed clearance, excursion depth, excursion length, unsafe duration, ETA and energy proxy remain separate diagnostics.
- KVLCC2_L64 remains a software/algorithm benchmark fixture; target-ship parameter identification and independent physical validation are still outstanding.
