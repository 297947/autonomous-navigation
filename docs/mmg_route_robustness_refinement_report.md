# MMG Route-Following Robustness Boundary Refinement

**Date:** 2026-12-01  
**Project:** 297947/autonomous-navigation  
**Branch:** work/enc-enu-navigation-graph  
**Evidence:** [GitHub Actions run 46579017290](https://github.com/297947/autonomous-navigation/actions/runs/46579017290), artifact 15453564394

## 1. Objective

The first OFAT campaign identified two failure regions: negative initial-heading error near -15° and reduced heading gain below the nominal Kp=0.8. This follow-up brackets those regions with intermediate parameter values while keeping the vessel, ENC chart, candidate routes, controller structure and hard limits unchanged.

The experiment is deterministic OFAT, not Monte Carlo or combined-factor robustness.

## 2. Fixed configuration

| Parameter | Value |
|---|---:|
| Vessel | KVLCC2_L64 (1:5 benchmark fixture) |
| Initial speed | 3.568 m/s |
| Integration step | 0.5 s |
| Maximum simulation duration | 1,500 s |
| Look-ahead | 150 m |
| Goal radius | 75 m |
| Rudder angle limit | ±35° |
| Rudder command rate limit | 5.14296°/s |
| Yaw-rate limit | 0.05 rad/s |
| Speed bounds | 1.0–5.5 m/s |
| Cross-track limit | 75 m |
| Safe-water geometry | Exact ENC-derived buffered navigable-water WKB |

Each of the eight conditions was executed against all ten candidate routes: 80 real pymaneuvering 2.0.1 Vessel.pstep() simulations.

## 3. Scenario matrix and results

| Condition | Parameter | Feasible routes | Pass rate |
|---|---|---:|---:|
| Nominal | 0°, Kp=0.8 | 10/10 | 100% |
| Heading | -5° | 10/10 | 100% |
| Heading | -7.5° | 10/10 | 100% |
| Heading | -12.5° | 10/10 | 100% |
| Heading | -15° | 1/10 | 10% |
| Controller | Kp=0.65 | 7/10 | 70% |
| Controller | Kp=0.70 | 8/10 | 80% |
| Controller | Kp=0.75 | 8/10 | 80% |

**Overall: 64/80 simulations feasible (80%).** No route passed all eight conditions.

## 4. Failure-boundary interpretation

### 4.1 Initial heading

- All ten candidates passed at -5°, -7.5° and -12.5°.
- Only candidate 1 passed at -15°.
- At -12.5°, the maximum cross-track error across candidates was 73.724 m, 1.276 m below the 75 m limit.
- At -15°, candidates 2–10 exceeded the limit at 29 s; maximum cross-track was 76.369 m.
- The negative-heading failure boundary for candidates 2–10 is therefore bracketed between -12.5° and -15°. Candidate 1 passed the tested -15° condition.

This is a route-geometry-dependent tracking boundary, not a single universal vessel heading tolerance. The opposite +15° condition in the first campaign passed 10/10, showing strong directional asymmetry.

### 4.2 Heading gain

| Candidate group | Kp=0.65 | Kp=0.70 | Kp=0.75 | Kp=0.80 baseline |
|---|---:|---:|---:|---:|
| Candidate 1 | Fail | Pass | Pass | Pass |
| Candidates 2–3 | Fail | Fail | Fail | Pass |
| Candidates 4–10 | Pass | Pass | Pass | Pass |

- Candidate 1's transition is bracketed between Kp=0.65 and Kp=0.70.
- Candidates 2 and 3 remain infeasible at Kp=0.75 and pass at Kp=0.8; their transition is bracketed between 0.75 and 0.8.
- Candidates 4–10 pass all tested gain values.

The low-gain failures are buffered-safe-water geometry violations. The maximum route-level outside-segment accumulations were 0.238 m at Kp=0.65, 0.256 m at Kp=0.70 and 0.391 m at Kp=0.75. Per-step outside_segment_length_m stores the outside length for an individual sampled segment; route-level unsafe_segment_length_m accumulates outside lengths up to termination.

min_buffer_margin_m is an unsigned point-to-boundary distance, not a signed clearance metric. Values close to zero indicate proximity to the boundary; an outside point also has a non-negative distance to the boundary.

### 4.3 Candidate-level refinement pass rates

| Candidate | Feasible conditions | Pass rate | Failed conditions |
|---|---:|---:|---|
| 1 | 7/8 | 87.5% | Kp=0.65 |
| 2 | 4/8 | 50% | -15°, Kp=0.65/0.70/0.75 |
| 3 | 4/8 | 50% | -15°, Kp=0.65/0.70/0.75 |
| 4–10 | 7/8 each | 87.5% | -15° |

No route passes all eight refinement conditions. Candidates 2 and 3 are consistently more sensitive to initial heading and heading gain than the other candidates.

## 5. Combined interpretation across both OFAT campaigns

The first campaign executed 100 simulations with 88 feasible. This refinement campaign executed another 80 simulations with 64 feasible. Across both separate matrices, 152/180 simulations were feasible. This pooled number is descriptive; it is not a universal probability of success because the campaigns are deterministic and their scenario sets overlap at nominal conditions.

Across the 18 tested conditions per route, candidates 1 and 4–10 passed 16/18; candidates 2 and 3 passed 12/18. No candidate passed every tested condition.

## 6. Reproducibility

The refinement campaign is run by the Run MMG route robustness boundary refinement step in the COLAV integration workflow. The equivalent command is:

```bash
uv sync --locked --extra dev --extra colav --extra pymaneuvering
uv run --locked python scripts/run_mmg_route_robustness.py \
  --enc-output-dir results/enc_route_smoke \
  --output-dir results/mmg_route_robustness_refinement \
  --preset KVLCC2_L64 --base-speed-mps 3.568 \
  --speeds-mps 3.568 \
  --heading-offsets-deg=-5,-7.5,-12.5,-15 \
  --controller-profiles baseline,heading_kp_065,heading_kp_070,heading_kp_075 \
  --dt-s 0.5 --max-duration-s 1500 --max-candidates 10
```

Outputs include per-condition CSV, trajectories, GeoJSON, metadata, plots, an aggregate pass matrix and candidate-level pass rates in mmg_route_robustness_refinement/.

## 7. Next steps and limitations

1. If a narrower tolerance is required, test heading offsets between -12.5° and -15° in smaller increments.
2. Narrow candidate 1's gain transition between 0.65 and 0.70, and candidates 2/3 between 0.75 and 0.8.
3. Add selected combined heading/gain conditions only after the one-factor boundaries are understood.
4. Use candidate-level pass rates and failure scenarios as a secondary robustness criterion alongside graph cost and route length.
5. Calibrate the thesis-target-vessel MMG model using sourced parameters and reference trial data.

This remains a static-chart, deterministic benchmark sensitivity study. It does not include random sea-state disturbances, moving targets, COLREGs, wind/current, tide, squat, dynamic UKC or identified rudder/propeller actuator dynamics. It is not physical validation or a real-vessel safety certificate.


## 8. Three-campaign geometry-metric consolidation

This campaign is now included in the 270-simulation combined analysis. Its original files remain unchanged; the signed geometry metrics were recomputed offline from the saved trajectories and original pre-buffered safe-water WKB. No MMG simulations were rerun for the consolidation.

See [MMG route-robustness fine-boundary and geometry-metric report](mmg_route_robustness_fine_boundary_report.md) for the consolidated results and corrected interpretation of the unsigned legacy boundary-distance field.
