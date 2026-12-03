# ENC Candidate Segment Speed-Planning Report

**Date:** 2026-12-01  
**Project:** 297947/autonomous-navigation  
**Branch:** work/enc-enu-navigation-graph  
**Evidence:** [GitHub Actions run 46587332840](https://github.com/297947/autonomous-navigation/actions/runs/46587332840), artifact 15457976446

## 1. Objective and scope

This report documents the first deterministic segment-speed planning baseline for the ten real ENC-derived heading-constrained A*/Yen route candidates. It compares time-prioritized, balanced and relative-energy-proxy-prioritized speed profiles.

The run generated 30 plans (10 routes × 3 objective preferences) from the real route_points.csv produced by the project-owned seacharts ENC pipeline. The route geometry is static and chart-backed. This is a planning-software integration experiment, not target-vessel physical validation.

## 2. Method

### 2.1 Route segmentation and turn geometry

Each route was divided into 45 metric legs. For each interior waypoint, a discrete curvature proxy was calculated from the absolute course change divided by half the sum of adjacent leg lengths, with a 25 m minimum turning length. This is a geometric proxy for speed planning; it is not a continuous MMG curvature estimate or oriented swept-hull model.

### 2.2 Hard speed and maneuvering assumptions

| Parameter | Value |
|---|---:|
| Minimum speed | 1.0 m/s |
| Maximum speed | 5.5 m/s |
| Initial speed | 3.568 m/s |
| Terminal speed | 0 m/s |
| Maximum acceleration | 0.05 m/s² |
| Maximum deceleration | 0.10 m/s² |
| Maximum lateral acceleration proxy | 0.25 m/s² |
| Maximum yaw-rate proxy | 0.05 rad/s |
| Minimum turn length | 25 m |
| Deadline | 1,800 s |
| Energy-proxy reference speed | 3.568 m/s |

At each route vertex, the speed cap is the minimum of the configured maximum speed, the lateral-acceleration-derived cap and the yaw-rate-derived cap. A forward pass enforces acceleration reachability; a backward pass enforces deceleration reachability. Infeasible profiles are rejected before objective ranking.

These values are provisional planning assumptions. They are not calibrated KVLCC2_L64 or thesis target-vessel operational limits.

### 2.3 ETA

For each segment, ETA is estimated as distance divided by the mean of its entry and exit speeds. This is exact for constant acceleration over the segment and approximate when additional within-segment speed changes occur.

### 2.4 Relative energy proxy

The relative energy proxy is:

J_E = integral(v^2 ds) / v_ref^2

It has units of equivalent-distance metres. It follows from the simplifying assumption that resistance force is proportional to speed squared and propulsion power is proportional to speed cubed, with constant resistance and propulsive-efficiency coefficients. It is not shaft energy, fuel consumption or kWh.

### 2.5 Objective preferences

A deterministic speed-scale search evaluated 1.0, 0.9, 0.8 and 0.7 for each route.

| Preference | ETA weight | Energy-proxy weight |
|---|---:|---:|
| Time | 1.0 | 0.0 |
| Balanced | 0.7 | 0.3 |
| Energy proxy | 0.0 | 1.0 |

The balanced weights are an explicit policy choice. The normalized objective compares ETA and energy proxy against the best feasible value for that route. It is not a continuous global optimizer.

The 18-condition MMG robustness pass rate is reported separately and is not folded into this scalar objective.

## 3. Results

All ten candidates produced feasible profiles at all four tested speed scales. The run produced 30 selected plans.

| Preference | Selected speed scale | Mean ETA | ETA range | Mean relative energy proxy | Proxy range |
|---|---:|---:|---:|---:|---:|
| Time | 1.0 | 603.7 s | 595.2–614.9 s | 6,141.9 m | 5,973.9–6,293.8 m |
| Balanced | 0.8 | 728.8 s | 720.7–745.9 s | 4,088.0 m | 3,978.1–4,159.5 m |
| Energy proxy | 0.7 | 822.3 s | 812.8–849.1 s | 3,179.0 m | 3,067.8–3,227.6 m |

The time-prioritized plans have the shortest ETA. The energy-proxy plans reduce the proxy by approximately 48.2% relative to time-prioritized plans, at an average ETA increase of approximately 36.2%. The balanced plans reduce the proxy by approximately 33.4% with an average ETA increase of approximately 20.7%.

### 3.1 Constraint diagnostics

| Preference | Maximum lateral-acceleration proxy | Maximum yaw-rate proxy | Minimum deadline margin |
|---|---:|---:|---:|
| Time | 0.1921 m/s² | 0.050 rad/s | 1,185.1 s |
| Balanced | 0.1230 m/s² | 0.040 rad/s | 1,054.1 s |
| Energy proxy | 0.0941 m/s² | 0.035 rad/s | 950.9 s |

All plans satisfied the configured constraints and remained below the 1,800 s deadline. These values are planner outputs based on the specified geometric/kinematic assumptions; they are not independent MMG validation.

### 3.2 Route robustness as a separate diagnostic

The candidate robustness pass rates from the two deterministic OFAT campaigns (18 conditions per route, including the repeated nominal condition) were:

| Candidate group | Feasible conditions | Pass rate |
|---|---:|---:|
| Candidate 1 | 16/18 | 88.9% |
| Candidates 2 and 3 | 12/18 | 66.7% |
| Candidates 4–10 | 16/18 | 88.9% |

No candidate passed all 18 conditions. The speed planner carries this pass rate as a separate diagnostic; it does not combine it with ETA or energy proxy through an unvalidated weighted score.

## 4. Interpretation

- Time, balanced and energy-proxy preferences produce distinct speed scales (1.0, 0.8 and 0.7 respectively) on this chart fixture.
- Candidate 2 has the shortest time-prioritized ETA (595.2 s) but is also among the most sensitive routes in the preceding MMG OFAT tests (12/18 pass). ETA alone is therefore not a sufficient route-ranking criterion.
- Candidates 1 and 4–10 have higher robustness pass rates (16/18), but their ETA and energy-proxy values still vary with route geometry.
- The balanced preference is a declared 70/30 ETA/energy-proxy policy, not a learned or physically optimal trade-off.
- The current 45-leg representation preserves raster route corners. A later route-smoothing and continuous MMG re-check stage may change both curvature and speed profiles.

## 5. Reproducibility

```bash
uv sync --locked --extra dev --extra colav --extra pymaneuvering
uv run --locked python scripts/run_speed_planning.py \
  --route-points-csv results/enc_route_smoke/route_points.csv \
  --output-dir results/speed_planning \
  --objectives time,balanced,energy \
  --robustness-candidate-csv results/mmg_route_robustness_combined/combined_robustness_by_candidate.csv \
  --deadline-s 1800 --start-speed-mps 3.568 --terminal-speed-mps 0
```

Artifact outputs:
- speed_plan_summary.csv
- speed_profile_segments.csv
- speed_plan_tradeoff.png
- metadata.json

## 6. Limitations and next steps

- The curvature proxy is derived from discrete waypoint turns, not a continuous dynamically feasible reference path.
- Acceleration, deceleration, lateral-acceleration and yaw-rate limits are not calibrated to the thesis target ship.
- ETA is a kinematic estimate, not a full MMG trajectory simulation.
- The energy proxy is not physical shaft energy, fuel or kWh. A sourced resistance/propeller/efficiency model is required before reporting physical energy.
- No current-vector ground-speed coupling, tide, squat, dynamic UKC, propulsion actuator dynamics or environmental disturbances are included.
- The deterministic four-point speed-scale search is a baseline, not a continuous optimizer or NSGA-II result.
- Robustness pass rate is reported separately and must be considered with ETA, energy proxy, safety margin and route cost in any later candidate-ranking study.

Next: calibrate speed/acceleration/turn constraints from target-vessel data, incorporate current and ground-speed effects, and evaluate route smoothing plus joint route/speed ranking.

## 7. Robustness-summary version boundary (2026-12-03)

The 30 speed plans documented in this report were generated before the third 90-case fine-boundary campaign was incorporated into the unified robustness summary. Their robustness inputs therefore reflect the earlier 18-condition (100 + 80 simulation) aggregation, not the corrected 27-condition / 270-simulation matrix.

The geometry-metric correction deliberately did not rerun MMG or silently relabel those historical speed-planning outputs. The integration workflow has been reordered so that, when a full campaign is explicitly run in the future, all three campaigns are geometry-enriched and aggregated first, and the deterministic speed planner and Pareto route ranking then consume the 270-case candidate summary. Re-running those downstream deterministic planners does not require rerunning the vessel model, but updated 270-conditioned speed-plan results have not been claimed in this report.
