# MMG Initial-Heading × Controller-Gain Interaction Study

**Date:** 2026-12-03  
**Branch:** `work/enc-enu-navigation-graph`  
**Workflow:** [run 47052857320](https://github.com/297947/autonomous-navigation/actions/runs/47052857320)  
**Artifact:** `15693317750` (`mmg-heading-kp-interaction-study`)  
**Model:** pymaneuvering 2.0.1 real MMG `Vessel.pstep()`, KVLCC2_L64

## 1. Objective and compute-control rule

The preceding 270-case deterministic OFAT matrix tested initial heading offsets and controller gains independently. It did not test their interaction. This study evaluates only the missing combined-factor pairs for candidates 2 and 3.

The matrix contains 4 heading offsets × 4 heading Kp values × 2 route candidates = **32 new MMG simulations**.

| Dimension | Values |
|---|---|
| Candidate IDs | 2, 3 |
| Initial heading offset | -12.5°, -13.5°, -14.0°, -14.5° |
| Heading controller Kp | 0.68, 0.69, 0.78, 0.79 |
| Yaw-rate damping Kd | 1.5 |
| Initial speed | 3.568 m/s |
| MMG integration step | 0.5 s |
| Maximum simulation duration | 1,500 s |
| Maximum cross-track error | 75 m |

No pair duplicates the prior OFAT axes: every tested initial heading offset is non-zero and every tested Kp differs from the 0.8 baseline. The individual heading and Kp values had been tested previously, but the combined pairs had not.

Candidate 1 was not rerun; its 270-case OFAT record remains the archived comparator.

## 2. Overall results

**2 / 32 simulations feasible (6.25%).**

| Failure reason | Count |
|---|---:|
| Cross-track limit exceeded | 24 |
| Trajectory left buffered safe water | 6 |
| Feasible | 2 |

Candidates 2 and 3 produced identical outcomes and geometry summaries in this interaction matrix:

| Candidate | Feasible pairs | Pass rate | Cross-track failures | Geometry failures | Minimum signed clearance | Maximum excursion depth | Total outside length | Unsafe duration |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 2 | 1/16 | 6.25% | 12 | 3 | -0.6689 m | 0.6689 m | 1.9651 m | 0.7010 s |
| 3 | 1/16 | 6.25% | 12 | 3 | -0.6689 m | 0.6689 m | 1.9651 m | 0.7010 s |

The maximum observed cross-track error was 77.0053 m. The minimum signed buffer clearance was -0.6689 m.

## 3. Heading/Kp interaction matrix

Each cell reports feasible candidates out of two. Both candidates share the same result for each pair.

| Initial heading offset | Kp=0.68 | Kp=0.69 | Kp=0.78 | Kp=0.79 |
|---|---:|---:|---:|---:|
| -12.5° | 0/2 geometry failure | 0/2 geometry failure | 0/2 geometry failure | **2/2 pass** |
| -13.5° | 0/2 cross-track failure | 0/2 cross-track failure | 0/2 cross-track failure | 0/2 cross-track failure |
| -14.0° | 0/2 cross-track failure | 0/2 cross-track failure | 0/2 cross-track failure | 0/2 cross-track failure |
| -14.5° | 0/2 cross-track failure | 0/2 cross-track failure | 0/2 cross-track failure | 0/2 cross-track failure |

### 3.1 Near -12.5°: geometry-sensitive gain transition

| Kp | Maximum cross-track | Minimum signed clearance | Maximum excursion depth | Combined outside length | Result |
|---:|---:|---:|---:|---:|---|
| 0.68 | 74.156 m | -0.0328 m | 0.0328 m | 0.1207 m | Geometry failure |
| 0.69 | 74.122 m | -0.6689 m | 0.6689 m | 2.5866 m | Geometry failure |
| 0.78 | 73.808 m | -0.0170 m | 0.0170 m | 1.2229 m | Geometry failure |
| 0.79 | 73.765 m | +1.1672 m | 0 m | 0 m | 2/2 feasible |

At -12.5°, all four gains remain within the 75 m cross-track threshold, but Kp=0.68, 0.69 and 0.78 still cause buffered-safe-water geometry violations. Kp=0.79 is the only tested value that passes both candidates.

The result is not monotonic over the four sampled gain values: Kp=0.69 produces the deepest excursion, while Kp=0.78 produces a smaller but still non-zero excursion. The data support a narrow gain-sensitive region, not a smooth global Kp rule.

### 3.2 -13.5° to -14.5°: cross-track failure dominates

All 12 combinations in this heading range fail the 75 m cross-track limit. Their trajectories remain inside the buffered safe-water geometry during the recorded short failure interval, so these are tracking-limit failures rather than geometry excursions.

At -13.5°, the maximum cross-track error across the two routes ranges from 75.345 m to 75.691 m as Kp changes from 0.79 to 0.68. At -14.5°, it ranges from 76.355 m to 77.005 m. Raising Kp to 0.79 does not restore feasibility at these larger negative heading offsets.

## 4. Interpretation

1. The combined response cannot be inferred from either OFAT axis alone. The -12.5° / Kp=0.79 pair passes both routes, while the same heading with Kp=0.78 causes geometry failure.
2. At -13.5° and beyond, the cross-track constraint is exceeded for all four tested gains. Increasing Kp within this range does not recover the route.
3. Geometry and cross-track failures remain distinct. At -12.5°, the failed pairs have cross-track errors below 75 m but leave buffered safe water; at -13.5° and beyond, the runs stop on cross-track error while the recorded centreline remains inside safe water.
4. Candidates 2 and 3 have identical results in these 32 runs. The archived OFAT evidence also showed matching pass counts and geometry summaries for these routes. This observation does not prove the route geometries are identical outside the recorded failure windows.

## 5. Completed six-run boundary refinement

The follow-up was completed in [workflow run 47054912216](https://github.com/297947/autonomous-navigation/actions/runs/47054912216), artifact `15695170797`. It executed exactly six new `pstep` simulations across three previously untested pairs and candidates 2/3:

- -12.5° / Kp=0.785: 2/2 feasible.
- -12.75° / Kp=0.79: 2/2 feasible.
- -13.0° / Kp=0.79: 2/2 feasible.

No pair from the preceding 32-run interaction matrix was repeated. The local Kp transition at -12.5° is now bracketed between 0.78 (geometry failure) and 0.785 (pass). At Kp=0.79, the heading transition is bracketed between -13.0° (pass) and -13.5° (cross-track failure).

Across the six runs, the maximum cross-track error was 74.4835 m, minimum signed clearance +0.5558 m, and there were no sampled safe-water excursions. See [MMG heading × Kp boundary refinement report](mmg_heading_kp_boundary_refinement_report.md) for the full table and limitations.

## 6. Scope and limitations

- This is a deterministic interaction study, not a Monte Carlo or stochastic sea-state study.
- Only candidates 2 and 3 were simulated; candidate 1 remains an archived OFAT comparator.
- The original ENC safe-water WKB already includes the hull-clearance buffer; no second hull buffer is applied.
- Geometry metrics describe the recorded piecewise-linear centreline up to original simulation termination, not an unsampled continuous MMG curve or an oriented swept-hull model.
- The model is KVLCC2_L64, not the thesis target vessel. No target-vessel physical validation, dynamic traffic, COLREGs, wind/current, tide, squat or dynamic UKC is claimed.
- These results are benchmark software evidence, not a navigation safety certificate.
