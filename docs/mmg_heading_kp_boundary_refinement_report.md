# MMG Heading × Kp Boundary Refinement: Six New Simulations

**Date:** 2026-12-03  
**Branch:** `work/enc-enu-navigation-graph`  
**Workflow:** [run 47054912216](https://github.com/297947/autonomous-navigation/actions/runs/47054912216)  
**Artifact:** `15695170797` (`mmg-heading-kp-boundary-refinement-6`)  
**Prior interaction study:** [run 47052857320](https://github.com/297947/autonomous-navigation/actions/runs/47052857320), artifact `15693317750`  
**Model:** pymaneuvering 2.0.1 real MMG `Vessel.pstep()`, KVLCC2_L64

## 1. Purpose and compute control

The preceding 32-run interaction study identified two local transitions:

- At heading offset -12.5°, Kp=0.78 failed safe-water geometry while Kp=0.79 passed.
- At Kp=0.79, heading offset -13.0° passed while -13.5° failed the 75 m cross-track limit.

This follow-up tested only the three missing midpoint/near-boundary pairs:

| New pair | Candidates | Simulations |
|---|---:|---:|
| Heading -12.5°, Kp=0.785 | 2, 3 | 2 |
| Heading -12.75°, Kp=0.79 | 2, 3 | 2 |
| Heading -13.0°, Kp=0.79 | 2, 3 | 2 |
| **Total** | | **6** |

The exact pairs were checked against the previous 16-pair interaction matrix. No pair was repeated. The workflow downloaded the original ENC route/WKB artifact read-only and ran six new real `pstep` simulations. It did not rerun the 270-case OFAT matrix or the earlier 32 interaction simulations.

## 2. Results

**6 / 6 simulations feasible (100%).** Each of the three conditions passed for both candidates 2 and 3.

| Heading offset | Kp | Candidate 2 | Candidate 3 | Max cross-track | Minimum signed clearance | Geometry excursions |
|---:|---:|---:|---:|---:|---:|---:|
| -12.50° | 0.785 | Pass | Pass | 73.786 m | +0.556 m | 0 |
| -12.75° | 0.790 | Pass | Pass | 74.053 m | +1.169 m | 0 |
| -13.00° | 0.790 | Pass | Pass | 74.483 m | +1.170 m | 0 |

Across the six simulations:

- Feasible: 6/6.
- Cross-track-limit failures: 0.
- Buffered-safe-water geometry failures: 0.
- Unsafe chord intervals: 0.
- Total outside chord length: 0 m.
- Estimated unsafe duration: 0 s.
- Minimum signed clearance: +0.5558 m.
- Maximum cross-track error: 74.4835 m.
- All six simulations reached the goal. Simulation times ranged from 911.5 s to 968.0 s.

## 3. Updated local boundary brackets

### 3.1 Controller gain at -12.5°

The combined 32-run study recorded geometry failure at Kp=0.78 and success at Kp=0.79. The new midpoint Kp=0.785 also passed both candidates.

The observed transition is now bracketed between **Kp=0.78 (failure) and Kp=0.785 (pass)** under the tested -12.5° heading offset and other fixed benchmark settings.

This does not establish a continuous or globally monotonic controller-gain threshold. It is a local empirical bracket for candidates 2 and 3.

### 3.2 Initial heading at Kp=0.79

The new -12.75° and -13.0° conditions both passed. The prior interaction study recorded cross-track failure at -13.5° for all four tested Kp values, including 0.79.

The observed transition at Kp=0.79 is now bracketed between **-13.0° (pass) and -13.5° (cross-track failure)**. The current evidence does not resolve the transition more finely.

## 4. Interpretation

1. The two earlier interaction failures were distinct: a geometry excursion near -12.5° at lower Kp and cross-track-limit exceedance at more negative heading offsets.
2. Kp=0.785 is sufficient for both candidates at -12.5° in this benchmark run; Kp=0.79 also passes at -12.75° and -13.0°.
3. These six runs are local confirmation points, not evidence that Kp=0.79 is a generally optimal or safe controller setting.
4. Candidates 2 and 3 produced matching outcomes and matching aggregate geometry metrics in this six-run set. This does not prove their trajectories are identical in untested conditions.
5. The original 270-case OFAT statistics remain unchanged. The 32-case interaction study and six-case boundary refinement are separate follow-up evidence and must not be silently folded into the original 270-condition pass rate.

## 5. Reproducibility and provenance

- Source ENC artifact: run `46598254923`, artifact `15462784121`.
- Prior 32-run interaction artifact: `15693317750`.
- New six-run artifact: `15695170797`.
- Workflow provenance records `new_simulation_count: 6` and `mmg_simulations_repeated: 0`.
- The original pre-buffered ENC safe-water geometry was reused; no second hull buffer was applied.
- Each trajectory is the saved 0.5 s sampled centreline up to goal/termination. Geometry clearance does not reconstruct an unsampled continuous MMG curve or an oriented swept hull.

## 6. Scope and limitations

- KVLCC2_L64 is a benchmark fixture, not the thesis target vessel.
- The study is deterministic; it is not Monte Carlo or stochastic sea-state robustness.
- No target-vessel physical validation, moving traffic, COLREGs, wind/current, tide, squat, dynamic UKC or identified rudder/propeller actuator dynamics are included.
- The 75 m cross-track limit and all controller/model settings remain benchmark assumptions.
- These results support a local software sensitivity bracket, not a real-vessel safety certificate or an operational controller recommendation.
