# 270-Condition MMG Robustness, Speed Planning and Pareto Decision Report

**Date:** 2026-12-03  
**Branch:** `work/enc-enu-navigation-graph`  
**Original MMG evidence:** [run 46598254923](https://github.com/297947/autonomous-navigation/actions/runs/46598254923), source artifact `15462784121`  
**Offline downstream rebuild:** [run 47051068216](https://github.com/297947/autonomous-navigation/actions/runs/47051068216), artifact `15693051340`  
**Model scope:** pymaneuvering 2.0.1 real MMG `Vessel.pstep()`, KVLCC2_L64 benchmark fixture

## 1. Processing boundary

This downstream stage reuses the three completed deterministic OFAT campaigns and their saved trajectory points. It does not call the MMG integrator.

- Original simulation counts: 100 + 80 + 90 = 270.
- Original feasibility outcomes: 209 feasible, 61 infeasible (77.41%).
- Saved trajectory points reprocessed: 398,173.
- Geometry metrics: 270/270 campaign/candidate rows available.
- MMG simulations executed by this downstream rebuild: **0**.
- Original source artifact files modified: **false**.

The geometry metrics are calculated against the original ENC-derived safe-water WKB, which already includes the benchmark hull-clearance buffer. No second hull buffer is applied.

The combined result remains a descriptive deterministic OFAT matrix, not a Monte Carlo estimate or a real-vessel success probability.

## 2. Robustness input supplied to downstream planning

The speed planner and route ranker consume all 27 campaign-scoped conditions for each of the ten route candidates.

| Candidate | Feasible conditions | Pass rate | Minimum signed clearance | Maximum excursion depth | Total outside length | Outside chords | Unsafe duration |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 25/27 | 92.59% | -0.1744 m | 0.1744 m | 0.4121 m | 2 | 0.1480 s |
| 2 | 15/27 | 55.56% | -0.6920 m | 0.6920 m | 3.8965 m | 7 | 1.3627 s |
| 3 | 15/27 | 55.56% | -0.6920 m | 0.6920 m | 3.8965 m | 7 | 1.3627 s |
| 4–10 | 22/27 each | 81.48% | Positive | 0 m | 0 m | 0 | 0 s |

The remaining failure distinction is important:

- Candidate 1 has the best pass rate and its maximum cross-track error is 67.881 m, below the 75 m limit, but it has two buffered-safe-water geometry excursions.
- Candidates 4–10 have no sampled centreline excursions outside the buffered safe-water geometry, but their maximum cross-track error reaches 76.914 m, exceeding the configured 75 m limit in some conditions.
- Candidates 2 and 3 combine cross-track failures with the largest geometry excursions and have the lowest pass rates.

No candidate passes all 27 conditions. There is therefore no fully robust route in this candidate set under the current 27-condition benchmark matrix.

## 3. Rebuilt deterministic speed plans

The speed planner was run against the original ten ENC route polylines and the new 270-condition candidate summary. It generated **30 plans**: ten routes × three objective preferences.

| Objective preference | Mean ETA | Mean relative energy proxy | Selected speed scale |
|---|---:|---:|---:|
| Time | 603.739 s | 6,141.896 equivalent-distance m | 1.0 |
| Balanced | 728.841 s | 4,087.977 equivalent-distance m | 0.8 |
| Energy proxy | 822.264 s | 3,179.031 equivalent-distance m | 0.7 |

All four tested speed scales (1.0, 0.9, 0.8 and 0.7) remained kinematically feasible for all ten route candidates under the configured limits. The selected speed scale differs by objective preference, not by route.

Every one of the 30 speed-plan rows carries:

- robustness pass rate over 27 conditions;
- geometry metric coverage count of 27;
- minimum signed buffer clearance;
- maximum outside excursion depth;
- maximum unsafe segment length in any condition;
- total outside length across the 27 conditions;
- outside chord count and unsafe duration;
- minimum in-water point clearance.

**Important interpretation:** robustness and geometry fields are carried as separate diagnostics; they are not used as an additional weighted term inside the speed-scale objective. The speed planner still optimizes the declared ETA/relative-energy-proxy preference under its kinematic constraints. The Pareto route ranker then evaluates speed, robustness and geometry together.

The energy proxy is based on `integral(v² ds)` in equivalent-distance metres. It is not shaft energy, fuel consumption or kWh. ETA is a kinematic estimate, not a full MMG speed-profile simulation.

## 4. Pareto route ranking

The ranking vector retains separate objectives:

1. minimize ETA;
2. minimize relative energy proxy;
3. minimize robustness failure rate;
4. minimize maximum cross-track error;
5. minimize worst-condition unsafe length;
6. minimize total unsafe length across 27 conditions;
7. minimize maximum outside excursion depth;
8. minimize unsafe duration across 27 conditions;
9. maximize valid signed safe-water clearance, only when no excursion was observed;
10. minimize graph search cost.

No weighted composite scalar score is introduced. The three speed preferences produce the following first Pareto fronts:

| Speed preference | Pareto front 1 | Pareto front 2 |
|---|---|---|
| Time | 1, 2, 4, 5, 7, 8, 9, 10 | 3, 6 |
| Balanced | 1, 2, 4, 5, 8, 9, 10 | 3, 6, 7 |
| Energy proxy | 1, 2, 4, 5, 7, 8, 9, 10 | 3, 6 |

All three rankings have two non-dominated layers.

A Pareto-front-1 label is not a safety acceptance decision. For example, candidate 2 remains non-dominated under the current objective set because it has a short ETA, despite its 55.56% pass rate, seven outside chord intervals and 0.692 m maximum sampled excursion. It must not be selected on ETA or Pareto-front membership alone.

### 4.1 Separate hard route-acceptance gates

Pareto ranking is a comparison of trade-offs. It is not the route-acceptance rule. The candidate screen now reports three separate hard gates:

1. All 27 recorded OFAT conditions must be feasible (`pass_rate = 1.0`).
2. Maximum cross-track error must remain at or below 75 m.
3. No sampled excursion outside the pre-buffered safe-water geometry may be observed.

| Candidate | 27/27 feasible | Cross-track ≤75 m | No safe-water excursion | Hard-gate result |
|---|---|---|---|---|
| 1 | No (25/27) | Yes (67.881 m) | No (2 excursions) | Reject |
| 2–3 | No (15/27) | No (76.914 m) | No (7 excursions each) | Reject |
| 4–10 | No (22/27 each) | No (76.914 m) | Yes (0 excursions) | Reject |

**No candidate passes all three hard gates.** The Pareto-front-1 candidates are therefore a comparative shortlist only; none is currently accepted for route selection under these gates. The ranker writes `hard_gate_accepted` and `hard_gate_failure_reasons` separately from `pareto_front`, so a non-dominated candidate cannot be mistaken for an accepted route.

The most important screening trade-off is:

- Candidate 1 has the highest pass rate and stays within the cross-track limit, but it has two safe-water geometry excursions.
- Candidates 4–10 avoid recorded safe-water excursions, but exceed the cross-track limit in some operating conditions.
- Candidates 2 and 3 have both types of failure and substantially lower pass rates.

Thus the current results support a shortlist for further controlled testing, not an unconditional route recommendation or navigation-safety claim.

## 5. Reproducible offline workflow

The dedicated GitHub Actions workflow is `.github/workflows/rebuild-archived-downstream.yml`. It downloads the completed source artifact and runs:

1. offline signed-geometry enrichment;
2. 270-row robustness aggregation;
3. 30 deterministic speed plans;
4. three Pareto rankings (time, balanced and energy);
5. output-coverage and provenance assertions.

It records `mmg_simulations_executed: 0`, reuses source run `46598254923`, verifies all ten candidates have 27/27 geometry metrics, and uploads artifact `mmg-270-downstream-rebuild`.

The source MMG artifact remains immutable. The derived outputs are stored separately.

## 6. Follow-up interaction evidence and remaining work

The candidate-2/3 heading/Kp interaction stage has now been completed in two small, non-overlapping follow-ups:

- The 32-run interaction matrix (run `47052857320`) tested 16 combined pairs; 2/32 passed. Only -12.5° / Kp=0.79 passed both candidates.
- The six-run boundary refinement (run `47054912216`) tested only three additional pairs: -12.5° / Kp=0.785, -12.75° / Kp=0.79, and -13.0° / Kp=0.79. All six passed, with zero cross-track or geometry failures.

The local transition brackets are now:
- At -12.5°, Kp=0.78 failed geometry and Kp=0.785 passed.
- At Kp=0.79, -13.0° passed and -13.5° failed the cross-track limit.

Remaining work:

1. Re-evaluate candidate acceptance criteria before route selection: no sampled safe-water excursion and cross-track error within the declared limit should be separate hard screening checks, not merely tie-break objectives.
2. Calibrate the thesis target-vessel MMG parameters and controller limits from sourced parameters and reference trials before promoting the benchmark results to target-vessel conclusions.
3. Preserve ETA, relative energy proxy, pass rate, cross-track error, signed clearance, excursion depth/length and unsafe duration as separate diagnostics.

This is software and benchmark evidence for a KVLCC2_L64 fixture on a static ENC chart. It is not physical validation, dynamic collision-avoidance validation, a navigation product or a real-vessel safety certificate.


## 7. Verified hard-gate ranking outputs (2026-12-03)

The route ranker now writes `hard_gate_accepted` and `hard_gate_failure_reasons` independently of Pareto front membership. The offline rebuild [run 47056554596](https://github.com/297947/autonomous-navigation/actions/runs/47056554596), artifact `15695083091`, regenerated all three objective rankings from the archived 270-case evidence. It records `mmg_simulations_executed: 0`.

The time, balanced and energy ranking CSVs each contain ten candidates and the three hard-gate fields. All three metadata files report an empty `hard_gate_accepted_candidate_ids` list.

Failure classifications are consistent across the three speed preferences:

- Candidate 1: fails all-condition feasibility and the no-safe-water-excursion gate; its cross-track maximum remains within 75 m.
- Candidates 2 and 3: fail all-condition feasibility, cross-track and no-safe-water-excursion gates.
- Candidates 4–10: fail all-condition feasibility and the 75 m cross-track gate; no sampled water excursion was recorded.

This is the current decision outcome: **no route is accepted under the three explicit hard gates**. Pareto front 1 remains useful for comparing trade-offs but cannot override a failed gate. The rebuild reused the original 270 simulations; no MMG solver was run.


## 8. New optimized route candidate 13 (2026-12-04)

The original ten-candidate 270-case conclusion remains unchanged: none of those ten routes passed all original hard gates. A separate geometry-optimization stage generated new route candidates 11–13. Candidate 13 passed the nominal screen and then passed all 26 unique run configurations represented by the original OFAT matrix (one exact duplicate campaign nominal was removed).

The eleven-route common-matrix comparison [run 47261114903](https://github.com/297947/autonomous-navigation/actions/runs/47261114903), artifact `15806775703`, shows candidate 13 is the only route passing all three hard gates: 26/26 feasible, maximum cross-track 48.749 m, and minimum signed clearance +206.627 m with no sampled water excursion. It is priority order 1 in time, balanced and energy Pareto rankings. This new route does not retroactively change the original 270 outcomes.

See [candidate 13 common-matrix comparison report](mmg_route13_common_matrix_comparison_report.md). The result remains KVLCC2_L64 benchmark evidence, not target-vessel physical validation.
