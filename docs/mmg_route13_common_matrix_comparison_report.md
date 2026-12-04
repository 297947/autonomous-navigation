# Candidate 13: Common 26-Configuration Robustness and Pareto Comparison

**Date:** 2026-12-04  
**Branch:** `work/enc-enu-navigation-graph`  
**Route geometry screen:** [run 47258991813](https://github.com/297947/autonomous-navigation/actions/runs/47258991813), artifact `15804188738`  
**Candidate-13 robustness:** [run 47259764821](https://github.com/297947/autonomous-navigation/actions/runs/47259764821), artifact `15806415285`  
**Offline common-matrix comparison:** [run 47260682098](https://github.com/297947/autonomous-navigation/actions/runs/47260682098), artifact `15806775703`  
**Model:** pymaneuvering 2.0.1 real MMG `Vessel.pstep()`, KVLCC2_L64

## 1. Purpose and compute boundary

Candidate 13 was generated using turn and safe-water clearance penalties, passed the nominal MMG screen, and was then evaluated against the same 26 unique run configurations represented by the original three OFAT campaign matrices.

The original 270-case MMG data were reused, with the exact duplicate fine-campaign nominal configuration removed from the comparison matrix. Candidate 13 was evaluated against the same 26 unique parameter/duration configurations. The comparison workflow then merged candidate 13 with the original ten routes and rebuilt the robustness summary, speed plans and Pareto rankings offline.

- Original OFAT runs reused: 270.
- Original routes in comparison: 10.
- New route: candidate 13.
- Common unique run configurations per route: 26.
- Merged robustness rows: 11 × 26 = 286.
- Speed plans rebuilt: 11 × 3 = 33.
- MMG simulations executed by the comparison workflow: **0**.

### Nominal repeat audit

One redundant candidate-13 nominal simulation occurred: the candidate-13 nominal screen in run `47258991813` and the refinement-campaign nominal run in `47259764821` used identical settings and produced identical `route_feasibility.csv` rows. The comparison records the condition once in the 26-configuration matrix and identifies the redundant call explicitly. The fine-campaign nominal duplicate from the original 270-case design was also excluded. No original candidate 1–10 MMG simulation, 270-case OFAT run, 32-case interaction run or six-case boundary-refinement run was repeated.

Thus candidate 13 has 26 unique run configurations represented, 25 unique additional configurations beyond its initial nominal screen, and one redundant nominal MMG call in the robustness workflow. The duplicate does not count as an independent condition.

## 2. Common-matrix robustness results

| Candidate | Feasible | Pass rate | Maximum cross-track | Minimum signed clearance | Maximum excursion depth | Total outside length | Unsafe chords |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 24/26 | 92.31% | 67.881 m | -0.1744 m | 0.1744 m | 0.4121 m | 2 |
| 2 | 14/26 | 53.85% | 76.914 m | -0.6920 m | 0.6920 m | 3.8965 m | 7 |
| 3 | 14/26 | 53.85% | 76.914 m | -0.6920 m | 0.6920 m | 3.8965 m | 7 |
| 4 | 21/26 | 80.77% | 76.914 m | +76.594 m | 0 m | 0 m | 0 |
| 5 | 21/26 | 80.77% | 76.914 m | +107.411 m | 0 m | 0 m | 0 |
| 6 | 21/26 | 80.77% | 76.914 m | +50.846 m | 0 m | 0 m | 0 |
| 7 | 21/26 | 80.77% | 76.914 m | +135.916 m | 0 m | 0 m | 0 |
| 8 | 21/26 | 80.77% | 76.914 m | +129.031 m | 0 m | 0 m | 0 |
| 9 | 21/26 | 80.77% | 76.914 m | +162.686 m | 0 m | 0 m | 0 |
| 10 | 21/26 | 80.77% | 76.914 m | +198.813 m | 0 m | 0 m | 0 |
| **13** | **26/26** | **100%** | **48.749 m** | **+206.627 m** | **0 m** | **0 m** | **0** |

Candidate 13 is the only route that passes all 26 unique run configurations. Its minimum signed clearance is positive in every recorded state/chord metric; its aggregate minimum is +206.627 m. No outside chord, excursion depth or unsafe duration was recorded. Its maximum cross-track error is 48.749 m, below the 75 m limit.

The other route failure mechanisms remain distinct:
- Candidate 1 remains within the cross-track limit but has two geometry excursions.
- Candidates 4–10 have no sampled water excursion but exceed the 75 m cross-track limit in some conditions.
- Candidates 2 and 3 have both cross-track failures and water excursions.

## 3. Hard route-acceptance decision

The three hard gates remain separate from Pareto ranking:

1. All 26 unique run configurations feasible.
2. Maximum cross-track error no greater than 75 m.
3. No sampled excursion outside the already-buffered safe-water geometry.

**Candidate 13 is the only route accepted by all three benchmark hard gates.** Candidates 1–10 fail at least one gate. The three Pareto ranking metadata files all report `hard_gate_accepted_candidate_ids: [13]`.

This is a deterministic KVLCC2_L64 benchmark acceptance under the stated 26-condition matrix, not target-vessel physical validation or an operational navigation-safety certificate.

## 4. Speed plans for candidate 13

The 26-condition robustness summary was supplied to the deterministic speed planner. Candidate 13 received three plans:

| Preference | Selected speed scale | ETA | Relative energy proxy |
|---|---:|---:|---:|
| Time | 1.0 | 587.269 s | 6,415.011 equivalent-distance m |
| Balanced | 0.8 | 709.131 s | 4,262.318 equivalent-distance m |
| Energy proxy | 0.7 | 800.478 s | 3,303.842 equivalent-distance m |

All three plans carry the 26/26 pass rate and the signed geometry metrics. The energy proxy remains `integral(v² ds)` in equivalent-distance metres, not shaft energy, fuel or kWh. ETA remains a kinematic estimate, not a full MMG speed-profile simulation.

Across all eleven routes, mean ETA / energy proxy for time, balanced and energy preferences were:
- Time: 602.242 s / 6,166.724 m.
- Balanced: 727.049 s / 4,103.826 m.
- Energy proxy: 820.283 s / 3,190.377 m.

## 5. Pareto ranking across eleven routes

All three preferences produced two Pareto fronts. Candidate 13 is priority order 1 and the only hard-gate accepted route in each ranking.

| Preference | Pareto front 1 | Pareto front 2 |
|---|---|---|
| Time | 13, 1, 10, 9, 7, 8, 5, 4, 2 | 6, 3 |
| Balanced | 13, 1, 10, 9, 8, 5, 4, 2 | 7, 6, 3 |
| Energy proxy | 13, 1, 10, 9, 7, 8, 5, 4, 2 | 6, 3 |

Pareto front 1 is still a comparative non-dominance result. Candidates 1, 2, 4–10 remain on front 1 for some preferences despite failing a hard gate. Candidate 13 is the only route that should be retained as the accepted benchmark candidate under the current three hard gates.

## 6. Reproducibility

- Original ENC and 270-case source: run `46598254923`, artifact `15462784121`.
- Three-route geometry optimization: run `47258991813`, artifact `15804188738`.
- Candidate-13 26-configuration validation: run `47259764821`, artifact `15806415285`.
- Offline common-matrix merge, speed planning and Pareto ranking: run `47260682098`, artifact `15806775703`.
- The offline comparison workflow records zero MMG simulations executed and leaves source artifacts unchanged.

## 7. Scope and limitations

- The results use the KVLCC2_L64 benchmark fixture, not the thesis target-vessel model.
- The 26 run configurations are deterministic OFAT conditions, not Monte Carlo or stochastic sea-state coverage.
- Geometry metrics describe the saved piecewise-linear centreline up to simulation termination, not an unsampled continuous MMG curve or oriented swept hull.
- Static ENC geometry is used. Moving traffic, COLREGs, wind/current, tide, squat, dynamic UKC and target-vessel actuator identification are not included.
- These results establish a strong benchmark software candidate, not a physical validation or real-vessel navigation safety certificate.
