# Integration status

Last reconciled: 2026-11-26  
Repository: `297947/autonomous-navigation`  
Branch: `main`  
Project version: `0.8.3`

## 1. CI and repository baseline

| Check | Evidence | Status |
|---|---|---|
| Main-branch Python 3.11 test suite | [run 45774568618](https://github.com/297947/autonomous-navigation/actions/runs/45774568618) | 103 passed |
| Demo CLI | Same CI run | passed |
| MMG CLI checks | Same CI run | passed |
| Full KVLCC2_L64 real-backend benchmark | [run 45774133720](https://github.com/297947/autonomous-navigation/actions/runs/45774133720) | success |
| Full benchmark artifact | Artifact ID `15095123109` | 61 files, including 30 PNG plots and both time-step campaigns |
| Reproducible dependency lock | `uv.lock` | Committed; lockfile workflow resolved 105 packages, `uv sync --locked --extra dev`, 103 tests and demo passed |

## 2. Module-by-module status

| Module | Implemented | Verified | Remaining work |
|---|---|---|---|
| pymaneuvering 2.0.1 | Adapter, parameter mapping, audited wake-fraction patch | Real KVLCC2_L64 integration/full benchmark in Actions | Reconcile propeller/rudder particulars; raw reference time histories; target ship |
| ShipMMG 0.0.11 | Adapter and paired runner | Real KVLCC2_L64 integration/full benchmark in Actions | Verify equation/parameter differences; target ship |
| MMG metrics | Advance, Transfer, Tactical Diameter, zig-zag overshoot, paired RMSE | Full benchmark outputs | Independent raw trial trace comparison and uncertainty |
| NetworkX A*/Yen | Graph search, heading-expanded search, diversity filtering | Project unit tests and CI | ENC-backed map graph and MMG continuous feasibility |
| Occupancy grid | Metric occupancy-grid to directed graph | Project unit tests and CI | Raster/ENC ingestion, projection, depth and obstacle buffers |
| CPA/TCPA | Constant-relative-velocity calculation | Project unit tests and CI | Target prediction, uncertainty, dynamic ship domain |
| CORALL risk | SI-facing risk-score adaptation | Project unit tests and CI | Independent comparison on standardized scenarios |
| COLREGs | Encounter enum only | Not implemented | Rule-grounded encounter classification and action constraints |
| COLAV IModel/IController/ICOLAV | Structural adapters, two-input rudder/propeller baseline, pinned upstream submodule and packaging-only wheel patch | Fake/stub contract tests; upstream patch application and lock resolution passed | Real COLAV wheel installation, ENC scenario, Simulator.run() and MMG closed-loop smoke are running/pending |
| MPC | `MPCPlanner` protocol | Interface tests only | Symbolic MMG model, CasADi/IPOPT NMPC, safety validator, fallback |
| Route recovery | Four-condition deterministic decision function | Unit tests | Actual return-trajectory solver and event-triggered closed loop |
| Speed planning | Speed profile field in PathCandidate | Schema only | Segment speed constraints, ETA, propulsion power/energy model |
| LLM agents | Three role classes, provider-neutral protocol, workflow routing | Schema/routing tests | Real LLM provider, tool schemas, LangGraph compile and E2E |
| Target vessel | Null-valued parameter template | No target-ship parameter validation | Source/measurement/identification data and uncertainty |

## 3. MMG benchmark boundary

The full workflow used KVLCC2_L64 (64 m, 1:5 KVLCC2 benchmark model), not the thesis target ship. It ran straight, 35-degree turning and 10/10 zig-zag trials at 0.25 s and 0.5 s and checked maneuver completion.

The benchmark condition includes a literature-scaled MARIN RPM diagnostic. The upstream preset does not reproduce the MARIN self-propulsion point exactly. The reports distinguish the direct scaled RPM from the upstream preset's equilibrium-rate diagnostic and discuss rudder-area and propeller-curve provenance.

The current result is **real-backend software integration and benchmark execution**, not complete physical validation. Do not rank model accuracy using paired RMSE. Do not use KVLCC2 parameters as target-ship parameters.

Evidence:
- [Full benchmark report](mmg_full_validation_report.md)
- [MARIN comparison and parameter caveats](mmg_marin_reference_validation.md)
- [Reference data and scale conversion](mmg_reference_data.md)
- [Audited upstream patch](upstream_pymaneuvering_patch.md)

## 4. P0 completion and immediate execution order

P0 is complete on 2026-11-26. The project now has a pinned `uv.lock`, a pinned COLAV Simulator Git submodule, an auditable packaging-only patch for the upstream duplicate Hatch wheel inclusion, updated README/status/open-source records, and a locked Python 3.11 CI workflow. [Lockfile workflow 45786997069](https://github.com/297947/autonomous-navigation/actions/runs/45786997069) resolved 105 packages, installed the locked core development environment, ran 103 tests, ran the demo and checked the CLI entry points. The lockfile was committed to `main`.

Current main: `9ba9c1a2d6de39a5f5bfe1f5b4aa1d9b0c9c622f`. The real COLAV integration workflow is [run 45788103152](https://github.com/297947/autonomous-navigation/actions/runs/45788103152); its completion is not yet claimed.

1. P1: run the real COLAV Simulator package against the existing MMG model/controller adapters; first a minimal single-ship scenario, then a dynamic target ship.
3. P2: import a small, licensed ENC test area through the pinned seacharts/COLAV stack; convert to project ENU occupancy/navigation graph.
4. P3: run heading-constrained A* + Yen K on that chart and verify every route against land/depth buffers.
5. P4: add MMG-based route-following feasibility checks and route scoring.
6. P5: implement segment speed/ETA/power estimates.
7. P6: implement target tracking, CPA, COLREGs and local avoidance.
8. P7: implement CasADi + symbolic MMG MPC and independent safety validation.
9. P8: close the recovery/replanning loop.
10. P9: connect the three LLM agents and evaluate them against deterministic and single-agent baselines.

## 5. Acceptance policy

- A green CI run proves only the checks that actually ran.
- Fake/stub contract tests do not prove upstream runtime compatibility.
- A real-backend benchmark does not prove physical model validity.
- A complete simulator scenario does not prove safe real-vessel operation.
- Every result must record source revision, config, random seed, ship/environment state, units, timestamps and output artifacts.
- If a test exposes a method limitation, revise the method and rerun the controlled comparison; do not force the result to fit the original proposal.
