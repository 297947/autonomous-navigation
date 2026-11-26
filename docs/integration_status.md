# Integration status

Last reconciled: 2026-11-26  
Repository: `297947/autonomous-navigation`  
Branch: `main`  
Current main: `2316b4d1a9d28e7a753043a37e248db9098c083a`  
Project version: `0.8.3`

## 1. CI and repository baseline

| Check | Evidence | Status |
|---|---|---|
| Main-branch Python 3.11 regression suite | [run 45794446085](https://github.com/297947/autonomous-navigation/actions/runs/45794446085) | success; 103 tests passed |
| Reproducible locked baseline | [run 45786997069](https://github.com/297947/autonomous-navigation/actions/runs/45786997069) | success; resolved 105 packages, locked install, tests, demo and CLI checks |
| `uv.lock` | committed on `main` | pinned dependency resolution |
| Full KVLCC2_L64 dual-MMG benchmark | [run 45790660449](https://github.com/297947/autonomous-navigation/actions/runs/45790660449) | success |
| Full benchmark artifact | [run 45774133720](https://github.com/297947/autonomous-navigation/actions/runs/45774133720), artifact `15095123109` | 61 files, including 30 PNG plots and both time-step campaigns |
| COLAV Simulator + MMG real integration | [run 45793460294](https://github.com/297947/autonomous-navigation/actions/runs/45793460294) | success; real upstream `Simulator.run()`, ENC scenario, two ships, 80 records each |
| COLAV turning-response follow-up | [run 45794446153](https://github.com/297947/autonomous-navigation/actions/runs/45794446153) | in progress at last reconciliation; tests nonzero rudder/yaw response |

## 2. Module-by-module status

| Module | Implemented | Verified | Remaining work |
|---|---|---|---|
| pymaneuvering 2.0.1 | Adapter, parameter mapping, audited wake-fraction patch | Real KVLCC2_L64 full benchmark and COLAV Simulator own-ship integration | Reconcile propeller/rudder particulars; raw reference time histories; thesis target ship |
| ShipMMG 0.0.11 | Adapter and paired runner | Real KVLCC2_L64 full benchmark | Verify equation/parameter differences; thesis target ship |
| MMG metrics | Advance, Transfer, Tactical Diameter, zig-zag overshoot, paired RMSE | Full benchmark outputs | Independent raw trial trace comparison and uncertainty |
| NetworkX A*/Yen | Graph search, heading-expanded search, diversity filtering | Project unit tests and CI | ENC-derived navigation graph and MMG continuous feasibility |
| Occupancy grid | Metric occupancy-grid to directed graph | Project unit tests and CI | Production ENC/raster ingestion, projection, depth and obstacle buffers |
| CPA/TCPA | Constant-relative-velocity calculation | Project unit tests and CI | Target prediction, uncertainty, dynamic ship domain |
| CORALL risk | SI-facing risk-score adaptation | Project unit tests and CI | Independent comparison on standardized scenarios |
| COLREGs | Encounter enum only | Not implemented | Rule-grounded encounter classification and action constraints |
| COLAV Simulator 1.0.0 | Pinned submodule, packaging-only wheel fix, real IModel/IController bridge, ICOLAV-compatible LOS baseline | Real upstream `Simulator.run()` with a real KVLCC2_L64 MMG own-ship, ENC and moving target ship | Positive/negative rudder tests; dynamic COLAV avoidance; disturbances; closed-loop MPC |
| seacharts 2.2.0 | Pinned upstream dependency | Real ENC load through COLAV ScenarioGenerator in the smoke run | Project-owned ENC-to-ENU occupancy/navigation graph |
| MPC | `MPCPlanner` protocol | Interface tests only | Symbolic MMG model, CasADi/IPOPT NMPC, independent safety validator and fallback |
| Route recovery | Four-condition deterministic decision function | Unit tests | Actual return-trajectory solver and event-triggered closed loop |
| Speed planning | Speed profile field in PathCandidate | Schema only | Segment speed constraints, ETA, propulsion power/energy model |
| LLM agents | Three role classes, provider-neutral protocol, workflow routing | Schema/routing tests | Real LLM provider, tool schemas, LangGraph compile and E2E |
| Target vessel | Null-valued parameter template | No target-ship parameter validation | Source/measurement/identification data and uncertainty |

## 3. COLAV + MMG real-run evidence and scope

Successful run: [GitHub Actions 45793460294](https://github.com/297947/autonomous-navigation/actions/runs/45793460294)  
Artifact: `colav-mmg-real-integration`, ID `15102978395`.

The workflow installed the pinned upstream stack in Python 3.11.9 and executed the real upstream COLAV Simulator 1.0.0 `Simulator.run()` on its `head_on.yaml` scenario with a real ENC load through seacharts 2.2.0. Own-ship was replaced by the project pymaneuvering 2.0.1 KVLCC2_L64 MMG model and two-actuator rudder/propeller controller; the target ship remained the upstream scenario's non-MMG target model.

| Setting / result | Value |
|---|---:|
| Own-ship model | KVLCC2_L64, 1:5 KVLCC2 benchmark |
| Initial speed | 3.568 m/s |
| Equilibrium propeller rate | 3.977275 rps |
| Scenario duration / step | 40 s / 0.5 s |
| Seed | 42 |
| Own-ship / target-ship records | 80 / 80 |
| Own-ship displacement | 140.936 m |
| Target-ship displacement | 140.936 m |
| Simulator / seacharts / pymaneuvering | 1.0.0 / 2.2.0 / 2.0.1 |

**Important boundary:** in this first run, own-ship started aligned with the nominal route (45°), so the rudder command was effectively zero. This proves the real simulator/model/controller integration and straight-line MMG state propagation, but does not prove a turning response. Follow-up run [45794446153](https://github.com/297947/autonomous-navigation/actions/runs/45794446153) changes initial heading to 60° against a 45° route and asserts a nonzero rudder command and yaw-rate response; it was still running at this reconciliation.

The first artifact's `target_ship.csv` includes target-controller generalized-force values in columns named `rudder_rad` and `propeller_rps`. Those two target columns are **not valid actuator measurements** and must be ignored. The runner was corrected in commit `2316b4d1a9d28e7a753043a37e248db9098c083a` to leave MMG-specific actuator columns blank for the non-MMG target ship; the follow-up run will produce the corrected artifact.

This smoke uses an upstream LOS nominal route-following baseline. It does **not** validate dynamic collision avoidance, COLREGs, MPC, safe passing distance, or real-vessel operation. KVLCC2_L64 is not the thesis target ship.

## 4. MMG benchmark boundary

The full workflow used KVLCC2_L64 (64 m, 1:5 KVLCC2 benchmark model), not the thesis target ship. It ran straight, 35-degree turning and 10/10 zig-zag trials at 0.25 s and 0.5 s and checked maneuver completion.

The benchmark condition includes a literature-scaled MARIN RPM diagnostic. The upstream preset does not reproduce the MARIN self-propulsion point exactly. The reports distinguish the direct scaled RPM from the upstream preset's equilibrium-rate diagnostic and discuss rudder-area and propeller-curve provenance.

The current result is **real-backend software integration and benchmark execution**, not complete physical validation. Do not rank model accuracy using paired RMSE. Do not use KVLCC2 parameters as target-ship parameters.

Evidence:
- [Full benchmark report](mmg_full_validation_report.md)
- [MARIN comparison and parameter caveats](mmg_marin_reference_validation.md)
- [Reference data and scale conversion](mmg_reference_data.md)
- [Audited upstream patch](upstream_pymaneuvering_patch.md)

## 5. Engineering and environment findings

- The pinned COLAV Simulator 1.0.0 source has a duplicate Hatch wheel inclusion entry. A packaging-only patch under `patches/colav-simulator/` removes the duplicate; upstream algorithm code and the MIT license are unchanged.
- Python 3.11.18 in the GDAL 3.12 container required OpenSSL 3.3 symbols unavailable in that image. The COLAV integration workflow pins Python 3.11.9 and verifies the Python/OpenSSL ABI before installing packages.
- OpenCV's runtime import required `libgthread-2.0.so.0`; the workflow installs `libglib2.0-0t64` alongside the GDAL build/runtime dependencies.
- Optional upstream `rrt_star_lib` emits a warning when absent. The current LOS smoke does not use the RRT* planner.

## 6. Acceptance policy

- A green CI run proves only the checks that actually ran.
- Fake/stub contract tests do not prove upstream runtime compatibility.
- A real-backend benchmark does not prove physical model validity.
- A complete simulator scenario does not prove safe real-vessel operation.
- The first COLAV smoke proves Simulator/model/controller integration and straight-line propagation only; it is not a dynamic collision-avoidance benchmark.
- Every result must record source revision, config, random seed, ship/environment state, units, timestamps and output artifacts.
- If a test exposes a method limitation, revise the method and rerun the controlled comparison; do not force the result to fit the original proposal.
