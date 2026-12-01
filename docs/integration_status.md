# Integration status

Last reconciled: 2026-12-01  
Repository: `297947/autonomous-navigation`  
Branch: `main`  
Project version: `0.8.3`

## 1. CI and repository baseline

| Check | Evidence | Status |
|---|---|---|
| Main-branch Python 3.11 regression suite | [run 45796524094](https://github.com/297947/autonomous-navigation/actions/runs/45796524094) | success; 105 tests passed |
| Reproducible locked baseline | [run 45786997069](https://github.com/297947/autonomous-navigation/actions/runs/45786997069) | success; resolved 105 packages, locked install, tests, demo and CLI checks |
| `uv.lock` | committed on `main` | pinned dependency resolution |
| Full KVLCC2_L64 dual-MMG benchmark | [run 45790660449](https://github.com/297947/autonomous-navigation/actions/runs/45790660449) | success |
| Full benchmark artifact | [run 45790660449](https://github.com/297947/autonomous-navigation/actions/runs/45790660449), artifact `15101339292` | 61 files, including 30 PNG plots and both time-step campaigns; ZIP contents independently inspected |
| COLAV Simulator + MMG real integration | [run 45796524070](https://github.com/297947/autonomous-navigation/actions/runs/45796524070) | success; real upstream `Simulator.run()`, real ENC, two ships, both rudder/yaw signs, 80 records per ship per scenario |
| COLAV integration artifact | artifact `15105376533` from run `45796524070` | contains negative-rudder and positive-rudder scenarios with metadata and ship CSV files |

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
| COLAV Simulator 1.0.0 | Pinned submodule, packaging-only wheel fix, real IModel/IController bridge, ICOLAV-compatible LOS baseline | Real upstream `Simulator.run()` with KVLCC2_L64 MMG own-ship, real ENC and moving target; positive/negative rudder and yaw responses | Dynamic COLAV avoidance; disturbances; closed-loop MPC |
| seacharts 2.2.0 | Pinned upstream dependency; source API, output geometry and MIT license reviewed | Real ENC load through COLAV ScenarioGenerator in the smoke run | Project-owned ENC-to-ENU occupancy/navigation graph and chart-backed A*/Yen |
| MPC | `MPCPlanner` protocol | Interface tests only | Symbolic MMG model, CasADi/IPOPT NMPC, independent safety validator and fallback |
| Route recovery | Four-condition deterministic decision function | Unit tests | Actual return-trajectory solver and event-triggered closed loop |
| Speed planning | Speed profile field in PathCandidate | Schema only | Segment speed constraints, ETA, propulsion power/energy model |
| LLM agents | Three role classes, provider-neutral protocol, workflow routing | Schema/routing tests | Real LLM provider, tool schemas, LangGraph compile and E2E |
| Target vessel | Null-valued parameter template | No target-ship parameter validation | Source/measurement/identification data and uncertainty |

## 3. COLAV + MMG real-run evidence and scope

Successful dual-direction run: [GitHub Actions 45796524070](https://github.com/297947/autonomous-navigation/actions/runs/45796524070)
Artifact: `colav-mmg-real-integration`, ID `15105376533`.

The workflow installed the pinned upstream stack in Python 3.11.9 and executed the real COLAV Simulator 1.0.0 `Simulator.run()` against the upstream head-on ENC scenario. Own-ship used the project pymaneuvering 2.0.1 KVLCC2_L64 MMG model and two-actuator rudder/propeller controller. The target ship remained the upstream non-MMG target model.

| Setting / result | Negative-rudder case | Positive-rudder case |
|---|---:|---:|
| Initial own-ship heading | 60 deg | 30 deg |
| Nominal route heading | 45 deg | 45 deg |
| Initial speed | 3.568 m/s | 3.568 m/s |
| Duration / step | 40 s / 0.5 s | 40 s / 0.5 s |
| Seed | 42 | 42 |
| Own-ship / target records | 80 / 80 | 80 / 80 |
| Max absolute rudder | 0.4825 rad | 0.4835 rad |
| Max absolute yaw rate | 0.02231 rad/s | 0.02164 rad/s |
| Signed heading change | -0.5818 rad | +0.5706 rad |

Both cases passed explicit assertions that rudder, yaw-rate and heading-change signs agree with the requested direction. The workflow also checked finite state/control output, rudder and propeller bounds, and nonzero displacement of both vessels.

**Important boundary:** this verifies real upstream simulator/model/controller integration, LOS nominal route following and rudder/yaw response in both directions. It does not validate dynamic collision avoidance, COLREGs, MPC, safe passing distance, wind/current response or real-vessel operation. KVLCC2_L64 is a 1:5 KVLCC2 benchmark model, not the thesis target ship.

The artifact is from the corrected runner. The non-MMG target vessel's MMG-specific `rudder_rad` and `propeller_rps` CSV columns are intentionally blank; target generalized forces are not mislabeled as actuator measurements.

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
- The dual-direction COLAV smoke proves Simulator/model/controller integration and LOS rudder/yaw response only; it is not a dynamic collision-avoidance benchmark.
- Every result must record source revision, config, random seed, ship/environment state, units, timestamps and output artifacts.
- If a test exposes a method limitation, revise the method and rerun the controlled comparison; do not force the result to fit the original proposal.
