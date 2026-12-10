# Integration status

Last reconciled: 2026-12-01  
Repository: `297947/autonomous-navigation`  
Branch: `work/enc-enu-navigation-graph` ([PR #1](https://github.com/297947/autonomous-navigation/pull/1), open)  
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
| ENC → ENU → occupancy → heading A* + Yen (PR #1) | [run 46568875038](https://github.com/297947/autonomous-navigation/actions/runs/46568875038), artifact `15449581018` | success; real FileGDB via seacharts 2.2.0; 118 tests passed; 6,562 free cells, 50,432 directed edges, 10 distinct routes |
| Continuous MMG route-following screen (PR #1) | [run 46572191483](https://github.com/297947/autonomous-navigation/actions/runs/46572191483), artifact `15450528963` | success; 131 tests passed; real pymaneuvering 2.0.1 `pstep`; 10/10 ENC candidates reached goal within configured limits |
| MMG route robustness OFAT + boundary refinement (PR #1) | [run 46579017290](https://github.com/297947/autonomous-navigation/actions/runs/46579017290), artifact `15453564394` | success; full optional-dependency suite 140 passed; 100 + 80 = 180 real `pstep` simulations; 88/100 + 64/80 feasible; heading boundary bracketed between -12.5° and -15°; Kp failure is route-dependent |
| ENC segment speed planning (PR #1) | [run 46587332840](https://github.com/297947/autonomous-navigation/actions/runs/46587332840), artifact `15457976446` | success; full optional-dependency suite 159 passed; 10 ENC candidates × 3 objectives = 30 speed plans; time/balanced/energy proxy plans all satisfy configured constraints |

## 2. Module-by-module status

| Module | Implemented | Verified | Remaining work |
|---|---|---|---|
| pymaneuvering 2.0.1 | Adapter, parameter mapping, audited wake-fraction patch, continuous route-feasibility and OFAT robustness runners | Real KVLCC2_L64 full benchmark, COLAV Simulator own-ship integration, 10 baseline route runs and 180 OFAT `pstep` simulations across two campaigns | Candidate-level robust ranking; finer failure envelope; actuator dynamics; raw reference time histories; thesis target ship calibration |
| ShipMMG 0.0.11 | Adapter and paired runner | Real KVLCC2_L64 full benchmark | Verify equation/parameter differences; thesis target ship |
| MMG metrics | Advance, Transfer, Tactical Diameter, zig-zag overshoot, paired RMSE | Full benchmark outputs | Independent raw trial trace comparison and uncertainty |
| NetworkX A*/Yen | A* with admissible metric heuristic, heading-expanded search, Yen K, spatial-loop filtering and diversity filtering | Unit tests plus real ENC route run; 10 distinct loopless candidates sorted by graph cost; all 10 passed the first KVLCC2_L64 MMG route-following screen | Multi-area route benchmarks, sensitivity analysis and target-ship validation |
| Continuous MMG route feasibility | Polyline look-ahead guidance, real pymaneuvering `pstep`, rudder-angle/rate limits, speed/yaw/cross-track checks and buffered-water trajectory validation | [run 46572191483](https://github.com/297947/autonomous-navigation/actions/runs/46572191483): 10/10 candidates reached goal; no configured hard-limit or safe-water violations | Controller calibration, propeller/steering actuator dynamics, multi-speed/heading tests, dynamic traffic and thesis target ship |
| MMG route robustness | Deterministic OFAT speed/heading/gain matrix plus intermediate boundary refinement; per-scenario and per-candidate diagnostics | [run 46579017290](https://github.com/297947/autonomous-navigation/actions/runs/46579017290): 180 simulations, 152 feasible; -12.5° passes 10/10 vs -15° 1/10; Kp=0.65/0.70/0.75 pass 7/10, 8/10, 8/10 | Candidate robustness ranking, finer route-specific Kp boundaries, combined perturbations, randomized robustness and target-vessel calibration |
| Occupancy grid | Full-cell-covered local-ENU raster and metric directed NetworkX graph; diagonal corner cutting disabled | Real ENC run: 112 × 112 grid, 6,562 free cells, 50,432 directed edges | Resolution sensitivity, restricted-area layer, multi-chart coverage |
| Project geospatial adapter | `LocalENUFrame`, pinned seacharts loader, CRS validation, depth-bin selector, conservative clearance and occupancy raster | Real `More_og_Romsdal_utm33.gdb` load through the project adapter; endpoint and route-geometry safety checks passed | Additional CRS zones, restricted-area source, tide/UKC/squat corrections |
| CPA/TCPA | Constant-relative-velocity calculation | Project unit tests and CI | Target prediction, uncertainty, dynamic ship domain |
| CORALL risk | SI-facing risk-score adaptation | Project unit tests and CI | Independent comparison on standardized scenarios |
| COLREGs | Encounter enum only | Not implemented | Rule-grounded encounter classification and action constraints |
| COLAV Simulator 1.0.0 | Pinned submodule, packaging-only wheel fix, real IModel/IController bridge, ICOLAV-compatible LOS baseline | Real upstream `Simulator.run()` with KVLCC2_L64 MMG own-ship, real ENC and moving target; positive/negative rudder and yaw responses | Dynamic COLAV avoidance; disturbances; closed-loop MPC |
| seacharts 2.2.0 | Pinned upstream dependency; source API, output geometry and MIT license reviewed | Real FileGDB load through both COLAV ScenarioGenerator and project-owned ENC adapter | Other chart products/CRSs and additional feature layers |
| MPC | `MPCPlanner` protocol | Interface tests only | Symbolic MMG model, CasADi/IPOPT NMPC, independent safety validator and fallback |
| Route recovery | Four-condition deterministic decision function | Unit tests | Actual return-trajectory solver and event-triggered closed loop |
| Speed planning | Metric route segmentation, corner-curvature proxy, forward/backward acceleration constraints, ETA and relative energy proxy; time/balanced/energy grid-search preferences | [run 46587332840](https://github.com/297947/autonomous-navigation/actions/runs/46587332840): 30 plans over 10 real ENC routes; mean ETA 603.7/728.8/822.3 s for time/balanced/energy preferences | Calibrate target-vessel limits, current/ground-speed coupling, propulsion power/fuel model, finer Pareto search and route-speed joint ranking |
| LLM agents | Three role classes, provider-neutral protocol, workflow routing | Schema/routing tests | Real LLM provider, tool schemas, LangGraph compile and E2E |
| Target vessel | Null-valued parameter template, parameter/provenance preflight, canonical trial-data validator and manifest schema | Parameter and trial-data validator unit tests only; no target-ship parameter set or real trial data supplied | Exact vessel identity, primary source documents, real normalized maneuvering datasets, parameter identification and independent physical validation |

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

## 4. Project-owned ENC → ENU → occupancy → A*/Yen evidence

Successful real-backend run: [GitHub Actions 46568875038](https://github.com/297947/autonomous-navigation/actions/runs/46568875038), artifact `15449581018`.

The workflow installed the pinned COLAV Simulator 1.0.0 / seacharts 2.2.0 stack, read the actual `More_og_Romsdal_utm33.gdb` FileGDB through the project adapter, validated EPSG:25833, transformed chart geometries through WGS84/ECEF into local ENU, selected the 10 m seabed minimum-depth layer for a 6.16 m required chart depth, buffered unsafe water by a 57.52 m circumscribed-hull radius, and rasterized only cells fully covered by safe navigable geometry.

| Metric | Result |
|---|---:|
| Local chart grid | 112 × 112 cells at 50 m |
| Free occupancy cells / graph nodes | 6,562 |
| Directed graph edges | 50,432 |
| Requested Yen K | 10 |
| Distinct spatially loopless routes | 10 |
| Route length in this rasterized scenario | 2,954.163 m each |
| Pairwise directed-edge overlap | 0.000–0.844; mean 0.306 |
| Start / goal cell-centre offset | 23.605 m / 22.453 m |

All 10 route sequences were independently inspected in the artifact and are distinct. Each route is loopless in the spatial graph, and its complete centreline is covered by the buffered navigable geometry. The original start/goal points and their connectors to the selected cell centres are also checked. The 10 paths happen to have equal length in this particular 50 m grid; this is not evidence of distinct continuous-MMG performance or different ETA.

Artifacts include `route_candidates.csv`, `route_points.csv`, WGS84 `route_candidates.geojson`, `metadata.json` and `enc_route_candidates.png`. The PNG includes Kartverket / CC BY 4.0 attribution.

**Important limitations:** this source supplies chart depth-area, land and shore geometries, not a validated restricted-area layer. No tide, water-level, squat or dynamic UKC correction is applied. The circular clearance is a conservative grid approximation, not an oriented swept-hull model. The KVLCC2_L64 dimensions are a software fixture, not the thesis target vessel. Discrete heading bins do not establish continuous MMG maneuverability.

## 5. Continuous MMG route-following feasibility evidence

Successful real-backend run: [GitHub Actions 46572191483](https://github.com/297947/autonomous-navigation/actions/runs/46572191483), artifact `15450528963`.

The workflow first regenerated the real ENC-derived routes and exact local-ENU buffered navigable geometry, then loaded all 10 route candidates into the project MMG screening runner. Each candidate was simulated with the pinned pymaneuvering 2.0.1 KVLCC2_L64 model through the real `Vessel.pstep` API. The deterministic baseline uses `PymaneuveringColavController` heading/speed feedback and a rudder-rate limiter.

**Fixed screening condition:** initial speed 3.568 m/s; initial heading from the ENC COLAV scenario (0.92433 rad ENU); integration step 0.5 s; look-ahead 150 m; arrival radius 75 m; maximum duration 1,200 s. Hard limits: rudder ±35°, rudder rate 5.14296°/s, yaw rate 0.05 rad/s, speed 1.0–5.5 m/s, cross-track 75 m. The complete simulated centreline at each 0.5 s step must remain covered by the exact buffered safe-water WKB geometry.

| Metric across 10 routes | Result |
|---|---:|
| Feasible / reached goal | 10 / 10 |
| Simulation time | 867.0–948.5 s |
| Maximum cross-track error | 40.4–62.2 m |
| Maximum absolute rudder | 23.3–35.0° |
| Maximum rudder rate | 5.14296°/s (configured cap) |
| Maximum absolute yaw rate | 0.0201–0.0257 rad/s (limit 0.05) |
| Minimum / maximum speed observed | 2.41–3.67 m/s (limits 1.0–5.5) |
| Minimum residual distance to buffered-water boundary | 2.38 m (candidates 2 and 3) |

All 10 runs reached the 75 m goal radius without leaving the buffered navigable geometry or violating configured limits. Candidates 5 and 6 briefly reached the 35° rudder-angle cap (about 2.0% and 1.7% of recorded samples respectively). Candidates 2 and 3 retained only about 2.38 m of additional centreline margin inside the already-buffered geometry; the underlying buffer itself includes the 57.52 m circumscribed-hull radius (64 m × 11.6 m benchmark hull plus 25 m margin). These routes deserve attention in the next robustness/sensitivity campaign.

Artifact outputs include `route_feasibility.csv`, per-step `mmg_trajectory_points.csv`, WGS84 `mmg_trajectories.geojson`, `metadata.json` and `mmg_route_feasibility.png`.

**Scope boundary:** this is one static-chart route-following baseline for the KVLCC2_L64 software fixture. The 0.5 s `pstep` integration uses a command slew limiter, not a separately identified physical rudder actuator model. No propeller dynamics, moving targets, COLREGs, wind/current, tide, squat, dynamic UKC or independent target-ship parameter validation is included. The result is not a physical-model or real-vessel safety certificate.
## 6. MMG route-following robustness evidence

Successful full optional-dependency run: [GitHub Actions 46579017290](https://github.com/297947/autonomous-navigation/actions/runs/46579017290), artifact `15453564394`. The full suite reported **140 passed**; the core workflow reported **133 passed, 7 skipped** because the core job intentionally omits optional `pyproj`/`shapely` dependencies.

The first 10-condition campaign passed 88/100 simulations. A second boundary-refinement campaign added eight conditions and 80 simulations, of which 64 passed. Across both distinct OFAT campaigns, 152/180 simulations passed; this pooled figure is descriptive only because the scenario sets overlap at the nominal condition.

The campaign reused the real ENC-derived candidate routes and buffered-water WKB, then executed 10 deterministic one-factor-at-a-time operating conditions for each of 10 candidates (100 real pymaneuvering 2.0.1 `pstep` simulations).

| One-factor condition | Feasible routes | Pass rate |
|---|---:|---:|
| Nominal: 3.568 m/s, 0°, Kp=0.8, Kd=1.5 | 10/10 | 100% |
| Speed 2.8 m/s | 10/10 | 100% |
| Speed 4.2 m/s | 10/10 | 100% |
| Initial heading -10° | 10/10 | 100% |
| Initial heading +10° | 10/10 | 100% |
| Initial heading +15° | 10/10 | 100% |
| Initial heading -15° | 1/10 | 10% |
| Low heading gain Kp=0.6 | 7/10 | 70% |
| High heading gain Kp=1.0 | 10/10 | 100% |
| Higher yaw damping Kd=2.0 | 10/10 | 100% |

Overall 88/100 simulations passed (88%). No candidate passed all ten scenarios. Candidate 1 passed 9/10; candidates 2 and 3 passed 8/10; candidates 4–10 passed 9/10.

Failure analysis:
- The -15° initial-heading case caused candidates 2–10 to exceed the 75 m cross-track limit (maximum 76.369 m, reached after 29 s). Their sampled trajectories did not leave the buffered safe-water polygon; this is a tracking-error failure, not a chart-grounding failure.
- Kp=0.6 caused candidates 1–3 to leave the buffered safe-water polygon. The maximum outside length of the first violating 0.5 s trajectory segment was 0.998 m. Candidates 4–10 passed.
- The -10°, +10° and +15° initial-heading cases all passed. The asymmetry between -15° and +15° indicates that the initial heading error interacts with local route geometry and available water, not just its absolute magnitude.
- The 2.8 m/s case passed all routes, but candidate 2 required 1,193 s against the 1,200 s time cap; rerun boundary cases with a longer cap before interpreting this as generous schedule margin.

Metric semantics: `min_buffer_margin_m` is an **unsigned** point-to-boundary distance and must not be interpreted as a signed clearance metric when a segment crosses outside the polygon. `outside_segment_length_m` records the outside portion for each sampled integration segment; route-level `unsafe_segment_length_m` accumulates those lengths up to termination. The campaign terminates each candidate at the first detected hard-constraint violation.

Outputs include `robustness_summary.csv`, `robustness_by_scenario.csv`, `robustness_by_candidate.csv`, `trajectory_index.csv`, `robustness_pass_matrix.png`, per-scenario trajectories/GeoJSON/metadata and the exact ENC WKB geometry. See [full MMG route robustness report](mmg_route_robustness_report.md).

**Scope boundary:** this is a deterministic one-factor-at-a-time sensitivity campaign for the KVLCC2_L64 1:5 benchmark model, fixed static chart and baseline LOS/look-ahead controller. It does not include combined factor interactions, Monte Carlo perturbations, moving targets, COLREGs, wind/current, tide, squat, dynamic UKC, identified rudder/propeller dynamics or thesis target-vessel calibration. It is software/benchmark robustness evidence, not physical validation or a real-vessel safety certificate.
### 6.1 Failure-boundary refinement

The follow-up [run 46579017290](https://github.com/297947/autonomous-navigation/actions/runs/46579017290) executed eight operating conditions × ten routes = 80 real MMG simulations with a 1,500 s cap.

| Refinement condition | Feasible routes | Pass rate |
|---|---:|---:|
| Initial heading -5° | 10/10 | 100% |
| Initial heading -7.5° | 10/10 | 100% |
| Initial heading -12.5° | 10/10 | 100% |
| Initial heading -15° | 1/10 | 10% |
| Kp=0.65 | 7/10 | 70% |
| Kp=0.70 | 8/10 | 80% |
| Kp=0.75 | 8/10 | 80% |

The heading boundary for candidates 2–10 is bracketed between -12.5° (all pass; maximum cross-track 73.724 m) and -15° (only candidate 1 passes; the other nine reach 76.369 m cross-track after 29 s). Candidate 1 passed the tested -15° condition.

The controller-gain boundary is route-dependent. Candidate 1 fails at Kp=0.65 but passes at 0.70 and 0.75, placing its transition between 0.65 and 0.70. Candidates 2 and 3 fail at all tested intermediate gains (0.65/0.70/0.75) but pass at the 0.8 baseline, so their transition is bracketed between 0.75 and 0.8. Candidates 4–10 pass all tested gains.

Candidate pass counts within the eight-condition refinement matrix: candidate 1 = 7/8; candidates 2 and 3 = 4/8; candidates 4–10 = 7/8. No candidate passes all eight conditions.

The three gain profiles fail because candidates leave buffered safe water. The maximum route-level outside-segment accumulations were 0.238 m at Kp=0.65, 0.256 m at Kp=0.70 and 0.391 m at Kp=0.75. Per-step outside_segment_length_m records each sampled segment; route-level unsafe_segment_length_m accumulates outside lengths up to termination. min_buffer_margin_m is an unsigned point-to-boundary distance, not signed clearance.

Full details and per-route outputs: [MMG route robustness boundary refinement report](mmg_route_robustness_refinement_report.md). The result remains a deterministic static-chart KVLCC2_L64 software benchmark, not target-ship physical validation.
## 7. ENC candidate segment speed planning evidence

Successful full optional-dependency run: [GitHub Actions 46587332840](https://github.com/297947/autonomous-navigation/actions/runs/46587332840), artifact `15457976446`. The full suite reported **159 passed**; the core workflow reported **152 passed, 7 skipped** because the core job intentionally omits optional `pyproj`/`shapely` dependencies.

The runner used the 10 real ENC-derived heading-constrained A*/Yen candidates. Each route contains 45 metric legs and is 2,954.163 m long in this 50 m raster fixture. Three objective preferences were evaluated per route, producing 30 plans.

| Preference | Time weight | Energy-proxy weight | Selected speed scale | Mean ETA | Mean relative energy proxy |
|---|---:|---:|---:|---:|---:|
| Time | 1.0 | 0.0 | 1.0 | 603.7 s | 6,141.9 equivalent-distance m |
| Balanced | 0.7 | 0.3 | 0.8 | 728.8 s | 4,088.0 equivalent-distance m |
| Energy proxy | 0.0 | 1.0 | 0.7 | 822.3 s | 3,179.0 equivalent-distance m |

Across the ten routes, ETA ranges were 595.2–614.9 s (time), 720.7–745.9 s (balanced), and 812.8–849.1 s (energy proxy). Relative energy proxy ranges were 5,973.9–6,293.8 m, 3,978.1–4,159.5 m and 3,067.8–3,227.6 m respectively. The 1,800 s deadline had at least 950.9 s estimated margin in all plans.

All ten candidates produced feasible profiles at all four tested speed scales. Maximum lateral-acceleration proxies were 0.1921, 0.1230 and 0.0941 m/s² for time, balanced and energy preferences; maximum yaw-rate proxies were 0.050, 0.040 and 0.035 rad/s. These are outputs of the configured geometric/kinematic proxy constraints, not independent MMG validation.

The robustness pass rate is carried as a separate diagnostic from the combined 18-condition OFAT campaigns: candidates 1 and 4–10 passed 16/18 conditions (88.9%); candidates 2 and 3 passed 12/18 (66.7%). No candidate passed all 18 conditions. The planner does not fold this diagnostic into the ETA/energy objective.

**Method and limitations:** each route is split into straight metric legs; corner curvature is approximated from course changes and adjacent leg lengths. Local speed caps use configured maximum lateral acceleration 0.25 m/s² and yaw rate 0.05 rad/s, with speed bounds 1.0–5.5 m/s, start speed 3.568 m/s, terminal speed 0, maximum acceleration 0.05 m/s² and deceleration 0.10 m/s². These are provisional planning assumptions, not calibrated target-vessel limits. ETA assumes piecewise constant acceleration between waypoint speeds. The relative energy proxy is integral(v² ds) divided by reference-speed squared, equivalent-distance metres under a constant resistance/efficiency coefficient; it is not fuel, shaft energy or kWh. No current, tide, squat, dynamic UKC or propulsion power curve is included.

Outputs include `speed_plan_summary.csv`, `speed_profile_segments.csv`, `speed_plan_tradeoff.png` and `metadata.json`. See [full speed-planning report](speed_planning_report.md).
## 8. MMG benchmark boundary

The full workflow used KVLCC2_L64 (64 m, 1:5 KVLCC2 benchmark model), not the thesis target ship. It ran straight, 35-degree turning and 10/10 zig-zag trials at 0.25 s and 0.5 s and checked maneuver completion.

The benchmark condition includes a literature-scaled MARIN RPM diagnostic. The upstream preset does not reproduce the MARIN self-propulsion point exactly. The reports distinguish the direct scaled RPM from the upstream preset's equilibrium-rate diagnostic and discuss rudder-area and propeller-curve provenance.

The current result is **real-backend software integration and benchmark execution**, not complete physical validation. Do not rank model accuracy using paired RMSE. Do not use KVLCC2 parameters as target-ship parameters.

Evidence:
- [Full benchmark report](mmg_full_validation_report.md)
- [MARIN comparison and parameter caveats](mmg_marin_reference_validation.md)
- [Reference data and scale conversion](mmg_reference_data.md)
- [Audited upstream patch](upstream_pymaneuvering_patch.md)

## 9. Engineering and environment findings

- The pinned COLAV Simulator 1.0.0 source has a duplicate Hatch wheel inclusion entry. A packaging-only patch under `patches/colav-simulator/` removes the duplicate; upstream algorithm code and the MIT license are unchanged.
- Python 3.11.18 in the GDAL 3.12 container required OpenSSL 3.3 symbols unavailable in that image. The COLAV integration workflow pins Python 3.11.9 and verifies the Python/OpenSSL ABI before installing packages.
- OpenCV's runtime import required `libgthread-2.0.so.0`; the workflow installs `libglib2.0-0t64` alongside the GDAL build/runtime dependencies.
- Optional upstream `rrt_star_lib` emits a warning when absent. The current LOS smoke does not use the RRT* planner.

## 10. Acceptance policy

- A green CI run proves only the checks that actually ran.
- Fake/stub contract tests do not prove upstream runtime compatibility.
- A real-backend benchmark does not prove physical model validity.
- A complete simulator scenario does not prove safe real-vessel operation.
- The dual-direction COLAV smoke proves Simulator/model/controller integration and LOS rudder/yaw response only; it is not a dynamic collision-avoidance benchmark.
- Every result must record source revision, config, random seed, ship/environment state, units, timestamps and output artifacts.
- If a test exposes a method limitation, revise the method and rerun the controlled comparison; do not force the result to fit the original proposal.


## 11. MMG geometry-metric correction and three-campaign consolidation (2026-12-03)

- Verified the latest full real-backend run [46598254923](https://github.com/297947/autonomous-navigation/actions/runs/46598254923), artifact `15462784121`, branch `work/enc-enu-navigation-graph`, commit `bc9403be`. The run completed successfully and contains the 100-, 80- and 90-simulation campaigns.
- Reprocessed the 27 saved trajectory CSVs (398,173 recorded state points) against the original pre-buffered `navigable_water_enu.wkb`. No MMG simulation was executed during this geometry correction; source artifact files remain unchanged.
- Combined result: **270 simulations, 209 feasible, 61 infeasible (77.41%)**. Failure categories: 45 cross-track-limit violations and 16 buffered-safe-water geometry violations.
- Corrected geometry metrics include signed clearance, maximum excursion depth, observed total outside chord length, outside-segment count, estimated outside duration, first violation time and minimum clearance at recorded in-water state points.
- Across all saved trajectories: minimum signed clearance -0.6920 m; maximum outside excursion 0.6920 m; observed outside chord length 8.2051 m; 16 outside chord intervals; estimated outside duration 2.8733 s.
- The legacy unsigned `min_buffer_margin_m` is retained only for traceability. It can be positive on a trajectory that is already outside safe water and must not be used as a safety margin.
- The original geometry already includes the conservative hull-clearance buffer. The new metric code applies no additional hull buffer.
- Pull-request CI now runs the geometry and offline aggregation regression tests without launching the 270-case MMG campaign. Full campaigns require an explicit manual workflow input; the previous successful artifact remains the source evidence for this correction.
- Detailed methodology, condition deduplication, candidate results and limitations: [MMG route-robustness fine-boundary and geometry-metric report](mmg_route_robustness_fine_boundary_report.md).

The 77.41% pooled pass rate remains a descriptive deterministic-OFAT result, not a Monte Carlo estimate, real-vessel success probability or physical-validation claim.


## 12. Archived 270-condition downstream speed planning and Pareto ranking (2026-12-03)

- Downstream workflow [run 47051068216](https://github.com/297947/autonomous-navigation/actions/runs/47051068216), artifact `15693051340`, downloaded the original MMG artifact `15462784121` from source run `46598254923`.
- The workflow reused the original 100 + 80 + 90 = 270 simulations and reprocessed their saved trajectories. It recorded `mmg_simulations_executed: 0`; no vessel model or MMG solver was invoked.
- The 270-condition candidate summary was passed to the deterministic speed planner. It generated 30 plans (ten routes × three preferences), and every row carries robustness and geometry metrics for all 27 campaign-scoped conditions.
- Mean time-priority ETA/energy proxy: 603.739 s / 6,141.896 equivalent-distance m. Balanced: 728.841 s / 4,087.977 m. Energy-proxy priority: 822.264 s / 3,179.031 m.
- All four tested speed scales remained kinematically feasible for all ten candidates. Robustness is retained as a separate diagnostic and is not inserted into the speed planner's ETA/energy objective weights.
- Pareto route rankings were generated independently for time, balanced and energy preferences. Each has two non-dominated layers; front-1 candidate sets are recorded in [the downstream decision report](mmg_270_downstream_decision_report.md).
- No candidate passes all 27 conditions. Candidate 1 has 25/27 passes but two safe-water geometry excursions; candidates 4–10 have no recorded geometry excursions but exceed the 75 m cross-track limit in some conditions; candidates 2/3 have both failure types and 15/27 passes.
- Pareto front membership is not a safety acceptance decision. ETA, energy proxy, robustness pass rate, cross-track error, signed clearance and excursion diagnostics remain separate.

The full downstream workflow is an offline rebuild from the archived artifact. It does not trigger or repeat the 270 real-MMG simulations.


## 13. Focused heading-offset × Kp interaction study (2026-12-03)

- Workflow [run 47052857320](https://github.com/297947/autonomous-navigation/actions/runs/47052857320), artifact `15693317750`, completed **32 new real MMG simulations** for candidates 2 and 3.
- Matrix: four initial heading offsets (-12.5°, -13.5°, -14.0°, -14.5°) × four heading gains (Kp=0.68, 0.69, 0.78, 0.79) × two candidates.
- Exact heading/Kp pairs do not overlap the prior OFAT points: no zero-heading gain cases and no baseline-Kp heading cases were rerun.
- Outcome: 2/32 feasible (6.25%); 24 cross-track-limit failures and 6 buffered-safe-water geometry failures.
- The only passing pair is -12.5° / Kp=0.79 (both candidates pass). At -12.5°, Kp=0.68, 0.69 and 0.78 cause geometry excursions even though cross-track error remains below 75 m.
- At -13.5°, -14.0° and -14.5°, all four tested Kp values exceed the 75 m cross-track limit; increasing Kp within this tested range does not recover feasibility.
- Maximum sampled excursion depth is 0.6689 m; minimum signed clearance is -0.6689 m. Candidates 2 and 3 have identical recorded outcomes in this matrix.
- Candidate 1 was not rerun; its 270-condition OFAT record remains the comparator.
- This is a deterministic KVLCC2_L64 interaction study, not Monte Carlo, target-vessel physical validation or a safety certificate.

Detailed scenario-level evidence: [MMG heading/Kp interaction report](mmg_heading_kp_interaction_report.md).


## 14. Six-run heading/Kp local boundary refinement (2026-12-03)

- Workflow [run 47054912216](https://github.com/297947/autonomous-navigation/actions/runs/47054912216), artifact `15695170797`, completed six new real MMG simulations for candidates 2 and 3.
- Only three explicit, previously untested pairs were run: (-12.5°, Kp=0.785), (-12.75°, Kp=0.79), and (-13.0°, Kp=0.79). The exact pair list was checked against the previous 32-run matrix; zero repeats.
- All six simulations passed and reached the goal. Maximum cross-track error was 74.4835 m; minimum signed clearance was +0.5558 m; outside length, unsafe duration and geometry-failure count were all zero.
- The local Kp transition at -12.5° is bracketed between 0.78 (geometry failure) and 0.785 (pass). At Kp=0.79, the heading transition is bracketed between -13.0° (pass) and -13.5° (cross-track failure).
- These six runs are separate follow-up evidence. The original 270-case OFAT pass rate remains 209/270 and was not changed.

Detailed results: [MMG heading/Kp boundary refinement report](mmg_heading_kp_boundary_refinement_report.md).


## 15. Pareto 之外的硬性航线验收门槛 (2026-12-03)

- Route ranker now emits `hard_gate_accepted` and `hard_gate_failure_reasons` separately from Pareto front membership.
- Three gates are evaluated independently: all 27 recorded conditions feasible; maximum cross-track error <=75 m; zero sampled excursion outside the pre-buffered safe-water geometry.
- Current 270-case evidence yields **zero accepted candidates**. Candidate 1 fails all-condition feasibility and the no-excursion gate; candidates 2/3 fail all three gates; candidates 4–10 fail all-condition feasibility and the cross-track gate.
- A non-dominated Pareto candidate must not be treated as accepted for route selection. The downstream Pareto outputs are being rebuilt from the archived 270-case artifact to include the new hard-gate fields; no MMG simulation is required.


## 16. Hard-gate Pareto output verification (2026-12-03)

- Offline rebuild [run 47056554596](https://github.com/297947/autonomous-navigation/actions/runs/47056554596), artifact `15695083091`, regenerated the 30 speed plans and time/balanced/energy Pareto outputs with explicit hard-gate fields.
- The workflow reused the archived 270-case artifact and recorded `mmg_simulations_executed: 0`.
- Each of the three ranking CSVs contains ten candidates and `hard_gate_accepted` / `hard_gate_failure_reasons`. Each metadata file reports `hard_gate_accepted_candidate_ids: []`.
- Candidate 1 fails all-condition feasibility and the no-excursion gate; candidates 2/3 fail all three gates; candidates 4–10 fail all-condition feasibility and cross-track.
- No candidate currently passes the hard route-acceptance policy. Pareto ranking remains comparative and does not authorize route selection.


## 17. Candidate 13 route geometry optimization and common-matrix acceptance (2026-12-04)

- Three new ENC routes (IDs 11–13) were generated from the archived pre-buffered safe-water WKB using turn penalties and clearance-risk penalties. All three passed their nominal MMG screen; candidate 13 had the lowest nominal cross-track error (33.644 m) and largest route-boundary clearance (229.679 m).
- Candidate 13 was validated against the 26 unique run configurations represented by the original three OFAT campaigns: 26/26 feasible, maximum cross-track 48.749 m, minimum signed clearance +206.627 m, zero sampled water excursions.
- One exact candidate-13 nominal MMG run was repeated between the initial nominal screen and the refinement campaign. The CSV results were verified identical; the duplicate is disclosed and is not treated as independent evidence. One duplicate fine nominal from the original 270-case design was skipped.
- Offline common-matrix workflow [run 47261114903](https://github.com/297947/autonomous-navigation/actions/runs/47261114903), artifact `15806775703`, merged candidate 13 with original candidates 1–10 over the same 26 unique configurations, generated 33 speed plans and three Pareto rankings, and executed zero MMG simulations.
- Candidate 13 is the only one of eleven routes that passes all hard gates: all 26 configurations feasible, cross-track <=75 m, and no sampled buffered-safe-water excursion. It is priority order 1 in all three preference rankings.
- The conclusion is limited to deterministic KVLCC2_L64 benchmark evidence on the static ENC fixture; it is not target-vessel physical validation or an operational safety certificate.

Detailed report: [candidate 13 common-matrix comparison](mmg_route13_common_matrix_comparison_report.md).


## 5. Target-vessel MMG intake status (2026-12-07)

The repository handover identifies a parameterized typical thousand-ton-class research vessel but contains no exact vessel identity or primary target-vessel parameter/trial sources. The target template remains null-valued. The new parameter/provenance preflight is a data-quality gate only; it does not estimate coefficients or run MMG. KVLCC2 benchmark evidence remains separate from target-vessel physical validation.


## 6. Target-vessel parameter and trial-data intake (2026-12-07)

The target remains identified only as a parameterized typical thousand-ton-class ship. No exact vessel identity, primary particulars, propulsion/rudder drawings, target MMG derivative set or trial dataset is present in the repository.

The target configuration remains null-valued. The parameter preflight never certifies physical validity from metadata alone. The new normalized maneuvering-trial CSV/JSON-manifest validator checks data structure, units, finite values, monotonic time, channel provenance and file hash; it does not identify MMG coefficients or validate model predictions. See docs/mmg_trial_data_schema.md and docs/target_vessel_parameter_identification_protocol.md.


## 7. Public reference-vessel audit (2026-12-08)

Nawigator XXI N7 is recorded as a literature-only full-scale deep-water MMG reference. It is not the target cargo vessel. Its N7 paper (Kulbiej 2021) reports 16 tuned hull derivatives and turning/modified-zig-zag comparisons, but the source audit identifies unresolved Lpp and P/D conflicts, a missing negative-branch C2 wake value, an xP value requiring derivation from an independent propeller arrangement source, and no downloadable full manoeuvring time-history file. The source ledger is not executable and is not copied into configs/ship_parameters.yaml.

For inland/shallow-water context, the Rhine bulk carrier study is retained as a separate reference: 2,478.451 t, single-screw/twin-rudder ducted propeller, full-scale trials and RANS-based captive-model coefficients, but an extended Abkowitz four-quadrant model rather than standard MMG. The 650 DWT VIWA sea-cum-river entry is geometry-only and has no reported displacement volume or MMG trials. See docs/nawigator_xxi_n7_reference_audit.md.


## 8. Provisional target geometry and MMG identification pipeline (2026-12-09)

The project now has a reproducible 1,000 t displacement design-geometry envelope. The working geometry candidate uses the JICA/VIWA 650 DWT standard sea-river dimensions as a shape anchor (reported length 51.50 m, B=9.0 m, T=3.0 m), an explicitly assumed Lpp/length ratio of 0.94, and the project target displacement mass of 1,000 t. This yields Lpp=48.41 m, displacement volume 975.61 m³ at the provisional 1,025 kg/m³ density assumption, and derived Cb=0.7464. It is an engineering design scenario, not an identified vessel. The VIWA 1,000 DWT dimensions are retained as a negative control because they imply Cb≈0.395 if forced to represent only 1,000 t displacement.

A three-branch propulsion/steering architecture matrix is now recorded: single-screw/single-rudder, single-screw/twin-rudder and twin-screw/twin-rudder. No architecture is selected. An architecture-neutral body-wrench aggregator supports actuator layouts and differential-thrust yaw moments; propeller/rudder inflow and interaction physics remain to be implemented per confirmed layout.

A generic least-squares MMG hull-derivative identification core now supports separate v-prime and beta polynomial bases. It reports rank, condition number, residual error, standard errors and excitation coverage, and fails closed when excitation is insufficient. Deterministic synthetic tests recover known coefficients in both bases. The estimator requires force-separated nondimensional hull-force samples; it does not identify coefficients from raw GNSS/IMU time histories by itself.

New implementation:
- scripts/build_target_vessel_design_envelope.py
- data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml
- data/reference_vessels/target_cargo_1000t_design_basis/propulsion_architecture_matrix.yaml
- src/shipnav/ship_model/propulsion_layout.py
- src/shipnav/ship_model/mmg_hull_identification.py
- scripts/identify_mmg_hull_derivatives.py
- docs/mmg_hull_derivative_identification.md

The target ShipMMG template remains null-valued. No N7 or M1102 hydrodynamic derivatives have been copied into the target configuration. The new design basis enables empirical-prior and sensitivity studies while keeping physical identification blocked on target-vessel force/trial data.


## 9. Public empirical MMG prior (2026-12-09)

A 20-case public S1-S20 subset has been transcribed from Table 1 in Guzelbulut (2025), adapted from the Yoshimura et al. empirical MMG database work. The underlying source is described as 32 hydrodynamic behaviours from 30 ships; the selected subset excludes fishing vessels, ferries, trimmed cases and twin-propeller ships.

The target working geometry feature vector (L/B≈5.379, B/d=3.0, Cb≈0.7464) lies within the public sample bounds. A geometry-weighted empirical-prior estimator has been implemented with leave-one-out neighbour-count selection and weighted coefficient dispersion.

The table's three added-mass-combined coefficients are preserved explicitly and are not treated as raw derivatives. The prior applies only to the single-propeller/single-rudder deep-water branch. It does not resolve propulsion architecture or shallow-water hydrodynamics.

See:
- data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv
- docs/mmg_empirical_prior_method.md
- src/shipnav/ship_model/mmg_empirical_prior.py
- scripts/estimate_target_mmg_empirical_prior.py

Target parameter configuration remains null-valued; empirical priors are not target physical identification.


## 10. Combined hull-derivative and added-mass prior package (2026-12-09)

The target design workflow now builds one reproducible combined prior package from:
- the public Yoshimura S1-S20 effective hull-derivative subset;
- Motora Part 1/2/3 added-mass and added-yaw-inertia chart readings;
- a separate N7/M1102 cross-reference bracket for rigid-body yaw radius of gyration;
- an explicit x_G/Lpp sensitivity interval.

The current target prior gives m'=0.27753, m_x'=0.01388 (0.01110–0.01665), m_y'=0.22203 (0.19427–0.24978), and J_z'=0.00950 (0.00802–0.01110). These are chart-derived priors, not target measurements.

The package reconstructs the three added-mass-combined Yoshimura terms in the original source basis first, then transforms the raw derivatives to project ENU. The transformed effective surge coupling is named X_beta_r_plus_m_y, not the source X_beta_r_minus_m_y. Tests enforce this distinction.

The combined report is generated by `scripts/build_target_mmg_prior_package.py` and uploaded as a CI artifact. The target ShipMMG configuration remains unchanged and null-valued. The prior is conditional on a single-propeller/single-rudder deep-water architecture and does not include resistance, propeller curves, actuator geometry or shallow-water corrections.


## 11. Propeller force layer (2026-12-09)

A generic open-water propeller module is now implemented. It evaluates supplied (K_T(J))/(K_Q(J)) polynomial curves, calculates thrust, torque and shaft power, applies thrust deduction, and aggregates off-centre propeller thrust into a body wrench. Multiple propellers can have independent shaft rates, so differential-thrust yaw is supported.

The CP401 curve from the public M1102 thesis Appendix 1 is used as a test fixture to validate the polynomial calculation. It is not assigned to the target vessel. The module rejects advance-ratio extrapolation and missing per-propeller curves.

New files:
- src/shipnav/ship_model/propeller_open_water.py
- tests/test_propeller_open_water.py
- docs/propeller_open_water_model.md

Target propeller count, series, diameter and CPP/FPP operating map remain unresolved. Propeller-propeller interaction, target wake, shallow-water inflow and the rudder-force layer are still required before an executable target propulsion model can be claimed.


## 10. Published MMG regression cross-check and implied propeller wake (2026-12-10)

A direct Yoshimura 2025 formula implementation is now available alongside the S1-S20 geometry-weighted prior. It calculates the even-keel linear hull derivatives and merchant-ship interaction terms, applies the source-to-project ENU sign conversion, and compares the outputs without blending them. The older 2011 Yoshimura-Masumoto interaction regressions are retained as a separate historical reference.

The main 2025 formula-vs-kNN differences are:
- (Y'_{\beta}): about 22.3%;
- (Y'_r-m'_x): about 4.65%;
- (N'_{\beta}): about 0.45%;
- (N'_r): about 6.93%;
- (1-t_R): about 4.66%;
- (a_H): about 9.02%;
- (x'_H): about 3.87%;
- (k_x): about 4.37%.

The formula and S1-S20 prior are related to the same Yoshimura captive-test database; this is a consistency check, not independent validation. The (Y'_{\beta}) difference is retained as a model-form sensitivity branch.

The 2025 epsilon relation is also inverted to derive an implied propeller nominal wake prior. The weighted-mean epsilon gives (w_{P0}\approx0.4425). The joint 1,000-draw ensemble now includes a distribution for (w_{P0}), (1-w_P) and (1-w_R). These are prior scenarios, not target-vessel measurements. The wake drift coefficients C1/C2 remain unknown.

New files:
- src/shipnav/ship_model/mmg_yoshimura_regression.py
- scripts/compare_yoshimura_formula_vs_knn.py
- docs/mmg_published_formula_crosscheck.md
- data/reference_vessels/target_cargo_1000t_design_basis/published_formula_crosscheck.yaml

The target configuration remains unpopulated. The next physical data bottleneck is now concentrated in the target propeller curve/operating point, thrust deduction, rudder geometry/actuator and wake-drift coefficients, plus calm-water resistance.


## 10. Target propeller open-water envelope (2026-12-10)

The target propulsion workstream now has a public Wageningen B-series open-water model:
- 39-term K_T and 47-term K_Q polynomials transcribed from the public MSS `WageningData.txt`, based on Oosterveld & van Oossanen (1975), Re=2×10^6.
- exact cubic-in-J coefficients are generated for fixed Z, EAR and P/D; no curve fitting is used.
- ITTC-1978 section-drag full-scale correction is implemented and checked against the Holtrop–Mennen worked example.
- the Dp/d prior from the eight nearest S1-S20 cases gives a central diameter of about 1.456 m and a neighbour range of about 1.236–1.581 m for the 3.0 m draft working geometry.
- a 45-case sensitivity grid spans Z=4/5/6, EAR=0.55/0.70/0.85 and P/D=0.7/0.9/1.0/1.1/1.3.

The correction is not assumed to increase K_T and decrease K_Q for every candidate: at the small central diameter and 30 μm roughness assumption, some candidates have a negative correction. The implementation preserves the sign from the published formula rather than forcing a desired sign.

New implementation:
- data/empirical_priors/wageningen_b_series_re2e6.csv
- src/shipnav/ship_model/wageningen_b_series.py
- scripts/build_target_propeller_open_water_envelope.py
- docs/target_propeller_open_water_design_envelope.md

The B-series grid is a fixed-pitch preliminary design family. It does not confirm the target shaft arrangement, CPP operation, engine map, RPM, aperture clearance, cavitation margin or propeller-hull interaction. No curve has been inserted into the target ShipMMG configuration. The target propulsion architecture remains unresolved.


## 11. Target deep-water resistance envelope (2026-12-10)

The first target resistance model is now implemented using Holtrop–Mennen 1984. The provisional 1,000 t displacement geometry (Lpp=48.41 m, B=9.0 m, T=3.0 m, Cb=0.7464) lies inside the typical empirical domain for all 108 hull-form scenarios.

The scenario grid varies C_M (0.96/0.98/0.99), C_WP (0.85/0.90/0.95), LCB (-2/0/+2% LWL), stern shape (normal/U-shaped) and bulb area (0/4 m²). It produces dimensional resistance components, total resistance, effective power and MMG R0-prime curves over 2–6 m/s.

The R0-prime conversion is:
R0' = RT / (0.5 * rho * Lpp * draft * U^2).

The 1984 form factor is cross-checked against the published Holtrop worked example (1+k1≈1.185; LR≈81.385 m). Tests also verify friction/appendage components and fail-closed Cp domain checks.

New implementation:
- src/shipnav/ship_model/holtrop_mennen_1984.py
- scripts/build_target_holtrop_resistance_envelope.py
- tests/test_holtrop_mennen_1984.py
- docs/target_resistance_envelope_method.md

This remains a preliminary calm-water deep-water resistance prior. Appendage and transom drag are excluded because target drawings are unavailable; bulb area and hull-form coefficients are sensitivity assumptions. No shallow-water/bank correction or target-specific towing/CFD/sea-trial validation is included.


## 10. JICA operating references and DWT-feasibility gate (2026-12-10)

A deeper extraction of JICA Chapter 19 Tables 19.1.6 and 19.1.7 has added speed and installed-power data for near-1,000 DWT sea/sea-river vessels.

Key references:
- MINH TUAN 02, later publicly identified as TRUNG NGHIA 02 (IMO 8954178), general cargo ship built 1998: 1,002 DWT, 53.75 × 8.59 m, draft 3.80 m, 9.2 kn, 408 CV (about 300.08 kW).
- Ninh Binh Port sea-river 1,000 DWT example: 73.7 × 10.8 m, draft 3.0 m, 16.7 km/h (about 9.02 kn), two engines at 225 CV each (about 330.97 kW total).
- QUOC VIET 09, 993 DWT: 8.8 kn, 428 CV (about 314.79 kW).
- QUANG VINH 07, 1,046 DWT: 10.0 kn, 408 CV (about 300.08 kW).

The selected operating-reference points suggest a preliminary comparison span of 8.8–10.0 kn and about 300–331 kW installed power. This is not a target-vessel speed/power requirement and does not identify propeller count: JICA's 2 × 225 CV entry establishes two engines only, not two shafts or two propellers.

A DWT feasibility check has also been added to the geometry-envelope builder. It explicitly flags any source vessel with DWT at or above the 1,000 t target displacement as physically incompatible with being the same 1,000 t displacement vessel. Consequently:
- VIWA 650 DWT geometry remains a physically possible working shape anchor for a 1,000 t displacement design (not a confirmed real vessel/loading condition);
- MINH TUAN 02 / TRUNG NGHIA 02 remains a named geometry and operating reference, but cannot be the 1,000 t displacement target because its DWT is 1,002 t;
- the VIWA 1,000 DWT standard dimensions remain a negative control.

The 45-candidate B-series propeller envelope count is also corrected in its documentation. No propeller, shaft count or steering arrangement is selected.


## 12. Conditional single-screw propeller powering loop (2026-12-10)

A generic operating-point solver now couples the 108-case Holtrop resistance envelope to the 45-case full-scale-corrected Wageningen B-series curves. It solves the thrust balance for advance ratio J, then derives shaft rate, torque, open-water power, delivered power and shaft power.

The solver also reports hull/open-water efficiencies and a power-balance residual. It fails closed when the required thrust does not intersect the positive-KT/positive-KQ region of a candidate curve.

The target powering envelope combines:
- 3 representative resistance scenarios (low/median/high from the Holtrop hull-form sweep);
- 45 B-series propeller geometries;
- 3 Yoshimura-prior wake fractions (0.173/0.443/0.599);
- 3 thrust-deduction scenarios (0.112/0.192/0.270);
- 9 speeds (2–6 m/s).

The original 9-point speed grid has been extended with four JICA-observed near-1,000 DWT speeds (8.8, 9.02, 9.2 and 10.0 kn), giving 13 speeds, 1,215 candidate points per speed and 15,795 total conditional operating cases. Shaft power is compared with both the VIWA 2×135–2×225 CV class bracket and the selected 408–450 CV near-1,000 DWT operating-reference band. Neither is a confirmed target engine rating.

New implementation:
- src/shipnav/ship_model/propeller_powering.py
- scripts/build_target_propeller_powering_envelope.py
- tests/test_propeller_powering.py
- tests/test_target_propeller_powering_envelope.py
- docs/target_propeller_powering_envelope.md

The solver is a conditional single-propeller/fixed-pitch powering study. It does not select the target shaft count, CPP/fixed-pitch arrangement, engine/gearbox map or final propeller. Cavitation, aperture clearance and shallow-water corrections remain outstanding.


## 10. Paired Y-beta model-form sensitivity (2026-12-10)

The conditional single-screw/single-rudder target MMG simulator now runs paired 12-sample ensembles with either:
- geometry-conditioned S1-S20 kNN Y-beta values; or
- the published Yoshimura 2025 merchant even-keel Y-beta formula.

The same random seed and all non-Y-beta inputs are held fixed. CI verifies the paired inputs and produces a per-sample comparison. In the first run, the 2025 formula branch changes median tactical diameter by about +2.0% and peak yaw rate by less than 1%, but changes the 10/10 second overshoot by about -11.1%. This makes zig-zag overshoot particularly important for target-specific validation.

Result summary:
- `results/target_cargo_1000t_ybeta_model_form_summary.json`
- `scripts/compare_target_mmg_ybeta_branches.py`
- `docs/target_conditional_mmg_sensitivity.md`

This remains a conditional engineering model-form study, not target-vessel physical validation. The propulsion architecture, hull coefficients, resistance and appendage geometry are still not confirmed from a named target vessel.


## 11. Target shallow-water resistance sensitivity (2026-12-10)

A first shallow-water resistance-only layer has been implemented from the Millward correction reproduced in Zhang et al. (2025), Eq. (6):
`Dk = 0.644 * (H/T)^(-1.72)`, with `Delta R = R_friction * Dk`.

The code is restricted to the source validation interval H/T=1.2–19.3 and produces separate freshwater (1,000 kg/m³) and seawater (1,025 kg/m³) scenarios for the provisional 3.0 m draft. It updates the MMG R0'(U) resistance curve but does not alter manoeuvring derivatives, added masses, propeller/rudder interactions, squat or bank forces.

The source study is a TPTR pusher-barge convoy, so its hydrodynamic coefficients are not transferred to the target single-screw cargo candidate. Only the resistance correction is used as a first-order sensitivity prior.

See:
- `docs/target_shallow_water_resistance.md`
- `src/shipnav/ship_model/mmg_shallow_water.py`
- `scripts/build_target_shallow_water_resistance_envelope.py`


## 10. Freshwater/coastal loading-condition consistency correction (2026-12-10)

The shallow-water resistance envelope now treats inland freshwater and coastal seawater as two hydrostatic loading conditions for the same 1,000 t displacement mass, rather than changing density while incorrectly holding both draft and displacement volume fixed.

With hull-form Cb, Lpp and breadth held constant:
- seawater at 1,025 kg/m³: volume 975.61 m³, draft 3.000 m;
- freshwater at 1,000 kg/m³: volume 1,000.00 m³, draft 3.075 m.

The Holtrop median resistance scenario is now selected separately for each density-adjusted geometry. H/T and water depth are then calculated using the corresponding draft. At H/T=1.2, freshwater H=3.690 m and UKC=0.615 m; seawater H=3.600 m and UKC=0.600 m.

The corrected workflow and regression tests pass in GitHub Actions. This is a static hydrostatic correction; dynamic squat, sinkage, trim, bank forces and depth-dependent manoeuvring derivatives are not yet modelled.


## 10. Shallow-water resistance is now coupled into conditional MMG (2026-12-10)

Previously the Millward shallow-water correction was only used to produce a separate resistance envelope. The conditional MMG model still used the deep-water resistance curve. This has now been corrected.

The conditional MMG runner accepts `--h-over-t`. It builds the shallow-water (R'_0(U)) curve using the published increment `Delta R = R_F * 0.644 * (H/T)^(-1.72)`, where (R_F) is Holtrop-Mennen frictional resistance. The corrected resistance is used in the MMG surge force and the propeller operating point is re-solved to hold 4.5 m/s nominal speed.

A paired sweep runner uses identical prior samples at H/T = 19.3, 4.0, 3.0, 2.0, 1.5 and 1.2, and reports manoeuvring metrics, completion rates, shaft RPM and shaft power. The comparison rejects mismatched sample IDs/source cases.

Implementation:
- `scripts/run_target_conditional_mmg_sensitivity.py`
- `scripts/run_target_shallow_water_mmg_sweep.py`
- `docs/target_shallow_water_mmg_coupling.md`
- `.github/workflows/target-shallow-water-mmg-sweep.yml`

This is a resistance-only shallow-water correction. Hull sway/yaw derivatives, added masses, propeller/rudder interactions, bank forces and squat remain deep-water or unmodelled. The source validation is a TPTR pusher-barge, not the provisional cargo target. The result must be described as conditional engineering sensitivity, not physical validation.
