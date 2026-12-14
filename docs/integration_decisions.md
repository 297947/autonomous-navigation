# Integration decisions

## Core architecture

The main project is Python 3.11. The canonical project frame is ENU: x=East, y=North, heading counter-clockwise from East; velocities are m/s, angles rad, time seconds. COLAV Simulator and pymaneuvering use NE ordering with clockwise heading and starboard-positive sway/yaw. Convert only at adapter boundaries.

## MMG backends

ShipMMG and pymaneuvering are alternatives, not two models to run simultaneously as the production plant.

- `ShipMMGAdapter` uses the upstream batch ODE API `simulate_mmg_3dof` for a short constant-control interval. It does not expose the pymaneuvering wind/current interface; the adapter rejects environmental forcing rather than silently ignoring it.
- `PymaneuveringAdapter` uses the upstream v2.0.1 `Vessel.pstep` API and supports current, wind, and water-depth inputs. Directions supplied to `PymaneuveringEnvironment.from_enu()` are converted to the upstream global NE angular convention.
- The pymaneuvering `KVLCC2_L64` preset is a 64 m, 1:5 scale model of a 320 m KVLCC2. `KVLCC2_FULL` is the 320 m benchmark. Neither is the thesis target ship. Use them only for software/benchmark checks; use `from_custom_mmg_vessel()` or calibrated parameters from the target vessel for thesis experiments.

## COLAV Simulator bridge

The upstream `Ship` class requires a model, controller, and planner with matching dimensions. Its `IController` returns three inputs by default, while a single-rudder/single-propeller MMG model has two controls. Therefore the project provides a dedicated `PymaneuveringColavController` returning `[rudder_angle, propeller_rps]`, paired with `PymaneuveringColavModel` returning matching two-input bounds. `ColavShipModelParams` must be explicitly supplied with vessel geometry, speed limits, and turn-rate limits before creating the actual `IModel` subclass. Do not inherit generic limits from a benchmark vessel.

The project planner bridge implements the `ICOLAV` method shape and converts planner ENU `ShipState` outputs back to COLAV NE reference arrays (9 x N). COLAV wind/current `DisturbanceData` is converted to ENU `EnvironmentState` for the project planner, while the MMG model adapter passes global NE directions directly to pymaneuvering.

Real upstream integration evidence: [run 45796524070](https://github.com/297947/autonomous-navigation/actions/runs/45796524070), artifact `15105376533`. Two 40 s, 0.5 s-step head-on ENC scenarios completed with 80 state records per ship each. Initial headings of 60° and 30° against the 45° nominal route produced the expected negative and positive rudder/yaw/heading responses. This verifies the real Simulator/model/controller bridge and LOS reference tracking only; it is not dynamic collision avoidance, COLREGs or MPC validation.

## ENC and geospatial integration decisions (2026-12-01)

- Reuse the pinned [seacharts](https://github.com/trymte/seacharts) 2.2.0 revision `97cf289fcb0e891c53e6507ecee9827ff3b7acb1` (MIT). It already parses the relevant FileGDB layers and exposes land, shore and depth-binned seabed geometries. Do not implement another FileGDB parser.
- The initial chart fixture is `More_og_Romsdal_utm33.gdb` from the pinned COLAV Simulator submodule. Its source is Kartverket's `Sjøkart - Dybdedata` dataset in Geonorge metadata record `2751aacf-5472-4850-a208-3532a51c529a`, licensed CC BY 4.0. Attribute Kartverket and link the license. The dataset is a source for nautical products, not itself a navigation product; use it only for research simulation.
- The pinned seacharts parser writes shapefile geometry with EPSG:25833. The current adapter therefore explicitly validates UTM zone 33 / ETRS89 UTM 33N (EPSG:25833) and rejects unverified CRS variants.
- Convert source projected coordinates through WGS84 geodetic coordinates and ECEF into a local ENU tangent frame. Do not treat UTM easting/northing offsets as exact true ENU, and never pass longitude/latitude directly to NetworkX.
- Build safe water from the smallest upstream seabed depth bin greater than or equal to draft + under-keel clearance. Treat missing/unsurveyed and shallower regions as blocked. This is a chart-depth-area baseline, not a tide-aware bathymetric model.
- Apply a conservative circular ship-footprint clearance `0.5 * hypot(Lpp, B) + safety_margin` to the complement of safe water, then rasterize only cells fully covered by the resulting navigable geometry. The KVLCC2_L64 dimensions are a software/benchmark fixture only, not the thesis target-ship dimensions.
- The occupancy grid marks a cell free only if the complete cell polygon is covered by the buffered navigable geometry. Grid rows increase North from the lower-left ENU origin; diagonal graph edges are disabled when either orthogonal corner cell is blocked.
- Endpoint snapping is not allowed to silently bridge unsafe water: the original start/goal points and their connectors to the selected cell centres must also be covered by navigable geometry.
- The heading-expanded A* uses an admissible metric heuristic: Euclidean distance multiplied by the minimum graph-edge cost-per-metre ratio. Yen candidates are filtered for repeated spatial graph nodes because a path simple in the expanded heading-state graph can still revisit a base node.
- The real integration run [46568875038](https://github.com/297947/autonomous-navigation/actions/runs/46568875038), artifact `15449581018`, loaded the actual FileGDB through the project adapter and generated 10 distinct spatially loopless routes. The 50 m grid had 6,562 free cells and 50,432 directed edges; pairwise edge overlap was 0.000–0.844 (mean 0.306).
- The pinned seacharts API exposes seabed, land and shore layers, but no validated restricted-area layer. Do not infer restricted areas from land/shore geometry; add them only when an authoritative, licensed source layer is available.
- The occupancy grid and NetworkX graph are deterministic planning inputs. Heading bins and A*/Yen costs do not establish continuous MMG maneuverability. The first KVLCC2_L64 static-chart route-following screen is complete (10/10 candidates passed under one fixed condition), but later stages still require target-vessel calibration, multi-condition robustness checks and dynamic target/environment constraints.
## Continuous MMG route-following screen decisions (2026-12-01)

- Use the existing `PymaneuveringAdapter.step()` wrapper around the pinned pymaneuvering 2.0.1 `Vessel.pstep()` API so the screen exercises the real upstream MMG integrator, not a fake backend or a discrete graph cost.
- Use `PymaneuveringColavController` as a deterministic baseline heading/speed controller. ENU states and rudder signs are converted to the upstream NE/starboard/clockwise convention only at the adapter boundary.
- Use a polyline look-ahead target with 150 m look-ahead, 0.5 s integration step and 3.568 m/s initial speed for the first KVLCC2_L64 software benchmark run. A 5.14296°/s command slew limiter approximates the configured rudder-rate cap; it is not an identified physical rudder actuator model.
- The screen checks rudder angle (35°), rudder rate (5.14296°/s), yaw rate (0.05 rad/s), speed (1.0–5.5 m/s), cross-track error (75 m), goal arrival (75 m radius) and exact coverage of every simulated centreline step by the ENC-derived buffered navigable geometry.
- Reuse the exact `navigable_water_enu.wkb` output from the ENC pipeline rather than reconstructing or approximating the safe-water polygon in the MMG runner. This keeps the chart mask and trajectory validator on the same local ENU geometry.
- Real run [46572191483](https://github.com/297947/autonomous-navigation/actions/runs/46572191483), artifact `15450528963`, completed all 10 candidate simulations. All 10 reached the goal and remained within the configured hard limits. Run times were 867.0–948.5 s; maximum cross-track 40.4–62.2 m; maximum yaw rate 0.0201–0.0257 rad/s.
- Candidates 2 and 3 had the smallest residual distance to the already-buffered navigable-water boundary (2.38 m). Candidates 5 and 6 briefly reached the 35° rudder limit. Preserve these diagnostics for subsequent robustness tests instead of ranking solely by route length.
- This is a single-condition static-chart route-following screen for the KVLCC2_L64 1:5 benchmark model. It does not include moving targets, COLREGs, wind/current, tide, squat, dynamic UKC, propeller actuator dynamics, an identified rudder actuator model or thesis target-ship calibration. Passing it is not a physical validation or real-vessel safety certificate.
## MMG route-following robustness decisions (2026-12-01)

- Use a one-factor-at-a-time matrix rather than a Cartesian product: speed 2.8/3.568/4.2 m/s; initial-heading offsets -15/-10/0/+10/+15°; controller profiles baseline (Kp=0.8, Kd=1.5), low heading gain (0.6, 1.5), high heading gain (1.0, 1.5) and higher yaw damping (0.8, 2.0). This yields 10 unique scenarios and 100 candidate simulations.
- Keep the static ENC, candidate paths, KVLCC2_L64 model, 0.5 s step, 150 m look-ahead, 75 m arrival radius and hard constraints fixed between one-factor cases. Do not describe these deterministic cases as Monte Carlo or sea-state robustness.
- Real run [46576434915](https://github.com/297947/autonomous-navigation/actions/runs/46576434915), artifact `15452123926`: 88/100 simulations passed. The -15° heading case passed 1/10 due to cross-track >75 m; the Kp=0.6 case passed 7/10 because candidates 1–3 left buffered safe water. All speed cases, -10°/+10°/+15° heading cases, Kp=1.0 and Kd=2.0 passed 10/10.
- No candidate passed all ten conditions: candidates 1 and 4–10 passed 9/10; candidates 2 and 3 passed 8/10. Preserve failure reasons and per-candidate pass rates; do not rank the candidates solely by the 88% aggregate.
- `min_buffer_margin_m` is an unsigned point-to-boundary distance. It is not a signed clearance metric for segments that cross outside the polygon. Per-step `outside_segment_length_m` records the outside portion of each sampled segment; route-level `unsafe_segment_length_m` accumulates outside lengths up to termination.
- The first boundary refinement used a 1,500 s cap. -12.5° passed 10/10, whereas -15° passed 1/10. Kp=0.65/0.70/0.75 passed 7/10, 8/10 and 8/10. Candidate 1 brackets its Kp transition between 0.65 and 0.70; candidates 2/3 between 0.75 and 0.8. The heading transition for candidates 2–10 is between -12.5° and -15°.
- The 2.8 m/s main-sweep case reached the goal in up to 1,193 s against a 1,200 s cap; keep the 1,500 s cap for future boundary studies. Next, refine route-specific thresholds, test selected combined-factor cases and compare candidates using per-condition pass rates rather than graph cost alone.
- This remains a single benchmark hull and static-chart controller sensitivity study. No target-ship calibration, moving traffic, COLREGs, wind/current, tide, squat, dynamic UKC or identified actuator dynamics are included.
## MMG robustness boundary refinement evidence (2026-12-01)

- Follow-up run [46579017290](https://github.com/297947/autonomous-navigation/actions/runs/46579017290), artifact `15453564394`, executed eight conditions × ten routes = 80 real `pstep` simulations; 64 passed.
- Initial-heading offsets -5°, -7.5° and -12.5° passed 10/10; -15° passed 1/10. For candidates 2–10 the cross-track transition is bracketed between -12.5° (max 73.724 m) and -15° (76.369 m); candidate 1 passed -15°.
- Kp=0.65/0.70/0.75 passed 7/10, 8/10 and 8/10. Candidate 1 fails at 0.65 but passes at 0.70; candidates 2/3 fail through 0.75 but pass at baseline 0.8. Candidates 4–10 pass all tested gains.
- No candidate passed all eight refinement conditions. Candidates 1 and 4–10 passed 7/8; candidates 2/3 passed 4/8. This is a route-specific tracking/geometry boundary, not a single global controller threshold.
- Keep the experiment labeled deterministic OFAT benchmark sensitivity. No stochastic sea-state robustness, combined-factor validation or target-vessel physical validation is implied.

## ENC candidate segment speed-planning decisions (2026-12-01)

- Keep the first speed planner deterministic and dependency-light; do not add NSGA-II before the baseline trade-off is understood.
- Segment the actual ENU route polyline into metric legs. At each interior waypoint, approximate curvature as absolute course change divided by half the sum of adjacent leg lengths, floored by a 25 m minimum turn length. This is a discrete geometric proxy, not a continuous hull/trajectory curvature model.
- Use provisional planning limits: speed 1.0–5.5 m/s; start speed 3.568 m/s; terminal speed 0; acceleration 0.05 m/s²; deceleration 0.10 m/s²; lateral acceleration 0.25 m/s²; yaw rate 0.05 rad/s. These values are explicit benchmark assumptions and are not calibrated target-vessel limits.
- Enforce turn caps first, then use forward acceleration and backward deceleration passes. Reject infeasible speed profiles before applying objective preferences.
- Search deterministic speed scales 1.0/0.9/0.8/0.7. Use objective weights time=(1,0), balanced=(0.7,0.3), energy=(0,1), normalized by each route's best feasible ETA and energy proxy. The 70/30 balanced preference is a declared policy choice, not a learned or physically optimal weight.
- Estimate ETA using piecewise constant acceleration between waypoint speeds. This is a kinematic planning estimate, not an MMG simulation or schedule guarantee.
- Use relative energy proxy integral(v² ds) / v_ref², equivalent-distance metres under a constant resistance/efficiency coefficient. Do not report kWh, shaft power or fuel consumption until vessel resistance, propeller and efficiency data are available.
- Carry the 18-condition OFAT robustness pass rate separately from ETA/energy objectives. Do not fold route robustness into a weighted scalar score without an explicit decision study.
- Real run [46587332840](https://github.com/297947/autonomous-navigation/actions/runs/46587332840), artifact `15457976446`: 30 plans across ten ENC routes and three preferences; mean ETA 603.7/728.8/822.3 s and mean energy proxy 6,141.9/4,088.0/3,179.0 equivalent-distance metres for time/balanced/energy preferences.
- No current/ground-speed coupling, tide, squat, dynamic UKC, propulsion power curve or target-vessel calibration is included. Preserve these as explicit P4 follow-up tasks.
## Other projects

- CORALL is kept as an independent benchmark because it has its own simulation loop and LLM decision interface. The copied risk-score adaptation is MIT-attributed in `docs/THIRD_PARTY_NOTICES.md`. Its upstream thresholds are expressed in nautical miles and hours; the project adapter explicitly converts SI inputs. The upstream simulation loop passes its internally computed values without those conversions, so the adapter is a unit-normalized variant, not byte-for-byte reproduction.
- MPAPF is MATLAB code with Optimization Toolbox and Global Optimization Toolbox requirements; it remains a sidecar.
- RLMPC directly implements COLAV's `ICOLAV`, but needs Acados and additional pinned dependencies. Keep it in its own environment; it is an anti-grounding/trajectory-tracking baseline, not automatically a drop-in replacement for the thesis MMG dynamic collision-avoidance MPC.
- Autonomous Ship Navigation has no LICENSE file at the pinned revision. Do not copy or redistribute its code unless the owner provides a license or written permission. The project can be cited as a public research reference, but its implementation is not included.
- LangGraph coordinates the project-owned deterministic tools; it does not replace route search, collision checking, or MPC.


## COLAV packaging workaround (2026-11-26)

The pinned COLAV Simulator 1.0.0 revision fails a standard Hatchling wheel build because its wheel configuration includes the `colav_simulator` package both through `only-include` and an identical `force-include` entry. The project preserves the upstream commit and MIT license as a Git submodule. A local packaging-only patch removes the duplicate force-include line, allowing a normal wheel build while retaining the upstream package, config, scenarios and data directories. No algorithm code is modified. The patched wheel has since passed real upstream `Simulator.run()` integration, including both rudder/yaw sign directions in run 45796524070.


## COLAV runtime and environment findings (2026-11-26)

- The pinned COLAV Simulator 1.0.0 source has a duplicate Hatch wheel inclusion entry. The project pins it as a Git submodule and applies a local packaging-only patch that removes the duplicate force-include line. No upstream algorithm source is modified.
- Python 3.11.18 in the GDAL 3.12 container required OpenSSL 3.3 symbols unavailable in that image. The COLAV integration workflow now pins Python 3.11.9 and verifies the Python/OpenSSL ABI before package installation.
- OpenCV import required `libgthread-2.0.so.0`; the integration image installs `libglib2.0-0t64`.
- The optional upstream `rrt_star_lib` emits a warning when absent. The current LOS nominal route-following smoke does not use the RRT* planner.
- The corrected dual-direction artifact is ID `15105376533` from run `45796524070`. The upstream target model is not an MMG rudder-propeller vessel, so its generalized-force outputs are not labeled as rudder angle or propeller rate; the runner leaves those columns blank for the target ship.


## MMG geometry metrics and archived-campaign reuse (2026-12-03)

- Replace unsigned `boundary.distance(point)` as the safety interpretation with a signed convention: positive inside the already-buffered navigable geometry, zero on its boundary, negative outside.
- Retain the old unsigned boundary distance only as a clearly named legacy diagnostic. Never infer safe-water membership from its sign.
- Use exact Shapely line-difference length for each saved straight trajectory chord. Count a chord as unsafe whenever its outside length is positive; do not discard short excursions using a metre-scale threshold.
- Estimate outside duration by the outside-chord-length fraction of the recorded interval. Interpolate first violation time along the first exterior chord component. Sample maximum excursion depth at no more than 0.25 m spacing.
- Compute minimum clearance along fully covered chords from chord-to-boundary distance; report minimum in-water clearance separately at recorded state points.
- Treat `total_unsafe_segment_length_m` and `unsafe_duration_s` as totals over the saved observation window. The original simulator stops on a hard failure, so these values do not extrapolate beyond termination.
- Do not apply a second hull buffer: the ENC WKB is already conservatively buffered for the benchmark hull.
- Recompute geometry metrics from the archived 270-run artifact instead of rerunning the vessel model. Keep original artifact files immutable and write derived outputs to a separate directory.
- Keep campaign/scenario namespaces and record repeated nominal/parameter conditions. The 209/270 pooled pass rate is descriptive deterministic-OFAT evidence, not a probability estimate.
- Pull-request CI runs only geometry/offline aggregation tests. Full real-MMG campaigns are opt-in on manual dispatch to prevent routine PR updates from repeating expensive simulations.

See [MMG fine-boundary and geometry-metric report](mmg_route_robustness_fine_boundary_report.md) for the derived results and limitations.


## 270-condition speed planning and Pareto ranking (2026-12-03)

- Reuse the 270 archived MMG outcomes as the robustness input to downstream planning; do not rerun the vessel model to refresh speed or route rankings.
- The deterministic speed planner produces 30 plans (10 routes × 3 preferences). The 27-condition pass rate and geometry metrics are attached as diagnostics, not included in the ETA/relative-energy objective weights.
- Retain the declared objective preferences: time=(1,0), balanced=(0.7,0.3), energy=(0,1). These are policy choices, not learned or physically optimal weights.
- Keep relative energy proxy `integral(v² ds)` in equivalent-distance metres; do not relabel it as fuel, shaft energy or kWh.
- Pareto ranking minimizes ETA, energy proxy, cross-track error, worst-condition and total unsafe length, maximum excursion depth, unsafe duration and graph search cost; it maximizes pass rate and valid signed clearance when no excursion was observed.
- Never grant a positive safe-water clearance objective to a route with a negative signed clearance or any sampled water excursion.
- Do not interpret a Pareto-front-1 route as safe. No candidate passes all 27 conditions: candidate 1 has two geometry excursions; candidates 4–10 have cross-track-limit failures; candidates 2/3 have both failure mechanisms and lower pass rates.
- Keep combined heading-offset × controller-gain experiments small and explicitly distinct from the already completed OFAT matrix.

Evidence and complete results: [270-condition downstream decision report](mmg_270_downstream_decision_report.md), [workflow run 47051068216](https://github.com/297947/autonomous-navigation/actions/runs/47051068216), artifact `15693051340`.


## Focused initial-heading × Kp interaction decision (2026-12-03)

- After consolidating the completed 270-case OFAT matrix, run only the previously untested combined pairs for candidates 2 and 3: four heading offsets × four non-baseline Kp values = 16 pairs × 2 routes = 32 simulations.
- Exclude zero-heading gain cases and baseline-Kp heading cases so no exact pair repeats the earlier OFAT matrix.
- Observed 2/32 passes. The only passing pair is -12.5° / Kp=0.79 for both candidates.
- At -12.5°, Kp=0.68, 0.69 and 0.78 produce geometry excursions even though cross-track remains below 75 m. At -13.5° to -14.5°, all four tested gains exceed the 75 m cross-track limit.
- Keep cross-track and geometry failure modes separate; a track can remain within the cross-track limit while leaving buffered safe water.
- Do not generalize Kp=0.79 as a global safe gain. It only passed the -12.5° pair in this matrix; it did not recover the larger negative heading offsets.
- Candidate 1 remains an archived comparator and was not rerun.
- Optional next refinement: six new runs only—Kp=0.785 at -12.5°, plus -12.75° and -13.0° at Kp=0.79, candidates 2/3. Do not launch this refinement unless a narrower local boundary is required.

Evidence: [interaction run 47052857320](https://github.com/297947/autonomous-navigation/actions/runs/47052857320), artifact `15693317750`; [interaction report](mmg_heading_kp_interaction_report.md).
