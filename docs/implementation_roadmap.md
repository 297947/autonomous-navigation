# Implementation roadmap

- Repository: `297947/autonomous-navigation`
- Baseline: `main`, project version `0.8.3`
- Last updated: 2026-12-01
- Purpose: turn the current research codebase into a reproducible, end-to-end large-ship autonomous-navigation simulation and experimentation platform.

## Guiding architecture

The system has three specialist software agents—task understanding/strategy, global route planning, and local collision avoidance/route recovery—coordinated through a deterministic state manager and shared typed state.

LLM responsibilities: language understanding, tool selection, structured feedback and explanation.  
Deterministic responsibilities: geospatial processing, ship dynamics, route search, speed optimization, collision prediction, COLREGs checks, MPC, trajectory validation and actuator constraints.

No LLM output may directly command a rudder or propeller. The project is research simulation software, not a real-vessel control system.

## Execution stages

### P0 — Engineering baseline and reproducibility (completed 2026-11-26)

**Work**
- Reconcile README, integration status and open-source register with actual CI evidence.
- Generate and commit `uv.lock`; install with `uv sync --locked`.
- Pin Python 3.11 and key upstream revisions.
- Separate core, MMG, COLAV, agent and MPC optional dependency groups.
- Preserve exact upstream licenses and do not copy license-gated code.

**Deliverables**
- `uv.lock`, updated README/status/register, reproducible CI workflow.
- A clear status vocabulary separating source review, adapter presence, contract tests, real-backend integration and physical validation.

**Acceptance**
- [x] Locked installation succeeds on Python 3.11.
- [x] Core tests (103 passed) and demo pass from the locked environment.
- [x] Documentation distinguishes unrun upstream packages from real-backend verification.
- [x] COLAV Simulator is pinned as a Git submodule; a packaging-only patch fixes the upstream duplicate wheel inclusion without changing algorithm code.

**Evidence:** [lockfile and reproducible baseline run 45786997069](https://github.com/297947/autonomous-navigation/actions/runs/45786997069). It resolved 105 packages, ran `uv sync --locked --extra dev`, passed 103 tests, ran the demo and CLI checks, and committed `uv.lock`.

### P1 — Real COLAV Simulator execution (completed 2026-11-26)

**Work**
1. [x] Install the pinned COLAV Simulator and seacharts revisions in Python 3.11.9.
2. [x] Instantiate a real upstream `IModel` and `IController` for the MMG own-ship, plus an upstream `ICOLAV`-compatible LOS nominal route planner.
3. [x] Run the upstream head-on ENC scenario with an explicitly selected KVLCC2_L64 benchmark vessel and explicit geometry/control bounds.
4. [x] Complete nonzero rudder/yaw-response validation in both positive and negative rudder directions; verify speed and actuator limits.
5. [x] Add one moving target vessel and export both vessels' time histories.
6. [ ] Add wind/current only after the simulator's disturbance semantics and MMG adapter mapping are checked.

**Deliverables**
- Runnable scenario script and pinned CI job.
- Simulation config, logs, own-ship/target-ship CSV, plots and run metadata.

**Real dual-direction integration evidence:** [COLAV Simulator + MMG run 45796524070](https://github.com/297947/autonomous-navigation/actions/runs/45796524070), artifact `15105376533`. The pinned upstream `Simulator.run()` completed two 40 s, 0.5 s-step, two-ship ENC scenarios with 80 records per ship per scenario. The 60° initial-heading case produced negative rudder/yaw/heading response; the 30° case produced positive response. Both runs passed explicit actuator, finite-state and displacement assertions. The target vessel remains the upstream non-MMG model.

**Scope boundary:** these runs verify the real simulator/model/controller bridge and LOS nominal route tracking. They do not validate dynamic COLAV avoidance, COLREGs, MPC, safe passing distance or wind/current disturbance response.

**Acceptance**
- [x] The real upstream `Simulator.run()` completes, not merely adapter unit tests.
- [x] A straight-line invariant and actuator bounds pass in the first run.
- [x] Target-ship state is visible in the same time base.
- [x] Nonzero rudder and yaw response pass in both positive and negative rudder directions.
- [ ] No coordinate/sign/unit conversion is duplicated outside adapters and is validated with maneuvering cases.
- If COLAV's interface prevents the required two-actuator MMG loop, use the project `SimulationAdapter` and keep COLAV as an optional environment/benchmark rather than distorting the ship model.

### P2 — ENC/geospatial pipeline

**Work**
- Use the `More_og_Romsdal_utm33.gdb` fixture already present in the pinned COLAV Simulator submodule. The source is Kartverket's `Sjøkart - Dybdedata` dataset, catalogued by Geonorge under CC BY 4.0; include attribution and do not redistribute beyond license terms.
- Import chart features and bathymetry through the pinned `seacharts` 2.2.0 API; do not reimplement the FileGDB parser.
- Project WGS84 to a local metric ENU frame and record origin/projection.
- Build land, shallow-water, restricted-area and obstacle masks.
- Apply vessel-footprint and safety-margin buffers.
- Convert the occupancy layer to the existing metric NetworkX graph.

**Deliverables**
- `geospatial/coordinate_transform.py`
- `geospatial/enc_loader.py`
- `geospatial/occupancy_builder.py`
- `geospatial/bathymetry.py`
- A small reproducible ENC fixture or a documented external-data fetch procedure.

**Acceptance**
- Known control points transform to expected metric coordinates.
- Raster row/column orientation is tested.
- Land and restricted areas cannot be traversed.
- Shallow water is checked against vessel draft plus under-keel clearance.
- No longitude/latitude values are passed directly to metric graph search.

### P3 — Global route generation and ship maneuverability

**Work**
- Use existing NetworkX A*, heading-expanded search, Yen K and diversity filtering.
- Run against the ENC-derived graph.
- Add goal-heading and route-smoothing options where justified.
- Simulate each candidate with the selected MMG model and a baseline route follower.
- Reject routes that violate actuator, yaw-rate, speed, cross-track or obstacle constraints.

**Deliverables**
- Multiple distinct chart-backed candidate routes.
- Per-route geometry, risk and maneuverability diagnostics.
- A benchmark comparing ordinary A*, heading-constrained A* and A*+Yen.

**Acceptance**
- Candidate paths are loopless at the intended state-space level and sorted by cost.
- All candidates remain outside buffered obstacles and restricted areas.
- Every route entering later decision stages has an explicit MMG feasibility result.
- Discrete heading bins are not treated as proof of continuous maneuverability.

### P4 — Segment speed and route/speed decision

**Work**
- Segment each candidate route.
- Compute ground speed from through-water speed and current vector.
- Enforce speed, acceleration/deceleration and maneuvering constraints.
- Estimate ETA and deadline margin.
- Estimate propulsion power/energy only where resistance, propeller and efficiency inputs are supported.
- Compare weighted scalarization first; add NSGA-II only if the trade-off study warrants it.

**Deliverables**
- Segmenter, speed constraints, ETA estimator, energy model and optimizer.
- Candidate score decomposition and safety/economy/time preference comparisons.

**Acceptance**
- Hard constraints filter infeasible plans before soft-objective ranking.
- All terms have explicit units and provenance.
- Unsupported energy inputs are reported as unavailable or proxy metrics, not physical fuel consumption.

### P5 — Target tracking, CPA and COLREGs

**Work**
- Build target state ingestion and time alignment.
- Add constant-velocity prediction baseline, then evaluate constant-turn-rate/Kalman alternatives.
- Extend CPA/TCPA to multiple targets and add dynamic ship-domain margins.
- Implement rule-grounded head-on, crossing and overtaking classification with responsibility and uncertainty states.
- Add tests for reciprocal bearings, mirrored geometries, boundary cases and rule applicability.

**Deliverables**
- Target predictor/tracker, collision-risk evaluator and COLREGs encounter classifier.
- Scenario suite for head-on, crossing give-way/stand-on, overtaking and multi-target encounters.

**Acceptance**
- Classification is invariant under equivalent coordinate-frame transforms.
- Ambiguous/low-confidence cases are explicitly unclassified, not guessed.
- Rule decisions are explainable and independently validated.
- CPA/TCPA is treated as screening, not a complete collision-safety certificate.

### P6 — MMG-based MPC/NMPC

**Work**
- Implement a symbolic three-DOF MMG model for CasADi; do not assume NumPy upstream functions are CasADi-compatible.
- Match symbolic derivatives to the selected real backend over a grid of valid states/controls.
- Build IPOPT NMPC with route, heading, speed, risk and control-rate costs.
- Add rudder/propeller bounds, actuator dynamics, ship-state bounds, obstacle and target-ship constraints.
- Add independent trajectory validator and deterministic fallback.
- Evaluate Acados only after the CasADi formulation is correct and benchmarked.

**Deliverables**
- Symbolic MMG equations, solver, constraint modules, safety validator and fallback.
- Solve-time, failure-rate, tracking and safety-margin reports.

**Acceptance**
- Symbolic and numerical MMG derivatives agree within a declared tolerance over the test domain.
- Only the first validated control is applied in closed-loop simulation.
- Solver failure, timeout or invalid trajectory triggers fallback.
- COLREGs and collision constraints are checked outside the optimizer as a second line of defense.

### P7 — Route recovery and event-triggered replanning

**Work**
- Evaluate risk clearance, return-trajectory feasibility, remaining-route validity and task-constraint satisfaction.
- Plan a dynamically feasible return trajectory with MMG.
- Add hysteresis and cooldown to prevent rapid switching.
- Send structured failure reasons to global or task agents.
- Invalidate results from stale task/environment versions.

**Deliverables**
- Recovery assessor, return-trajectory planner, replanning manager and event log.

**Acceptance**
- Every combination of the four recovery conditions has tests.
- Original route is restored only when all required checks pass.
- Global replan uses current own-ship/traffic/environment state.
- Failed new global plans escalate to task-constraint review.

### P8 — LLM three-agent coordination

**Work**
- Add a provider-neutral LLM implementation behind the existing client protocol.
- Use strict Pydantic schemas for extraction and tool I/O.
- Connect task, global and local agents to deterministic tools.
- Compile and execute the LangGraph state graph.
- Add timeouts, retries, tool permission boundaries and deterministic fallback.
- Trigger LLM calls on task changes, planning failures and significant risk/recovery events, not on every integration step.

**Deliverables**
- Runnable end-to-end workflow, prompt/version register, structured tool schemas and execution traces.

**Acceptance**
- Task versions and environment snapshots are consistent across nodes.
- Stale tool results are rejected.
- LLM failure does not disable deterministic route planning or safety checks.
- LLM never bypasses the independent safety validator.
- Compare deterministic-only, single-agent and three-agent variants.

### P9 — Integrated experiments and thesis evidence

**Scenario groups**
- MMG: straight, turning, 10/10 and 20/20 zig-zag, disturbance and parameter sensitivity.
- Global: open water, islands, restricted areas, shallow water, multiple channels and initial-heading variation.
- Local: head-on, crossing, overtaking, multi-target, changing current, narrow water and recovery failure.
- Multi-agent: task changes, global infeasibility, local failure feedback, stale state and LLM timeout.

**Baselines and ablations**
- Dijkstra/A*, heading-constrained A*, A*+Yen.
- With/without MMG feasibility filtering.
- With/without segment speed optimization.
- CPA/COLREGs, CORALL, MPAPF and RLMPC where their scope is comparable.
- With/without MMG-MPC.
- With/without recovery state machine.
- Deterministic-only vs single-agent vs three-agent collaboration.

**Metrics**
- Collision count, minimum separation, DCPA/TCPA, COLREGs violations.
- Route length, ETA, deadline satisfaction, energy/proxy energy.
- Cross-track/heading error, actuator saturation, minimum safety margin.
- Planning and solver latency, failure rate, recovery success, replanning count.
- Task-constraint satisfaction, tool success, LLM latency/token cost.

Use fixed seeds for paired comparisons and enough independent seeds for stochastic claims. Save configs, metadata, raw CSV/JSON, logs and plotting scripts.

## Current first execution batch

1. [x] Complete P0 docs/lockfile and locked CI.
2. [x] Inspect the exact pinned COLAV Simulator API and its example scenario.
3. [x] Build a real upstream two-ship ENC smoke run using the MMG adapter.
4. [ ] Complete nonzero rudder/yaw-response and rudder-sign follow-up.
5. [ ] Complete the project-owned ENC-to-ENU occupancy/navigation graph and chart-backed A*+Yen path; this is the current engineering focus.

## Change-control rule

The opening proposal is the initial research plan, not an immutable technical constraint. If a benchmark or integration test exposes a physical, algorithmic or architectural limitation, record the finding, propose alternatives, run a controlled comparison and update this roadmap. Do not keep an unsuitable algorithm merely to preserve the original wording.
