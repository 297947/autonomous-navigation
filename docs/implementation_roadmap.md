# Implementation roadmap

- Repository: `297947/autonomous-navigation`
- Baseline: `main`, project version `0.8.3`
- Baseline roadmap date: 2026-12-08
- Purpose: turn the current research codebase into a reproducible, end-to-end large-ship autonomous-navigation simulation and experimentation platform.

<a id="active-stage"></a>

## 当前开发主线

执行前阅读[开发约束](../AGENTS.md)和[开发 SOP](development_sop.md)。本节是当前阶段和下一项工作的统一入口。上方的基线日期及下方早期批次用于追溯历史。

**当前主线为 P8 三智能体协同。** [离线接口与评测](p8_coordination.md)已运行三种模式、七类输入，模型响应由脚本提供。下一步建立独立标注的中文任务与异常反馈测试集，在明确可用的模型和数据授权范围后进行真实调用对照。需区分语义提取、工具选择和协同的贡献。尚未进入 P9。

- [x] 共享任务、环境、交通版本，严格工具输入输出，超时回退与过期拒绝。
- [x] [LangGraph 工作流与确定性工具对照](../results/p8_coordination.json)保留 P7 伺服拒绝，历史回放仅作失败传播测试。
- [ ] 真实模型接入实测、非模板指令泛化、同条件单智能体与三智能体能力和成本比较。

### P7 离线验收记录

- [x] [恢复评估与闭环](p7_recovery.md)覆盖四项条件、全部 16 种布尔组合及缺失、过期、风险复现和预算不足。P5 数值 MMG 对遇场景 255 秒稳定回归。
- [x] [重规划与复核](../results/p7_recovery.json)使用当前船位、观测和环境，验证有限备选航线、冷却、版本失效与无解升级。范围限于固定终点的合成场景。
- [x] [测试](../tests/test_p7_recovery.py)与[伺服对照](../results/p7_servo.json)保留失败分支。NMPC 回归在 120 秒因间距保留要求暂停，备选也未通过。P8 仅可用该结果验证失败传播，不能认定连续控制全程成功。实船、全程 NMPC、复杂 ENC 及多目标验证仍待完成。

### P6.9 验收记录

[实验报告](p69_timing.md) · [逐周期数据](../results/p69_timing.json) · [复现](../scripts/run_p69_timing.py)。六场景 21 对尝试与 P6.8 保护组一致。一秒实时性未达标，保留主方案超时保护，仅推进离线工作。保留 [P6.6.7 失败样例](p667_halt.md)，暂缓 P6.6.8。

- [x] 复用 P6.8 配对输入，分段计量观测、候选规划、交通筛选、求解、独立验证和监视耗时。区分初始化与连续运行，报告分位数和超期次数。
- [x] 优先处理实测主要耗时，保留原方法作为对照。比较优化前后的决策、间距、拒绝原因和执行时间。不得删减安全检查或使用过期结果。
- [x] 保存配置、运行环境、时延及行为回归证据。说明一秒周期的适用性和剩余限制，未满足时保留超时保护，不以单个求解器时延代表系统实时性。

### P6.8 验收记录

- [x] [6 个场景、5 种方法](../results/p68_summary.json)采用统一船型、载荷、航道、观测规则、步长和同场景终止条件，保留突变、缺失和全拒绝样例。
- [x] [方法说明](p68_comparison.md)明确原路线、P5 单预测和多场景、NMPC 及保护组可用信息和比较范围。
- [x] [原始记录](../results/p68_runs.json)区分回退、暂停、监视否决和周期耗尽，保留间距、偏离、控制变化、时延和失败原因。短窗口不统计任务完成率。
- [x] 提供[复现脚本](../scripts/run_p68_comparison.py)和[回归测试](../tests/test_p68_comparison.py)，明确后续性能评估及恢复验证所需证据。

### P6.7 验收记录

- [x] 用故障注入和实际限时覆盖无解、超时、数值异常、物理与交通否决、目标突变和观测缺失，分别记录原因。
- [x] 跟航和 P5 备选均经过当前观测、执行器与数值 MMG、航道、交通和规则复核。每周期最多执行首个验证动作。
- [x] 缺少证据或全部拒绝时不执行旧指令，保留复核状态和追越责任。
- [x] [专项测试](../tests/test_p67_protection.py)覆盖正常控制、回退、全部拒绝及故障解除后的控制恢复。保护有效不代表航程完成。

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

### P2 — ENC/geospatial pipeline (core pipeline completed 2026-12-01; restricted-area data pending)

**Work**
- [x] Use the `More_og_Romsdal_utm33.gdb` fixture in the pinned COLAV Simulator submodule. Its source is Kartverket's `Sjøkart - Dybdedata`, Geonorge metadata UUID `2751aacf-5472-4850-a208-3532a51c529a`, CC BY 4.0.
- [x] Reuse the pinned `seacharts` 2.2.0 FileGDB parser; do not reimplement ENC parsing.
- [x] Validate the source EPSG:25833 CRS and convert projected geometry through WGS84/ECEF into a local ENU tangent frame.
- [x] Build charted safe water from the shallowest upstream minimum-depth bin not less than draft + UKC; block shallow and unmapped regions.
- [x] Buffer unsafe regions with a conservative circular hull footprint plus safety margin.
- [x] Rasterize only full cells covered by the navigable geometry and convert the result to the existing metric NetworkX graph.
- [ ] Add restricted-area geometry when a licensed, correctly classified source layer is identified; the pinned seacharts 2.2.0 supported-layer API exposes seabed, land and shore, not a validated restricted-area layer.

**Deliverables**
- `src/shipnav/geospatial/coordinate_transform.py`
- `src/shipnav/geospatial/enc_loader.py`
- `src/shipnav/geospatial/bathymetry.py`
- `src/shipnav/geospatial/obstacle_buffer.py`
- `src/shipnav/geospatial/occupancy_builder.py`
- `scripts/run_enc_route_smoke.py` and CI artifact with CSV/GeoJSON/JSON/PNG outputs.

**Acceptance**
- [x] Known projected origin maps to local ENU (0, 0, 0); projected/ENU round trip and geometry scale tests pass.
- [x] Raster rows increase North from the lower-left origin; only fully covered cells are free.
- [x] Land, shore, shallow and unmapped chart regions cannot be traversed in the tested ENC extent.
- [ ] Restricted areas cannot be traversed once an authoritative restricted-area source is integrated.
- [x] Draft 4.16 m + UKC 2.0 m selects the conservative 10 m minimum-depth layer.
- [x] Longitude/latitude is not passed to metric NetworkX graph search.

**Real ENC evidence:** [Actions run 46568875038](https://github.com/297947/autonomous-navigation/actions/runs/46568875038), artifact `15449581018`. The actual FileGDB was read through seacharts 2.2.0 and the project adapter. The resulting 112 × 112, 50 m grid had 6,562 free cells and 50,432 directed graph edges. The test used a 57.52 m clearance radius. No tide, water-level, squat or dynamic UKC correction is applied.

### P3 — Global route generation and ship maneuverability (in progress)

**Work**
- [x] Use the existing NetworkX A*, heading-expanded search, Yen K and diversity filtering.
- [x] Run heading-constrained A* and Yen K on the real ENC-derived metric navigation graph.
- [x] Add an admissible metric A* heuristic using the minimum graph-cost-per-metre lower bound.
- [x] Filter spatially repeated base nodes from Yen paths generated over heading-expanded states.
- [x] Generate 10 distinct chart-backed candidates with maximum pairwise directed-edge overlap 0.844 under a 0.85 threshold.
- [x] Check every route centreline and the original start/goal connectors against buffered navigable geometry.
- [x] Add G2 continuous-curvature smoothing for candidate 13 using symmetric clothoid–circular-arc–clothoid fillets; validate the conservative curve envelope against the original pre-buffered safe-water geometry.
- [ ] Add explicit goal-heading constraints where justified.
- [x] Simulate all 10 candidates with the real pymaneuvering 2.0.1 `pstep` KVLCC2_L64 model and deterministic look-ahead route follower.
- [x] Reject routes that leave the exact buffered safe-water geometry or violate configured rudder-angle, rudder-rate, yaw-rate, speed and cross-track limits.
- [ ] Add identified rudder/propeller actuator dynamics, goal-heading constraints and dynamic swept-hull/target-ship checks.

**Deliverables**
- Ten chart-backed candidate routes with CSV, GeoJSON, metadata and route-overlay plot.
- Per-route length/cost and pairwise edge-overlap diagnostics.
- A benchmark comparing ordinary A*, heading-constrained A* and A*+Yen.
- `scripts/run_mmg_route_feasibility.py` and per-candidate CSV/trajectory/GeoJSON/PNG outputs.

**Acceptance**
- [x] Returned candidates are spatially loopless and sorted by graph search cost.
- [x] All tested candidates remain inside the buffered charted safe-water geometry; endpoint connectors are also checked.
- [ ] Restricted-area masks are included when an authoritative layer becomes available.
- [x] Every one of the 10 candidates in the KVLCC2_L64 baseline scenario has an explicit continuous-MMG route-following result.
- [x] Run a deterministic 10-condition OFAT sweep across speed (2.8/3.568/4.2 m/s), initial heading (-15/-10/0/+10/+15°) and controller gains (Kp 0.6/0.8/1.0; Kd 1.5/2.0): 88/100 feasible simulations.
- [x] Refine the first-order failure brackets with 80 additional simulations and a 1,500 s cap: -12.5° passes 10/10 while -15° passes 1/10; Kp=0.65/0.70/0.75 pass 7/10, 8/10 and 8/10.
- [x] Complete the 32-run candidate-2/3 heading × Kp interaction study and six-run local boundary refinement; preserve the original OFAT results.
- [ ] Calibrate and validate the thesis target-vessel MMG model using sourced/identified parameters and reference trial data.
- [x] Discrete heading bins are not treated as proof of continuous vessel maneuverability.

**Real ENC route evidence:** [Actions run 46568875038](https://github.com/297947/autonomous-navigation/actions/runs/46568875038), artifact `15449581018`. Ten distinct routes were produced. All had 46 nodes and a 2,954.163 m grid length in this particular 50 m raster scenario; equal length is a grid-cost tie, not evidence of equal dynamic feasibility or ETA. Pairwise directed-edge overlap ranged from 0.000 to 0.844 (mean 0.306).

**Continuous MMG screening evidence:** [Actions run 46572191483](https://github.com/297947/autonomous-navigation/actions/runs/46572191483), artifact `15450528963`. The real pymaneuvering 2.0.1 `pstep` model simulated all 10 routes at 3.568 m/s initial speed and 0.5 s integration step. All 10 reached the 75 m goal radius without leaving the buffered navigable geometry or violating the configured rudder (35°), rudder-rate (5.14296°/s), yaw-rate (0.05 rad/s), speed (1.0–5.5 m/s) or cross-track (75 m) limits. Run times were 867.0–948.5 s; maximum cross-track was 40.4–62.2 m; maximum yaw rate was 0.0201–0.0257 rad/s. The minimum residual margin inside the already-buffered safe-water geometry was 2.38 m for candidates 2/3, and candidates 5/6 briefly reached the 35° rudder cap. This is a first software/benchmark feasibility screen only: no dynamic targets, environmental disturbances, identified actuator dynamics or thesis target-ship calibration.

**Archived 270-case OFAT evidence:** [source run 46598254923](https://github.com/297947/autonomous-navigation/actions/runs/46598254923), artifact 15462784121. The original 100 + 80 + 90 MMG results were preserved and reused for downstream geometry analysis; the original campaign was not rerun during candidate-13 or candidate-14 work.

**Candidate 13 multi-condition evidence:** [robustness run 47259764821](https://github.com/297947/autonomous-navigation/actions/runs/47259764821), artifact 15806415285. Candidate 13 passed 26/26 unique deterministic configurations, with maximum cross-track 48.749 m and minimum signed clearance +206.627 m.

**Candidate 14 continuous-curvature and paired-comparison evidence:** [geometry/nominal run 47283589380](https://github.com/297947/autonomous-navigation/actions/runs/47283589380), artifact 15815959465; [26-configuration paired validation run 47737708292](https://github.com/297947/autonomous-navigation/actions/runs/47737708292), artifact 16024807083. Candidate 14 passed 26/26, with maximum cross-track 46.921 m and minimum signed clearance +211.385 m. Compared on the identical matrix with candidate 13, maximum cross-track improved by 1.828 m, minimum signed clearance by 4.757 m and mean simulation time by 20.058 s. The candidate-14 robustness campaign executed 25 new MMG simulations and reused its already completed nominal run; candidate 13's baseline artifact was read-only.

Detailed report: [Candidate 14 continuous-curvature and robustness report](mmg_route14_continuous_curvature_robustness_report.md). These results remain KVLCC2_L64 benchmark evidence, not thesis target-vessel physical validation.

**OFAT robustness evidence:** [Actions run 46576434915](https://github.com/297947/autonomous-navigation/actions/runs/46576434915), artifact `15452123926`; 100 real MMG simulations, 88 passed. The follow-up boundary refinement [run 46579017290](https://github.com/297947/autonomous-navigation/actions/runs/46579017290), artifact `15453564394`, added 80 simulations, 64 passed. Across both matrices, 152/180 passed; no route passed all 18 conditions. The heading failure boundary for candidates 2–10 is bracketed between -12.5° and -15°. Kp failure is route-dependent: candidate 1 brackets between 0.65 and 0.70; candidates 2/3 between 0.75 and 0.8. Full reports: `docs/mmg_route_robustness_report.md` and `docs/mmg_route_robustness_refinement_report.md`.

### P4 — Segment speed and route/speed decision (initial baseline completed 2026-12-01; calibration pending)

**Work**
- [x] Segment all ten real ENC candidates into metric legs and calculate local course-change / curvature proxies.
- [x] Apply explicit speed bounds and corner speed caps from lateral-acceleration and yaw-rate planning limits.
- [x] Enforce acceleration and deceleration reachability with forward and backward speed-profile passes.
- [x] Estimate segment ETA and total ETA from piecewise constant-acceleration waypoint speeds.
- [x] Add a relative propulsion-energy proxy proportional to the distance integral of squared speed; do not label it kWh or fuel.
- [x] Compare time, balanced (70% ETA / 30% energy proxy) and energy-proxy preferences with a deterministic speed-scale grid search.
- [x] Carry route-robustness pass rate as a separate diagnostic rather than hiding it in an unvalidated weighted score.
- [x] Rebuild all 36 speed plans across candidates 1–10, 13 and 14 on the common 26-configuration robustness matrix; use candidate 14's analytic curvature profile.
- [ ] Calibrate speed, acceleration, deceleration, lateral-acceleration and yaw-rate constraints to sourced target-vessel parameters.
- [ ] Couple through-water speed to current vector and ground speed; add tide, squat and dynamic UKC only with validated inputs.
- [ ] Replace the relative energy proxy with a resistance / propeller / efficiency model when vessel data is available.
- [ ] Evaluate finer Pareto search or NSGA-II only if the deterministic baseline reveals a meaningful unresolved trade-off.

**Deliverables**
- `src/shipnav/speed_planner/` segmenter, speed constraints, ETA estimator, relative energy proxy and deterministic optimizer.
- `scripts/run_speed_planning.py` with CSV/JSON/PNG outputs for each ENC route and objective preference.
- `docs/speed_planning_report.md` with assumptions, results and validation boundaries.

**Acceptance**
- [x] Hard kinematic and turn-proxy constraints are applied before objective ranking.
- [x] All ten chart-backed candidates receive time, balanced and energy-proxy plans under the benchmark assumptions.
- [x] Units, objective weights, speed-scale candidates and parameter provenance are recorded.
- [x] Unsupported energy inputs remain a relative proxy, not physical shaft energy or fuel consumption.
- [ ] Repeat after target-vessel parameter calibration and with current / ground-speed effects.

**Candidate 14 common-matrix speed/Pareto evidence:** [Actions run 47740416478](https://github.com/297947/autonomous-navigation/actions/runs/47740416478), artifact `16025358764`. The offline rebuild merged candidate 14 into the archived ten routes and candidate 13, yielding 12 routes × 26 unique configurations, 312 route-condition records and 36 speed plans (three preferences per route), with zero new MMG simulations. Candidate 14 ranked ahead of candidate 13 under time, balanced and energy preferences: ETA reductions were 46.690 s, 39.190 s and 36.190 s respectively, with corresponding relative energy-proxy increases of 561.187 m, 215.492 m and 123.068 m. These are kinematic/proxy planning outputs, not MMG times or physical energy.

**Real ENC speed-planning evidence:** [Actions run 46587332840](https://github.com/297947/autonomous-navigation/actions/runs/46587332840), artifact `15457976446`. Ten candidates × three objective preferences produced 30 plans. Mean ETA was 603.7 s (time), 728.8 s (balanced) and 822.3 s (energy proxy); mean relative energy proxy was 6,141.9 m, 4,088.0 m and 3,179.0 m respectively. All four speed scales were feasible for all ten candidates. The 1,800 s deadline margin remained positive by at least 950.9 s. These are deterministic benchmark planning outputs, not target-vessel performance or physical energy validation.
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
- Ambiguous/low-confidence cases are explicitly unclassified, or marked as conservative Rule 13/14 candidates with mandatory review; no implicit authority to manoeuvre.
- Rule decisions are explainable and independently validated.
- CPA/TCPA is treated as screening, not a complete collision-safety certificate.

**Implementation status (2026-12-28; draft P5 branch)**
- [x] P5.0 parameterized geometry/envelope and nominal multi-target CPA screening.
- [x] P5.1 CV/CTRV/Kalman tracking, predicted-path screening and vessel model factory ([notes](p51_prediction_and_vessel_profiles.md)).
- [x] P5.2 scoped encounter/role candidates, Rule 13 history, Rule 17 stage inputs, joint multi-target review and synthetic regression fixtures ([notes](p52_colregs_encounter_assessment.md)).
- [x] P5.3 profile-dependent asymmetric rectangular research domain, oriented hulls, explicit uncertainty and conditional continuous-chord screening; existing MMG/P5.1 interface fixtures ([notes](p53_parametric_dynamic_ship_domain.md)).
- [x] P5.4 finite MMG candidate rollouts, sampled actuator/motion rechecks, conditional static chart and P5.3 dynamic gates, nominal rule proxies, weighted eligible-only ranking and no-preference handoff ([notes](p54_local_collision_avoidance_trajectory_planner.md)).
- [x] P5.5 scoped offline recurrent own-ship MMG/traffic simulation, independent synthetic truth and replay gates, pending clearance history and recovery ([notes](p55_closed_loop_colav_simulation.md)).
- [x] P5.6 opt-in bounded, committed-motion encounter continuation and compatible multiple active-duty candidate intersection; explicit per-pair clearance and review on unsupported cases ([notes](p56_joint_colav_continuity.md)).
- [x] P5.7 synchronous reciprocal multi-vessel MMG research simulation; independent per-vessel profiles, decisions and state, bilateral encounter consistency and all-pair atomic execution checks ([notes](p57_reciprocal_colav_simulation.md)).
- [x] [P5.8](p58_adaptive_replan.md) residual-triggered replanning and sustained reciprocal head-on recovery in two synthetic two-vessel scenarios with external clearance evidence.
- [x] [P5.9](p59_corridor.md) oriented straight corridor with asymmetric widths, hull padding and an expanded set of heading offsets. Reproduce a 400 m synthetic passage and preserve the 200 m infeasibility case.
- [x] [P5.10](p510_cargo.md) explicit cargo hull, loading, hardware and speed inputs. Rebuild conditional MMG profiles and compare six synthetic scenarios.
- [x] [P5.11](p511_mixed_fleet.md) mixed-size and mixed-loading reciprocal head-on simulations, finite-window MMG turn probes, and stand-on conflict diagnostics for crossing and overtaking.
- [ ] Investigate joint feasibility when every stand-on-compatible action conflicts with a constant-velocity forecast. Retain independent replay, role and domain checks.
- [ ] Calibrate against independent loading curves, propulsion records and manoeuvring trials.
- [ ] Investigate trade-offs between lateral excursion and peer separation, clearance without a timed fixture and recovery in tighter corridors.
- [ ] Extend to three or more active vessels, mixed and uncertain duties, independent clearance evidence and improved turning forecasts. Validate with additional vessel geometries/loading and independently sourced manoeuvring data. P5.5–P5.7 synthetic halts and short budget-complete prefixes are not successful operational avoidance.
- [ ] Calibrate and independently validate domain parameters, manoeuvring bounds and uncertainty coverage using source-compatible data.
- [ ] Independent traffic/encounter validation, inland/channel-specific applicability, candidate trajectory feasibility and integrated dynamic multi-vessel simulations.

No full P5 acceptance or operational collision-safety claim is made.

### P6 — MMG-based MPC/NMPC

[P6.1–2 symbolic single-screw MMG and parity benchmark](p61_symbolic_mmg.md)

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

Historical baseline checklist. See [current development stage](#active-stage) for scheduling.

1. [x] Complete P0 docs/lockfile and locked CI.
2. [x] Complete P1 real COLAV Simulator + MMG integration, including positive/negative rudder and yaw signs.
3. [x] Complete the core P2 ENC → ENU → occupancy → NetworkX pipeline on a real FileGDB; restricted-area source remains deferred.
4. [x] Complete real-chart heading-constrained A* + Yen K generation and route-geometry validation.
5. [x] Complete the first continuous KVLCC2_L64 MMG screen for all 10 chart-backed candidate routes.
6. [x] Run the first 10-condition, 100-simulation OFAT robustness campaign (88/100 passed).
7. [x] Run an 8-condition, 80-simulation boundary refinement (64/80 passed) and bracket route-specific heading/Kp failure regions.
8. [x] Complete the first segment-speed / ETA / relative-energy-proxy baseline for all 10 chart-backed candidates under three objective preferences.
9. [x] Integrate the 270-condition robustness summary into 30 deterministic speed plans and three Pareto route rankings; target-vessel calibration remains pending.
10. [ ] Calibrate the thesis target-vessel MMG model before promoting this screen beyond benchmark status.

## Change-control rule

The opening proposal is the initial research plan, not an immutable technical constraint. If a benchmark or integration test exposes a physical, algorithmic or architectural limitation, record the finding, propose alternatives, run a controlled comparison and update this roadmap. Do not keep an unsuitable algorithm merely to preserve the original wording.


## P3 geometry and archived-campaign status (2026-12-03)

### Completed without rerunning the archived MMG campaigns

- [x] Correct signed point clearance: positive inside the pre-buffered safe-water geometry, zero on boundary, negative outside.
- [x] Separate minimum signed clearance, maximum excursion depth, exact sampled-chord outside length, unsafe chord count, estimated unsafe duration, first violation time and in-water sample clearance.
- [x] Add geometry regression cases for interior/boundary/exterior points, MultiPolygon, holes, segment crossing with internal endpoints, very short excursions and time-step convergence on an analytic curve.
- [x] Offline-enrich all 27 archived scenarios and 398,173 recorded trajectory points from artifact `15462784121`; the enrichment metadata records zero MMG simulations executed.
- [x] Combine all three campaigns: 270 simulations, 209 feasible, 61 infeasible. Preserve campaign namespaces and repeated conditions.
- [x] Add candidate-level and scenario-level signed geometry aggregates without a weighted composite score.
- [x] Gate the expensive full campaign out of pull-request CI. Manual full-campaign execution requires the explicit `run_full_mmg_campaigns` input.

### Still pending

1. [x] Run 32 new candidate-2/3 heading-offset × Kp interaction simulations; all 16 combined parameter pairs were excluded from the prior OFAT matrix.
2. [ ] If actual solver-step convergence is required, design a small, targeted MMG step-size study; the current 0.5/0.25/0.1 s convergence regression is a synthetic geometry-unit test, not a rerun of historical MMG cases.
3. [ ] Calibrate the thesis target-vessel MMG model from sourced parameters and reference trial data before promoting benchmark conclusions to target-vessel conclusions.
4. [ ] Keep route-ranking inputs separate: graph cost, cross-track error, signed clearance, excursion depth/length, unsafe duration, ETA and energy proxy. Do not hide failure mechanisms in an unsupported weighted score.

Full numerical results and metric semantics are recorded in [the fine-boundary and geometry-metric report](mmg_route_robustness_fine_boundary_report.md).


## P3 downstream speed and route-ranking status (2026-12-03)

### Completed from archived results, without rerunning MMG

- [x] Rebuild 30 deterministic speed plans (10 ENC routes × time/balanced/energy preferences) using the complete 27-condition candidate robustness summary.
- [x] Carry pass rate, signed clearance, excursion depth, outside length, unsafe chord count and unsafe duration into each speed-plan row.
- [x] Generate three Pareto route rankings using ETA, relative energy proxy, robustness pass rate, cross-track error, unsafe length/depth/duration, valid signed clearance and graph search cost as separate objectives.
- [x] Verify ten candidates × 27 conditions have complete geometry coverage and preserve the original campaign source files.
- [x] Record the downstream provenance: source run 46598254923, artifact 15462784121, zero MMG simulations executed during rebuild.

### Findings that constrain the next stage

- No candidate passes all 27 deterministic OFAT conditions.
- Candidate 1 has the highest pass rate (25/27) and maximum cross-track error below 75 m, but two buffered-safe-water geometry excursions.
- Candidates 4–10 have no recorded safe-water excursion, but exceed the 75 m cross-track limit in some conditions.
- Candidates 2/3 have lower pass rates and both cross-track and geometry failures.
- Pareto front membership is a comparative trade-off, not a safety acceptance criterion.

### Still pending

1. [x] Run the focused 32-case candidate-2/3 interaction matrix; only -12.5° / Kp=0.79 passes both candidates.
2. [x] Refine the local transition with six new simulations: Kp=0.785 at -12.5°, and heading offsets -12.75°/-13.0° at Kp=0.79, candidates 2/3 only; 6/6 passed.
3. [ ] Establish explicit route acceptance gates for both cross-track and buffered-safe-water geometry; do not rely on Pareto ranking alone.
4. [ ] Calibrate target-vessel MMG, actuator and speed/energy parameters from sourced trials before operational interpretation.
5. [ ] Continue with moving-target traffic, COLREGs, environmental disturbances, dynamic UKC and target-vessel validation as separate acceptance stages.

Full numerical results: [270-condition downstream decision report](mmg_270_downstream_decision_report.md).


## P3 heading/controller interaction evidence (2026-12-03)

- [x] Execute 16 new heading-offset × Kp pairs on candidates 2 and 3 (32 real MMG simulations) without repeating an existing OFAT pair.
- [x] Preserve per-candidate signed geometry metrics and separate cross-track failure classification.
- [x] Identify the only passing pair in this matrix: -12.5° initial heading offset with Kp=0.79 (2/2 candidates pass).
- [x] Confirm that -13.5° to -14.5° exceeds the 75 m cross-track limit for all four tested gains.
- [x] Record six geometry failures at -12.5° / Kp=0.68, 0.69 and 0.78; maximum sampled depth 0.6689 m.
- [x] Complete the six-case local transition refinement: all six runs passed, with no geometry excursion and maximum cross-track error 74.4835 m.

Full results: [MMG heading/Kp interaction report](mmg_heading_kp_interaction_report.md).


### Six-run local transition evidence (2026-12-03)

- [x] Run only the three previously untested explicit heading/Kp pairs on candidates 2 and 3; no Cartesian grid and no repeated pairs.
- [x] Confirm -12.5° / Kp=0.785 passes both candidates; local gain transition bracket is now 0.78–0.785.
- [x] Confirm -12.75° and -13.0° at Kp=0.79 pass both candidates; local heading transition bracket is -13.0° to -13.5°.
- [x] Verify 6/6 feasible, zero cross-track failures, zero geometry excursions, minimum signed clearance +0.5558 m.
- [x] Preserve the original 270-case OFAT statistics unchanged.

Full results: [MMG heading/Kp boundary refinement report](mmg_heading_kp_boundary_refinement_report.md).


## P3 hard route-acceptance gate implementation (2026-12-03)

- [x] Keep Pareto non-dominance and route acceptance as separate decisions.
- [x] Add three hard gates to route-ranking output: all recorded robustness conditions feasible, cross-track within 75 m, and no sampled buffered-safe-water excursion.
- [x] Emit per-candidate `hard_gate_accepted` and explicit failure reasons without altering the Pareto objective vector.
- [x] Add regression tests proving that a Pareto-ranked route can still fail a hard gate.
- [x] Verify the rebuilt time/balanced/energy ranking artifacts contain the hard-gate fields; all three report an empty accepted-candidate set.

Current archived evidence implies no candidate passes all three gates. See [270-condition downstream decision report](mmg_270_downstream_decision_report.md).


The verified rebuild is [run 47056554596](https://github.com/297947/autonomous-navigation/actions/runs/47056554596), artifact `15695083091`. It reused the archived 270 MMG outcomes and executed zero MMG simulations.


## P3 route geometry optimization and common-matrix validation (2026-12-04)

- [x] Add clearance-aware graph-edge cost and turn-penalized heading A* route generation.
- [x] Generate three non-duplicate route geometries (IDs 11–13) from the archived pre-buffered ENC geometry.
- [x] Run nominal MMG screening on the three new routes; all three reached the goal and passed.
- [x] Select candidate 13 for robustness validation based on nominal tracking, rudder demand and safe-water clearance.
- [x] Validate candidate 13 across the 26 unique OFAT run configurations: 26/26 feasible, max cross-track 48.749 m, min signed clearance +206.627 m, zero water excursions.
- [x] Merge candidate 13 with original candidates 1–10 on a common 26-configuration matrix; rebuild 33 speed plans and time/balanced/energy Pareto rankings offline.
- [x] Add and verify three separate hard route-acceptance gates. Candidate 13 is the only accepted candidate in the eleven-route comparison.
- [ ] Calibrate target-vessel MMG parameters and validate against reference trials before extending this benchmark acceptance to the thesis vessel.
- [ ] Add dynamic traffic/COLREGs, current/wind/tide and dynamic UKC as separately validated model layers.

Compute note: the 270 original OFAT runs and the prior 32 + 6 interaction runs were not rerun. One candidate-13 nominal run was repeated once in the 26-run validation; it was verified identical and disclosed. The offline common-matrix comparison ran zero MMG simulations.

Full results: [candidate 13 common-matrix comparison report](mmg_route13_common_matrix_comparison_report.md).


## P3 target-vessel MMG parameter intake and provenance gate (2026-12-07)

- [x] Audit the repository and project handover for target-vessel source data. The available description is only a parameterized typical thousand-ton-class ship; no exact vessel ID, approved loading condition, primary particulars, propulsion/rudder drawing, target derivative set or target trial dataset is present.
- [x] Preserve the null-valued target parameter template; do not infer dimensions or copy KVLCC2 coefficients.
- [x] Add a source/provenance preflight that checks all required ShipMMG numeric fields, source references, parameter locators, methods, uncertainty statements, scale/loading metadata and x_R consistency.
- [x] Explicitly flag that the paired pymaneuvering-to-ShipMMG adapter supports only x_R/Lpp=-0.5; a different target rudder arm must not be silently forced to that value.
- [x] Define separate readiness states for parameterized, calibrated and physically validated models.
- [ ] Obtain the target vessel's exact identity and primary technical data package.
- [ ] Source or identify mass properties, propulsion/rudder parameters and MMG derivatives for a frozen loading condition.
- [ ] Calibrate on one set of maneuvering data and validate independently on straight, turning-circle and zig-zag trials.
- [ ] Revisit target-vessel speed/acceleration limits and physical propulsion-energy modelling only after parameter identification.

The new preflight is an evidence gate, not a parameter-identification algorithm or a physical-validation result. See [target-vessel MMG parameter identification protocol](target_vessel_parameter_identification_protocol.md).


## P3 target-vessel parameter and experimental-data intake (2026-12-07)

- [x] Audit available repository/project evidence; exact target-vessel identity and primary technical/trial data are not present.
- [x] Keep target-vessel MMG configuration null-valued; do not infer parameters from tonnage or copy KVLCC2 coefficients.
- [x] Add per-parameter source, locator, method and uncertainty preflight.
- [x] Ensure metadata-only trial declarations can never produce a physically_validated status.
- [x] Add canonical SI maneuvering-trial CSV schema and JSON provenance manifest.
- [x] Add a dataset validator for CSV hash, required channels, finite values, strictly increasing time, units, channel provenance and basic turning/zig-zag rudder excitation.
- [x] Add regression tests for valid/invalid datasets and parameter-validation state boundaries.
- [ ] Obtain target-vessel identity, loading condition, approved principal particulars and propulsion/rudder drawings.
- [ ] Obtain or generate traceable straight, turning-circle and zig-zag trial datasets.
- [ ] Establish coefficient identifiability, then implement staged MMG parameter estimation with uncertainty and independent hold-out validation.

The new tools are evidence-intake gates only. They do not estimate coefficients or certify a physical model.


## P4 public reference-vessel audit: Nawigator XXI N7 (2026-12-08)

- [x] Transcribe the N7 16-derivative set from Kulbiej (2021), Table 3, and the rudder/propeller coefficients from Table 4.
- [x] Cross-check vessel particulars against the official Maritime University page, Gaggero et al. (2016), Weryk (2017) and ITTC (2021).
- [x] Record the Lpp conflict (N7 paper 56.85 m versus official/2016 54.13 m); keep paper-reproduction and official-particulars bases separate.
- [x] Recover the propeller location 3 m forward of aft perpendicular from Weryk (2017), and record xP/Lpp as a geometry-derived candidate under each Lpp basis.
- [x] Record the P/D conflict (N7 paper 0.924 versus 2016/ITTC 0.942), missing negative-branch C2, assumed water-density calculations and CPP limitations.
- [x] Record full-scale turning-circle indices and the modified 10°/20° zig-zag comparison, while distinguishing simulation-only standard zig-zag plots.
- [x] Confirm that full raw manoeuvring NMEA/CSV files are not attached to the public N7 paper.
- [x] Add a literature-only YAML source ledger; it is explicitly not an executable ShipMMG configuration.
- [ ] Obtain author clarification of the conflicting particulars and missing wake parameter.
- [ ] Obtain raw manoeuvring time histories or accept published indices/plots as the only public validation evidence.
- [ ] Reproduce the N7 model only after the source conflicts are resolved.

The N7 reference is a research vessel with about 1,150 t displacement and about 300 t official DWT. It is not the thesis ordinary cargo/multipurpose target. See [Nawigator XXI N7 reference audit](nawigator_xxi_n7_reference_audit.md) and data/reference_vessels/nawigator_xxi_n7/parameter_audit.yaml.

The 650 DWT VIWA sea-cum-river entry in the JICA report gives dimensions only (51.50 m × 9.0 m × 3.0 m); it does not report displacement volume or MMG data. The earlier generic DWT-to-displacement estimate must not be treated as measured displacement. The Rhine carrier is an inland environmental/actuator reference (2,478.451 t, single-screw/twin-rudder) using an extended Abkowitz four-quadrant model, not a standard MMG parameter set.

No single public reference ship found in this audit meets all target requirements. Keep N7, Rhine carrier, VIWA geometry and Yoshimura empirical formulas as separate reference roles. Target propulsion architecture remains unresolved.


## Target-vessel design and identification work package (2026-12-09)

- [x] Create a 1,000 t displacement geometry envelope with explicit DWT/displacement separation and Lpp/length sensitivity.
- [x] Select a provisional working geometry anchor: Lpp 48.41 m, B 9.0 m, T 3.0 m, Cb 0.7464 (derived from 1,000 t / 1,025 kg/m³ and VIWA 650 DWT dimensions with an assumed 0.94 Lpp/length ratio).
- [x] Retain N7, registered MINH TUAN 02 and VIWA 1,000 DWT as separate geometry sensitivity/negative-control cases.
- [x] Record single-screw/single-rudder, single-screw/twin-rudder and twin-screw/twin-rudder as unselected architecture hypotheses.
- [x] Add architecture-neutral actuator force/wrench aggregation and differential-thrust yaw tests.
- [x] Add an MMG hull-derivative least-squares identification core for v-prime and beta bases, with rank/conditioning/excitation diagnostics.
- [x] Verify the estimator on deterministic synthetic coefficient recovery in both bases.
- [ ] Extract and implement the published Yoshimura 2025 principal-particular empirical formulas or an auditable S1-S20 database prior; keep each source basis and applicability domain explicit.
- [ ] Obtain a named target ship's approved hydrostatics and propulsion/rudder arrangement; replace the provisional geometry only when primary records are available.
- [ ] Acquire force-separated PMM/CMT data or target trial time histories plus appendage-force data to identify target hull derivatives.
- [ ] Calibrate and independently validate the selected target architecture in deep water before adding shallow-water/bank corrections.
- [ ] Validate inland shallow-water and coastal/deep-water regimes as separate environmental conditions.

**Current boundary:** geometry is a provisional design basis; the identification code is synthetically verified; no target-vessel MMG coefficients or physically validated target-vessel configuration have been created.


## Public empirical MMG prior work package (2026-12-09)

- [x] Transcribe the publicly reproduced Yoshimura S1-S20 subset (20 anonymized hydrodynamic cases) into a source-attributed CSV.
- [x] Preserve the three added-mass-combined coefficient terms rather than mislabelling them as raw derivatives.
- [x] Implement geometry-conditioned inverse-distance empirical priors over L/B, B/d and Cb.
- [x] Select neighbour count using pooled leave-one-out normalized RMSE over the 16 effective hull coefficients.
- [x] Report weighted spread and neighbour range separately from formal uncertainty.
- [x] Add a conversion helper that reconstructs raw beta derivatives only when m'x, m'y and xG/L are independently supplied.
- [x] Add a CLI that derives the feature vector from the provisional 1,000 t geometry.
- [ ] Complete CI acceptance and review the generated neighbour/weight report.
- [ ] Add a separate added-mass estimation prior with its own source equations and uncertainty.
- [ ] Add a propulsion/rudder sizing prior only after choosing or confirming an architecture.
- [ ] Compare empirical-prior predictions with the N7 and M1102 independent references without coefficient splicing.
- [ ] Calibrate using target-specific PMM/CMT/CFD or force-separated full-scale trials.


## Combined target MMG prior package (2026-12-09)

- [x] Add public Motora chart-based m_x/m, m_y/m and added yaw inertia priors with broad chart-reading brackets.
- [x] Keep rigid-body yaw radius of gyration as a separate N7/M1102 cross-reference, not a Motora chart result.
- [x] Combine the Yoshimura S1-S20 hull prior with Motora added-mass priors for the working 1,000 t geometry.
- [x] Reconstruct X_beta_r, X_rr and Y_r using the original Yoshimura source-basis combined terms and independently supplied added-mass priors.
- [x] Apply the raw-coefficient source-to-ENU transformation after reconstruction; use a distinct ENU name X_beta_r_plus_m_y for the transformed combined surge term.
- [x] Add x_G/Lpp and added-mass corner sensitivity ranges.
- [x] Add CLI, unit tests, CI execution and artifact upload for the combined package.
- [ ] Replace manual Motora chart readings with traceable high-resolution digitization.
- [ ] Verify added-mass priors against an independent strip-theory/CFD or captive-test calculation on the working geometry.
- [ ] Obtain target-specific mass moments, resistance, propulsion and rudder particulars.
- [ ] Calibrate and validate the resulting model against target-specific manoeuvring data.


## Propulsion force-layer work package (2026-12-09)

- [x] Add a data-driven (K_T(J))/(K_Q(J)) polynomial evaluator with explicit advance-ratio bounds.
- [x] Compute propeller thrust, torque, shaft power and thrust deduction.
- [x] Aggregate multiple off-centre propeller thrust forces into a body wrench.
- [x] Verify symmetric twin-screw thrust cancellation and differential-thrust yaw.
- [x] Validate the evaluator against the public M1102 CP401 Appendix 1 curve (test fixture only).
- [ ] Add a generic MMG rudder inflow/normal-force model with explicit hull/propeller interaction parameters.
- [ ] Add propeller-propeller and twin-rudder interference terms for multi-actuator architectures.
- [ ] Obtain the target ship's actual propeller series/CPP map and shaft arrangement.
- [ ] Add shallow-water wake and propeller-inflow correction as a separate validated environment layer.


## Target MMG prior ensemble work package (2026-12-09)

- [x] Preserve complete S1-S20 source-case vectors and geometry-conditioned neighbour weights.
- [x] Build a deterministic joint ensemble that samples whole source cases rather than perturbing each hull coefficient independently.
- [x] Sample Motora added-mass chart brackets, separate yaw-gyration cross-reference and xG/L sensitivity.
- [x] Reconstruct combined derivatives in the source basis and transform raw coefficients into project ENU.
- [x] Produce dimensional added masses/inertias and conditional propeller-diameter ratio per scenario.
- [x] Export JSON summary and row-wise CSV for future Monte Carlo robustness runs.
- [ ] Complete latest CI run and review ensemble output distributions.
- [ ] Add a source-based calm-water resistance curve.
- [ ] Select/source propeller open-water KT/KQ curve and rudder geometry/actuator limits for the confirmed architecture.
- [ ] Integrate a beta-basis target MMG backend and validate it against N7/M1102 reference cases before using target priors.
- [ ] Run uncertainty propagation on turning, zig-zag and COLAV safety metrics after the target MMG backend is complete.


## Published regression cross-check and wake-prior work package (2026-12-10)

- [x] Implement Yoshimura 2025 even-keel linear derivative formulas and merchant-ship interaction formulas.
- [x] Implement source-to-project ENU sign conversion for the published linear coefficients.
- [x] Retain the 2011 Yoshimura-Masumoto interaction formulas as a separate historical comparison, not blended into the 2025 estimates.
- [x] Compare formula outputs with the S1-S20 kNN prior and record parameter-level differences.
- [x] Identify (Y'_{\beta}) as the main formula-vs-kNN discrepancy (~22.3%) and preserve both branches.
- [x] Invert the 2025 epsilon formula to derive a conditional (w_{P0}) prior from the kNN epsilon distribution.
- [x] Propagate (w_{P0}), (1-w_P), and (1-w_R) through the 1,000-draw joint empirical sensitivity ensemble.
- [ ] Obtain target propeller open-water (K_T/K_Q) curve, pitch and operating point.
- [ ] Obtain or identify target thrust deduction (t_P), shaft/rpm and propeller position.
- [ ] Obtain rudder geometry, actuator limits and C1/C2 wake-drift coefficients.
- [ ] Build a complete calm-water target single-screw/single-rudder model only after the architecture is confirmed; retain other architecture branches.
- [ ] Add shallow-water/bank corrections as a separate environmental model layer and validate against appropriate inland trials.


## Target propeller open-water work package (2026-12-10)

- [x] Transcribe the public 39-term K_T and 47-term K_Q Wageningen B-series regression coefficients at Re=2×10^6.
- [x] Implement exact B-series evaluation and conversion to the generic MMG open-water polynomial interface.
- [x] Implement the ITTC-1978 section-drag full-scale correction and verify the Holtrop–Mennen example.
- [x] Combine the S1-S20 Dp/d empirical prior with the 1,000 t geometry to produce a propeller-diameter range (central ≈1.456 m; neighbour range ≈1.236–1.581 m).
- [x] Generate a 45-case Z/EAR/P-D design sensitivity grid without selecting a target propeller.
- [ ] Validate candidate propeller diameters against shaft aperture, propeller immersion, tip clearance and cavitation constraints when a hull arrangement is available.
- [ ] Obtain engine/gearbox power-RPM map and design/service speed to solve the propeller operating point.
- [ ] Confirm fixed-pitch versus CPP and single-/twin-screw architecture from primary vessel data.
- [ ] Add target-specific resistance and wake/thrust-deduction curves before instantiating an executable single-screw MMG configuration.


## Target resistance and powering work package (2026-12-10)

- [x] Implement Holtrop–Mennen 1984 friction, form factor, wave, bulb, transom, appendage and correlation resistance components.
- [x] Cross-check 1984 form factor and friction/appendage terms against the published worked example.
- [x] Build a 108-case target hull-form resistance sensitivity envelope.
- [x] Convert each dimensional resistance curve into MMG positive R0-prime curves using the project force scale.
- [ ] Couple the R0-prime scenario curves to the 45-case Wageningen B-series open-water envelope and solve propeller RPM/thrust/power operating points.
- [ ] Include appendage drag after the rudder/skeg/shaft geometry is specified.
- [ ] Replace assumed C_M, C_WP, LCB, stern and bulb scenarios with approved target hydrostatics/drawings.
- [ ] Add separate shallow-water and bank-effect resistance/propulsion corrections.
- [ ] Validate resistance/powering against a named vessel's trial or towing-tank data.


## Near-1,000 DWT operating reference work package (2026-12-10)

- [x] Extract JICA Table 19.1.6 sea-river 1,000 DWT particulars, speed and two-engine power.
- [x] Extract JICA Table 19.1.7 registered 900–1,100 DWT vessel speed/power points.
- [x] Cross-identify MINH TUAN 02 with TRUNG NGHIA 02, IMO 8954178, as a general cargo ship built in 1998.
- [x] Add a DWT-versus-target-displacement feasibility gate to the design-envelope builder.
- [x] Preserve 8.8–10.0 kn and 300–331 kW as an observed comparison envelope, not a target requirement.
- [x] Integrate JICA observed 8.8–10.0 kn speed points and 300–331 kW near-1,000 DWT power references into the conditional Holtrop/B-series powering grid.
- [ ] Do not choose single/twin shaft or rudder architecture until a technical drawing or registry record confirms it.


## Conditional propeller powering work package (2026-12-10)

- [x] Implement a bisection solver for J from the required thrust, wake, thrust deduction and Wageningen K_T(J).
- [x] Calculate shaft RPM, torque, open-water power, delivered power and shaft power from K_Q(J).
- [x] Verify effective-thrust closure and power-balance identity with synthetic open-water curves.
- [x] Couple 3 Holtrop resistance scenarios, 45 propeller geometries, 3 wake priors and 3 thrust-deduction priors.
- [x] Compare candidate shaft power with the contextual JICA/VIWA engine-power bracket without treating it as target installed power.
- [ ] Inspect the generated 15,795-case powering report and narrow the candidate speed/propeller region.
- [ ] Add propeller diameter low/central/high sensitivity to the powering solver.
- [ ] Add engine/gearbox RPM and torque constraints when a target engine specification is available.
- [ ] Run a conditional single-screw MMG simulation using the median powering point, while preserving the full scenario ensemble.
- [ ] Confirm propulsion architecture and validate against a named vessel's trial/powering data.


## JICA speed/power integration into the powering envelope (2026-12-10)

- [x] Add JICA near-1,000 DWT speed points (8.8, 9.02, 9.2 and 10.0 kn) to the Holtrop/B-series powering grid.
- [x] Add a separate 408–450 CV (300.1–331.0 kW) near-1,000 DWT installed-power comparison band alongside the VIWA class bracket.
- [x] Preserve the distinction between engine count and shaft/propeller count.
- [x] Update the default powering grid from 9 to 13 speed points: 15,795 conditional operating cases.
- [ ] Review the generated 15,795-case report, identify the speed/propeller/power regions that remain feasible across low/median/high resistance and wake/thrust-deduction priors.
- [ ] Add low/central/high propeller diameter sensitivity to the powering solver.
- [ ] Add engine/gearbox RPM and torque constraints only when a target or reference engine map is available.
- [ ] Run a conditional single-screw MMG simulation using a clearly labelled median powering point, retaining the full scenario ensemble.


## Paired target MMG Y-beta model-form sensitivity (2026-12-10)

- [x] Add a separate conditional MMG branch that replaces only the kNN Y-beta sample with the published Yoshimura 2025 merchant even-keel formula.
- [x] Run paired 12-sample ensembles with the same seed and identical non-Y-beta inputs.
- [x] Verify propeller diameter, wake, thrust deduction, nominal shaft rate/power and rudder geometry are unchanged between branches.
- [x] Compare per-sample 35-degree turning, 10/10 and 20/20 zig-zag manoeuvring indices.
- [x] Commit the paired comparison summary and retain both coefficient branches without averaging.
- [ ] Expand paired sensitivity to additional formula-versus-kNN interaction terms only where the published formula definitions and coefficient bases can be mapped without ambiguity.
- [ ] Use target-specific zig-zag and turning data to discriminate the Y-beta model forms.


## Shallow-water resistance layer (2026-12-10)

- [x] Transcribe the Millward (D_k=0.644(H/T)^{-1.72}) correction as reproduced in Zhang et al. (2025), Eq. (6).
- [x] Implement a resistance-only increment (Delta R=R_FD_k) on top of the deep-water Holtrop-Mennen baseline.
- [x] Restrict the calculation to the source paper's H/T interval 1.2–19.3.
- [x] Generate separate freshwater (1,000 kg/m³) and seawater (1,025 kg/m³) sensitivity branches.
- [x] Add regression tests for the equation, depth trend, MMG R0' curve and validation bounds.
- [ ] Add depth-dependent hull derivatives and added masses from source-compatible captive tests.
- [ ] Add propeller/rudder shallow-water inflow corrections.
- [ ] Add dynamic squat, sinkage and trim coupling.
- [ ] Add bank forces and moments for a specified channel cross-section.
- [ ] Validate the complete shallow-water model on a target-like single-screw cargo vessel.

**Boundary:** the current implementation is a first-order resistance sensitivity only. It does not constitute a full shallow-water manoeuvring model.


## Target speed/power envelope (2026-12-10)

- [x] Couple 108-case Holtrop resistance, 45 Wageningen B-series propeller geometries, three wake fractions and three thrust-deduction correlations.
- [x] Solve 1,215 conditional propeller operating points at each speed with thrust balance and shaft power/RPM.
- [x] Add JICA near-1,000 DWT operating-speed points (8.8–10 kn) as comparison cases, not target requirements.
- [x] Establish 4.5 m/s (8.75 kn) as the current conditional nominal MMG speed; retain 9.2 kn reference and 10 kn stress cases.
- [x] Correct inland freshwater hydrostatic loading: same 1,000 t mass and hull form require T≈3.075 m at 1,000 kg/m³ versus 3.0 m at 1,025 kg/m³.
- [ ] Confirm target engine/gearbox map, propeller geometry and propulsion architecture from a real ship technical record.
- [ ] Re-run powering and MMG sensitivity with target-specific shaft/propeller/engine data.


## Shallow-water resistance coupled into conditional MMG (2026-12-10)

- [x] Add optional H/T input to the conditional single-screw MMG runner.
- [x] Replace the deep-water R0'(U) curve with a Holtrop-Mennen plus Millward friction-resistance curve when H/T is supplied.
- [x] Re-solve propeller RPM/power at each depth ratio to maintain the nominal 4.5 m/s speed.
- [x] Record H/T, water depth, Millward Dk, corrected resistance and shaft-power policy in the model report.
- [x] Add paired same-seed deep/shallow report comparison with sample identity checks and manoeuvre completion rates.
- [x] Add a GitHub Actions sweep for H/T = 19.3, 4.0, 3.0, 2.0, 1.5 and 1.2.
- [ ] Review the generated six-depth-ratio manoeuvring and shaft-power results.
- [ ] Add a fixed-deep-water-RPM branch to quantify speed loss under an engine/shaft constraint.
- [ ] Add shallow-water changes to sway/yaw derivatives and added masses only from a source with suitable validation.
- [ ] Add squat/UKC and bank effects as separate coupled models and validate against inland free-running data.

**Boundary:** the current Millward correction changes only frictional resistance. It does not make the 3-DOF MMG model a validated shallow-water manoeuvring model.
