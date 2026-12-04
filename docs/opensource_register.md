# Open-source reuse register

状态定义：

- `source-reviewed`：检查了仓库源码、API、依赖或许可证；不代表本地运行。
- `adapter-added`：项目中已存在适配器/包装器。
- `contract-tested`：本项目测试通过 fake/stub 后端，验证接口契约；不代表上游真实运行。
- `real-backend-integration-verified`：固定版本的真实上游包已安装，项目调用了真实上游算法，并通过对应的集成/基准验收；不等于上游完整测试套件全部通过，也不等于物理模型已验证。
- `reference-only`：仅作研究对照，不复制代码。
- `license-gated`：许可证或数据来源未核实，不拉取、不复制、不分发。

| 项目 | 固定版本/修订 | 许可证 | 项目用途 | 当前状态 |
|---|---|---|---|---|
| [pymaneuvering](https://github.com/nikpau/pymaneuvering) | v2.0.1, `fa732c558b6d2cbfced5583c60969140bfe4a630` | MIT | MMG 3DOF、Vessel.pstep、自定义船型及环境载荷接口 | real-backend-integration-verified；KVLCC2_L64 全套基准 + 10 条 ENC 航线基准跟踪 + 100 次 OFAT 鲁棒性仿真；目标船校准未完成 |
| [ShipMMG](https://github.com/ShipMMG/shipmmg) | 0.0.11, `b004dab9cbfcfd9543ad7e74b95570c6e8aa3c0e` | MIT | MMG 3DOF ODE 对照后端 | real-backend-integration-verified；KVLCC2_L64 基准；不等于目标船物理验证 |
| [NetworkX](https://github.com/networkx/networkx) | `pyproject.toml` 依赖范围；解析版本由 `uv.lock` 固定 | BSD-3-Clause | A*、Yen shortest_simple_paths、导航图 | real-backend-integration-verified：真实 ENC→ENU→occupancy→DiGraph + 10 条航向约束路线；10/10 KVLCC2_L64 基准路线通过首轮连续 MMG 跟踪筛选 |
| [COLAV Simulator](https://github.com/ntnu-itk-autonomous-ship-lab/colav-simulator) | 1.0.0, `a385e0fcbcf7b7de3edaada35d37dd63f2b027c2` | MIT | 多船仿真、ENC、IModel/IController/ICOLAV 接口 | real-backend-integration-verified：真实 Simulator.run() + KVLCC2_L64 MMG own-ship + 双船时序；正/负舵角与艏摇符号均通过；不是动态避碰验证 |
| [seacharts](https://github.com/trymte/seacharts) | 2.2.0, `97cf289fcb0e891c53e6507ecee9827ff3b7acb1` | MIT | COLAV 的海图/ENC 解析与几何分层 | real-backend-integration-verified：项目适配器真实读取 FileGDB 并输出 land/shore/depth geometries；其他 CRS/受限区图层待扩展 |
| [CORALL](https://github.com/Klins101/CORALL) | `0e302cfc73982b8efabff42ed3b58c5611f7f54a` | MIT | 风险评分基线；本项目有 SI 单位适配 | adapter-added; contract-tested；上游完整 Imazu 仿真未纳入主闭环 |
| [MPAPF](https://github.com/ZHIBO-HE/MPAPF-ship-collision-avoidance-method) | `fb8ecaafb4e1865b26e6de61793b756d9d6f943d` | MIT | MATLAB PSO-MPC/APF/COLREGs 对比 | source-reviewed；独立 runner；MATLAB 场景运行待验收 |
| [RLMPC](https://github.com/ntnu-itk-autonomous-ship-lab/rlmpc) | `73ef4b8cc3850a7a3b007ec14d18b962d134be34` | MIT | Acados NMPC/轨迹跟踪和防搁浅基线 | source-reviewed；独立 runner/factory；Acados 环境运行待验收 |
| [LangGraph](https://github.com/langchain-ai/langgraph) | `pyproject.toml` 范围；解析版本由 `uv.lock` 固定 | MIT | 三个专业 Agent 的共享状态工作流 | workflow source/路由测试存在；实际图编译与 LLM provider 待验收 |
| [Autonomous Ship Navigation](https://github.com/WilliamChidiac/automanous-ship-navigation) | `50070c7a8c05de129e33a5de1b74e5fbee0cbb26` | 未发现 LICENSE | Theta*/有限转向率 MPC 参考 | license-gated; reference-only；未复制代码 |
| [MARITIME-LLM-DATASET](https://github.com/papilipa666/MARITIME-LLM-DATASET) | 未固定 | 未核实 | MARTIAN 海事数据集参考 | license-gated；未拉取数据 |
| Kartverket `Sjøkart - Dybdedata`（Geonorge） | `More_og_Romsdal_utm33.gdb` fixture from pinned COLAV submodule | CC BY 4.0 | ENC depth-area/land/shore research fixture | source-reviewed；仅离线仿真；不是可直接用于航行的导航产品；需署名 Kartverket |
| Project `shipnav.geospatial` adapter | PR #1, branch `work/enc-enu-navigation-graph` | Project code | CRS/ENU conversion, depth masks, clearance, occupancy raster | real ENC integration verified in run `46568875038`; 118 tests passed with optional geospatial stack |
| Project `shipnav.global_planner.route_tracking` + MMG screen | PR #1, branch `work/enc-enu-navigation-graph` | Project code | Polyline look-ahead, real `pstep` route tracking, rudder/speed/yaw/cross-track and safe-water validation | real MMG integration verified in run `46572191483`; 10/10 static-chart benchmark candidates reached goal; not target-ship validation |
| Project `shipnav.experiments.geometry_metrics` | PR #1, branch `work/enc-enu-navigation-graph` | Project code | Signed safe-water clearance, chord outside length/depth, unsafe duration and first-violation timing; offline archived-trajectory enrichment | geometry regression tests cover polygon interiors/boundaries/exteriors, holes, MultiPolygon, short excursions and sampling convergence; derived from artifact `15462784121` without rerunning MMG |
| Project `shipnav.experiments.route_robustness` | PR #1, branch `work/enc-enu-navigation-graph` | Project code | One-factor speed/heading/controller sensitivity; per-route diagnostics, pass matrices and boundary refinement | real MMG integration verified in run `46598254923`; 270 `pstep` simulations across three campaigns, 209 feasible; deterministic OFAT benchmark only, not target-ship validation |
| Project `shipnav.speed_planner` | PR #1, branch `work/enc-enu-navigation-graph` | Project code | Metric route segmentation, curvature-proxy speed caps, acceleration/deceleration passes, ETA and relative energy proxy | real ENC speed-planning integration verified in run `46587332840`; 30 plans across 10 candidates and 3 objective preferences; not target-ship calibration |
| AI Captain | DOI 10.1016/j.oceaneng.2025.121988 | 论文 | 对话式任务规划研究参考 | 未核实官方可运行代码仓库 |

## MMG 真实后端运行证据

- 完整 KVLCC2_L64 双后端基准：[GitHub Actions run 45790660449](https://github.com/297947/autonomous-navigation/actions/runs/45790660449)，artifact `15101339292`（61 files / 30 PNG）。
- 该工作流安装固定版本的 pymaneuvering 和 ShipMMG，执行项目回归测试、真实后端直航/旋回/Z 型操纵积分、0.25 s/0.5 s 时间步长敏感性检查，并生成 CSV/JSON/PNG 实验产物。
- 当前主分支基础 CI：[run 45796524094](https://github.com/297947/autonomous-navigation/actions/runs/45796524094)，105 tests passed。
- 详细条件、数值和限制见 `docs/mmg_full_validation_report.md` 与 `docs/mmg_marin_reference_validation.md`。
- 连续 ENC 候选航线 MMG 跟踪筛选：[run 46572191483](https://github.com/297947/autonomous-navigation/actions/runs/46572191483)，artifact `15450528963`；固定 KVLCC2_L64、3.568 m/s 初速、0.5 s 步长下 10/10 候选到达目标，检查舵角/舵速/艏摇/船速/横向偏差和缓冲安全水域覆盖。
- MMG 航线鲁棒性 OFAT：[run 46576434915](https://github.com/297947/autonomous-navigation/actions/runs/46576434915)，artifact `15452123926`；100 次仿真，88 次通过。边界细化：[run 46579017290](https://github.com/297947/autonomous-navigation/actions/runs/46579017290)，artifact `15453564394`；新增 80 次仿真，64 次通过；-12.5° 为 10/10、-15° 为 1/10；Kp=0.65/0.70/0.75 分别为 7/10、8/10、8/10。
- ENC 分段航速规划：[run 46587332840](https://github.com/297947/autonomous-navigation/actions/runs/46587332840)，artifact `15457976446`；10 条真实 ENC 候选航线 × 3 种目标偏好，共 30 个速度计划；平均 ETA 603.7/728.8/822.3 s，平均相对能耗代理 6,141.9/4,088.0/3,179.0 等效距离米；非物理能耗。

以上状态只证明 KVLCC2 基准下真实上游算法被安装并运行。它不证明上游完整测试套件全部通过，也不证明模型已通过独立物理试验验证，更不证明论文目标船模型已建立。

## 真实上游运行升级规则

只有同时满足以下条件，才标记为 `real-backend-integration-verified`：

1. 固定并记录上游 commit/version 和许可证；
2. 在声明的 Python/OS 环境中安装真实上游包；
3. 本项目适配器实际调用真实上游算法，而非 fake/stub；
4. 完成该模块定义的集成验收并保存日志/实验结果；
5. 记录环境、输入工况、配置和产物链接。

若还要声称物理模型已验证，必须另有可信模型试验/海试数据、误差分析和参数不确定度评估。软件集成验证与物理验证分开管理。


## COLAV Simulator packaging finding

The first real integration installation reached the pinned COLAV source but failed while Hatchling built its wheel: the upstream `pyproject.toml` declares `only-include = ["colav_simulator"]` and also force-includes the same `colav_simulator` directory, causing `colav_simulator/__init__.py` to be added twice. The project does not patch upstream algorithm code. The upstream repository is a Git submodule pinned to the same commit. An auditable packaging-only patch removes the duplicate force-include entry before wheel building. The patched wheel installed successfully; real upstream Simulator.run() passed in run 45796524070 for both positive and negative rudder/yaw responses. Dynamic COLAV avoidance remains unverified.


## Project-owned ENC-to-navigation-graph integration evidence

- [GitHub Actions run 46568875038](https://github.com/297947/autonomous-navigation/actions/runs/46568875038), artifact `15449581018`, branch `work/enc-enu-navigation-graph` / [PR #1](https://github.com/297947/autonomous-navigation/pull/1).
- The workflow installed the pinned COLAV Simulator 1.0.0 and seacharts 2.2.0 stack, ran the complete optional-dependency test suite (**118 passed**), and executed the project adapter against the actual `More_og_Romsdal_utm33.gdb` FileGDB.
- Source CRS EPSG:25833 was validated. Chart geometries were transformed through WGS84/ECEF to local ENU. The 4.16 m draft + 2.0 m UKC test selected the 10 m seabed minimum-depth bin and used a 57.52 m circumscribed-hull clearance radius.
- The 50 m occupancy grid contained 6,562 free cells; the directed graph contained 6,562 nodes and 50,432 edges. Heading-constrained A* + Yen produced 10 distinct spatially loopless routes. Pairwise edge overlap ranged from 0.000 to 0.844 (mean 0.306).
- Every route centreline, original start/goal point and endpoint connector passed buffered-safe-water geometry coverage checks. Artifact outputs include route CSV, WGS84 GeoJSON, JSON metadata and a Kartverket-attributed PNG.
- Scope boundary: no restricted-area layer was available in the pinned seacharts supported-layer API; no tide, squat or dynamic UKC correction. The separate continuous MMG screen is a single-condition KVLCC2_L64 baseline only, not target-ship validation or dynamic avoidance. The ENC source is CC BY 4.0 and is not a navigation product.
## COLAV Simulator and ENC real-run evidence

- [COLAV Simulator + MMG dual-direction integration run 45796524070](https://github.com/297947/autonomous-navigation/actions/runs/45796524070), artifact `15105376533`.
- Python 3.11.9; COLAV Simulator 1.0.0; seacharts 2.2.0; pymaneuvering 2.0.1; KVLCC2_L64 own-ship; 40 s at 0.5 s; seed 42.
- Two head-on ENC scenarios completed with 80 own-ship and 80 target-ship records each. Initial headings 60° and 30° against the 45° nominal route produced the expected negative and positive rudder/yaw responses.
- The upstream target vessel remains a non-MMG model. The corrected artifact leaves target MMG-specific rudder/propeller columns blank.
- This is software integration and LOS reference-tracking evidence, not dynamic collision-avoidance, COLREGs, MPC or physical-model validation. KVLCC2_L64 is not the thesis target ship.

## Kartverket ENC test-data provenance

The initial geospatial integration fixture is `repos/colav-simulator/data/enc/More_og_Romsdal_utm33.gdb`, included by the pinned COLAV Simulator submodule. The upstream Seacharts documentation directs users to the Kartverket/Geonorge `Sjøkart - Dybdedata` dataset (metadata UUID `2751aacf-5472-4850-a208-3532a51c529a`). Geonorge lists the dataset under Creative Commons Attribution 4.0 International (CC BY 4.0). Attribute Kartverket and link the license when using derived map figures/data. The dataset is a source for official nautical products but is not itself a navigation product; it is used here only for offline research simulation.

Source links:
- [Geonorge dataset metadata](https://data.norge.no/nb/datasets/48cc18ef-1317-3ddd-9ca4-a06d8ffa0196/sjokart-dybdedata)
- [Geonorge metadata record](https://kartkatalog.geonorge.no/metadata/uuid/2751aacf-5472-4850-a208-3532a51c529a)
- [Creative Commons BY 4.0](https://creativecommons.org/licenses/by/4.0/)


## Three-campaign MMG robustness and geometry correction evidence

- [GitHub Actions run 46598254923](https://github.com/297947/autonomous-navigation/actions/runs/46598254923), artifact `15462784121`, contains the original 100-, 80- and 90-simulation OFAT campaigns.
- The campaigns were consolidated offline: 270 simulations, 209 feasible, 61 infeasible. Failure reasons are 45 cross-track-limit violations and 16 buffered-safe-water geometry violations.
- The 27 saved trajectory CSVs contain 398,173 recorded state points. Geometry was recomputed against the original pre-buffered `navigable_water_enu.wkb`; no MMG simulation was executed during this correction and the original artifact was not modified.
- The corrected global minimum signed clearance is -0.6920 m; maximum sampled excursion depth is 0.6920 m; observed outside chord length is 8.2051 m across 16 chord intervals; estimated outside duration is 2.8733 s.
- The old unsigned boundary-distance field is retained only as a legacy diagnostic. It is not a signed safety margin.
- Full definitions, candidate-level diagnostics, duplicate-condition accounting and limitations: [MMG fine-boundary and geometry-metric report](mmg_route_robustness_fine_boundary_report.md).


## Archived 270-condition downstream decision evidence

- [Offline downstream rebuild run 47051068216](https://github.com/297947/autonomous-navigation/actions/runs/47051068216), artifact `15693051340`.
- Source artifact: run `46598254923`, artifact `15462784121`; original campaign sizes 100 + 80 + 90 = 270.
- The rebuild reused 398,173 recorded trajectory state points, generated 30 speed plans and three Pareto route rankings, and recorded `mmg_simulations_executed: 0`.
- All 30 speed-plan rows carry 27/27 candidate robustness and geometry diagnostics.
- Pareto outputs preserve ETA, relative energy proxy, robustness pass rate, cross-track error, signed clearance, excursion length/depth/duration and graph cost as separate objectives; no weighted scalar score is introduced.
- No candidate passes all 27 OFAT conditions. This is deterministic benchmark screening evidence using KVLCC2_L64 and a static ENC fixture, not target-vessel validation or a navigation safety certificate.
- Detailed report: [270-condition downstream decision report](mmg_270_downstream_decision_report.md).


## Focused MMG heading/controller interaction evidence

- [GitHub Actions run 47052857320](https://github.com/297947/autonomous-navigation/actions/runs/47052857320), artifact `15693317750`.
- Executed 32 new real pymaneuvering 2.0.1 `pstep` simulations: 16 combined initial-heading-offset × Kp pairs on ENC candidates 2 and 3.
- No exact combined pair was repeated from the completed OFAT axes. Candidate 1 was not rerun.
- 2/32 simulations passed; 24 failed the 75 m cross-track limit and 6 left the pre-buffered safe-water geometry.
- The only passing pair was -12.5° / Kp=0.79. At -13.5° to -14.5°, all four tested gains exceeded the cross-track limit.
- Detailed outputs and limitations: [MMG heading/Kp interaction report](mmg_heading_kp_interaction_report.md).


## Six-run MMG heading/Kp boundary-refinement evidence

- [GitHub Actions run 47054912216](https://github.com/297947/autonomous-navigation/actions/runs/47054912216), artifact `15695170797`.
- Six new real pymaneuvering 2.0.1 `pstep` simulations, candidates 2 and 3, across three explicit heading/Kp pairs.
- All six passed. Maximum cross-track error 74.4835 m; minimum signed safe-water clearance +0.5558 m; no outside chord intervals.
- No pair was repeated from the previous 32-run interaction matrix or the 270-case OFAT campaigns.
- Local bracket at -12.5°: Kp 0.78 failed geometry, Kp 0.785 passed. At Kp=0.79: -13.0° passed, -13.5° failed cross-track.
- Detailed report: [MMG heading/Kp boundary refinement report](mmg_heading_kp_boundary_refinement_report.md).


## Hard-gate Pareto decision output

- [Offline rebuild run 47056554596](https://github.com/297947/autonomous-navigation/actions/runs/47056554596), artifact `15695083091`.
- Reused the original 270-case MMG artifact; `mmg_simulations_executed: 0`.
- All three time/balanced/energy Pareto outputs now include hard-gate acceptance status and failure reasons.
- All three outputs report no accepted candidates under the separate gates: 27/27 feasible conditions, maximum cross-track <=75 m, and no sampled safe-water excursion.
- This is a conservative benchmark screening result, not a real-vessel safety decision.


## Candidate 13 optimized-route and robustness evidence

- Geometry optimization screen: [run 47258991813](https://github.com/297947/autonomous-navigation/actions/runs/47258991813), artifact `15804188738`; three new turn/clearance-optimized routes, 3/3 nominal MMG passes.
- Candidate-13 robustness validation: [run 47259764821](https://github.com/297947/autonomous-navigation/actions/runs/47259764821), artifact `15806415285`; 26/26 unique configurations feasible, max cross-track 48.749 m, minimum signed clearance +206.627 m, no sampled excursion.
- Common-matrix comparison: [run 47261114903](https://github.com/297947/autonomous-navigation/actions/runs/47261114903), artifact `15806775703`; 11 routes × 26 unique configurations, 33 speed plans and three Pareto rankings, zero MMG runs in the comparison workflow.
- Candidate 13 is the only route passing all three hard gates in the eleven-route comparison.
- One exact duplicate nominal candidate-13 MMG call occurred between the initial screen and robustness campaign; the raw result rows were identical and the duplicate is not treated as independent evidence. The duplicate fine nominal in the original campaign design was skipped.
- Detailed report: [candidate 13 common-matrix comparison](mmg_route13_common_matrix_comparison_report.md).
