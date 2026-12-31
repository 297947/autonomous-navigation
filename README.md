# Ship Autonomous Navigation

基于大语言模型多智能体协同的大型船舶自主航行路径规划研究工程。

**当前版本：0.8.3。** 当前仓库已经包含双 MMG 后端适配与真实基准操纵试验、NetworkX 全局搜索、CPA/CORALL 风险基线、COLAV Simulator 结构适配器，以及三智能体工作流骨架。

> **研究软件，不是实船控制软件。** 所有输出仅用于离线研究仿真。LLM 不直接输出舵角或推进器控制指令；所有航线、轨迹和控制量都必须经过确定性约束与安全检查。

开发前请阅读[开发约束](AGENTS.md)、[当前主线与验收条件](docs/implementation_roadmap.md#active-stage)和[开发 SOP](docs/development_sop.md)。

## 1. 当前实现状态

| 模块 | 当前状态 | 尚未完成的关键工作 |
|---|---|---|
| MMG | pymaneuvering 2.0.1 与 ShipMMG 0.0.11 真实后端基准已通过；270 次 OFAT + 32 次新航向×Kp 交互仿真；已完成有符号几何指标和 270 条件整合 | 目标船参数辨识、执行器动态与物理验证 |
| 全局搜索 | 真实 ENC→ENU→occupancy→NetworkX 图、航向约束 A*/Yen、10 条候选航线连续 MMG 筛选；270 次 OFAT 已统一汇总；已完成 270 条件几何指标、航速规划和三种偏好的 Pareto 排序；另有 32 次新交互仿真 | 目标船参数、动态障碍与受限区数据 |
| 动态风险 | CPA/TCPA、CORALL 风险评分适配 | 目标船跟踪预测、完整 COLREGs 分类与规则约束 |
| 仿真 | COLAV Simulator 1.0.0 真实 `Simulator.run()` 双船/ENC 场景已通过；KVLCC2_L64 MMG 本船正、负舵角及艏摇响应均已验证 | 动态避碰、MPC、COLREGs、风流扰动闭环尚未完成 |
| MPC | MPCPlanner 接口 | CasADi + MMG 的真实 NMPC 求解器与独立安全验证 |
| 智能体 | [P8 离线三角色流程](docs/p8_coordination.md)、LangGraph、版本校验、P7 工具与失败回传 | 真实模型选型、中文语义增益与多智能体对照 |
| 航速决策 | 10 条 ENC 航线的分段速度规划；30 个 time/balanced/energy 计划已接入完整 27 条件鲁棒性与几何诊断 | 目标船速度/加速度标定、流速对地速耦合、推进功率/能耗物理模型 |
| 实验 | 270 次 OFAT + 32 次新交互仿真；398,173 个状态点几何后处理；30 个速度计划；三种 Pareto 排序；32 次交互结果矩阵；CSV/JSON/GeoJSON/PNG 输出 | 少量边界确认、目标船校准、推进能耗标定、全系统对照与消融实验 |

状态定义和证据见 [集成状态](docs/integration_status.md) 与 [开源复用登记](docs/opensource_register.md)。

## 2. 研究架构

- **任务理解与策略决策智能体**：将自然语言任务转换为经过 schema 校验的结构化任务配置。
- **全局航线规划智能体**：调用海图、航向约束 A*、Yen K、操纵可行性、航速与候选评价工具。
- **局部避碰与航线恢复智能体**：调用目标船预测、CPA/TCPA、COLREGs、MPC、安全校验和恢复状态机。
- **程序化协调器与共享状态**：负责任务版本、环境快照、消息路由、失败反馈和重规划触发。

LLM 负责语义理解、工具编排和反馈解释；路径搜索、船舶动力学、优化求解、碰撞检查及硬约束验证由确定性代码完成。

## 3. 目录结构

```text
configs/                 # 基准船/目标船参数、算法与场景配置
data/                    # 海图、参考试验、交通数据（大文件不提交 Git）
docs/                    # 架构、开源登记、参数来源、实验与验收报告
repos/                   # 固定 commit 的上游子模块/独立源码，不混入 src/
scripts/                 # 基准运行、上游拉取、实验分析
src/shipnav/
  agents/                # 三个专业智能体和 LangGraph 工作流
  coordination/          # 共享状态与重规划路由
  schemas/               # 任务、环境、船舶和规划结果 schema
  ship_model/            # MMG 后端适配、坐标转换
  simulation/            # 仿真接口与 COLAV 适配器
  geospatial/            # ENC/seacharts 适配、WGS84/ECEF/ENU、深度与占据栅格
  global_planner/        # A*、Yen、航向状态图、占据栅格
  local_planner/         # CPA、风险、COLREGs、MPC 接口、航线恢复
  experiments/           # 操纵指标与实验评价
tests/                   # 单元测试和接口契约测试
results/                 # 本地实验产物，不提交大体积输出
```

## 4. 环境与安装

推荐 Python 3.11。依赖按阶段安装，避免将 MATLAB、Acados、LLM 和所有可选依赖混进一个环境。

首次克隆必须初始化固定版本的 COLAV Simulator 上游子模块；已有工作区也需要执行：

```bash
git submodule update --init --recursive
python scripts/prepare_colav_upstream.py
```

该脚本只对 COLAV 上游 wheel 配置应用一个可审计的打包修正，不修改其算法源码。然后生成/更新依赖锁文件：

```bash
uv lock
```

安装核心开发环境：

```bash
uv sync --locked --extra dev
```

按需安装：

```bash
uv sync --locked --extra dev --extra agents
uv sync --locked --extra dev --extra pymaneuvering --extra shipmmg
uv sync --locked --extra dev --extra colav
uv sync --locked --extra dev --extra mpc-casadi
```

不要第一次执行 `uv sync --all-extras`。RLMPC/Acados 和 MPAPF/MATLAB 作为独立基线环境管理。COLAV Simulator 依赖要求 Python `>=3.10,<3.12`，项目统一使用 Python 3.11。

## 5. 本地基础检查

```bash
uv run pytest -q
uv run python scripts/run_demo.py
uv run python scripts/check_upstream_status.py
```

本地 fake/stub 测试只验证本项目接口契约，不等同于真实上游运行。真实上游 MMG 和 COLAV 运行证据见 [集成状态](docs/integration_status.md)：KVLCC2_L64 双后端操纵基准已通过；COLAV Simulator 的真实双船 ENC 场景已完成正、负舵角两方向响应验证。

## 6. MMG 基准验证

安装两个真实后端：

```bash
uv sync --locked --extra dev --extra pymaneuvering --extra shipmmg
```

检查 KVLCC2_L64 参数：

```bash
uv run python scripts/inspect_mmg_preset.py \
  --preset KVLCC2_L64 \
  --speed-mps 3.568 \
  --output results/mmg_validation/kvlcc2_l64_parameters.json
```

运行配对操纵试验示例：

```bash
uv run python scripts/run_mmg_comparison.py \
  --preset KVLCC2_L64 \
  --speed-mps 3.568 \
  --propeller-rps 3.41744 \
  --rudder-rate-deg-s 5.14296 \
  --rudder-substep-s 0.05 \
  --rudder-x-over-lpp -0.5 \
  --dt-s 0.25
```

当前完整 GitHub Actions 试验包含直航、35°旋回、10°/10° Z 型、0.25 s/0.5 s 时间步长敏感性检查，以及 CSV/JSON/PNG 产物。报告：[MMG 完整验证](docs/mmg_full_validation_report.md)。

**重要限制：** KVLCC2_L64 是 1:5 缩尺基准模型，不是论文千吨级目标船。当前报告验证的是 pinned upstream 后端的集成和基准试验执行；推进器自航平衡、舵面积定义、第二次 Z 型超调角与 MARIN 原始时序的差异仍需研究。不能据此声称目标船模型已验证，也不能将两套模型的 RMSE 当作物理精度排名。

## 7. COLAV + MMG 真实集成烟雾测试

安装 COLAV 可选依赖后，可运行固定版本的 COLAV Simulator + pymaneuvering MMG 场景。以下两组分别验证负舵/负艏摇和正舵/正艏摇：

```bash
uv sync --locked --extra dev --extra colav --extra pymaneuvering
uv run --locked python scripts/run_colav_mmg_smoke.py \
  --preset KVLCC2_L64 --speed-mps 3.568 --duration-s 40 --dt-s 0.5 \
  --seed 42 --initial-heading-deg 60 --expected-rudder-sign negative \
  --output-dir results/colav_mmg_smoke/negative_rudder

uv run --locked python scripts/run_colav_mmg_smoke.py \
  --preset KVLCC2_L64 --speed-mps 3.568 --duration-s 40 --dt-s 0.5 \
  --seed 42 --initial-heading-deg 30 --expected-rudder-sign positive \
  --output-dir results/colav_mmg_smoke/positive_rudder
```

该场景使用 COLAV 上游 `head_on.yaml` 和真实 ENC 数据；本船采用 KVLCC2_L64 MMG，目标船采用上游场景中的非 MMG 模型。当前验证的是 `Simulator.run()`、双执行器接口、LOS 名义航线跟踪以及两种舵角符号下的艏摇响应，不是动态避碰或 COLREGs 验证。证据：[Actions run 45796524070](https://github.com/297947/autonomous-navigation/actions/runs/45796524070)，artifact `15105376533`。

## 8. ENC → ENU → occupancy → A* + Yen 实际海图测试

安装固定版本的 COLAV/seacharts 可选依赖后，可直接运行项目自有的 ENC 地理处理和候选航线生成链路：

```bash
uv sync --locked --extra dev --extra colav
uv run --locked python scripts/run_enc_route_smoke.py \
  --scenario-file repos/colav-simulator/scenarios/head_on.yaml \
  --output-dir results/enc_route_smoke \
  --resolution-m 50 --k 10 \
  --min-diverse-candidates 2 --max-overlap-ratio 0.85
```

该脚本通过 seacharts 2.2.0 读取上游 COLAV 子模块中的 `More_og_Romsdal_utm33.gdb`，转换到局部 ENU，按海图最小水深等级建立安全水域，应用船体外接圆缓冲，构建 50 m occupancy grid 和 NetworkX 图，再执行航向约束 A* 与 Yen K。

真实运行证据：[GitHub Actions run 46568875038](https://github.com/297947/autonomous-navigation/actions/runs/46568875038)，artifact `15449581018`。本次得到 6,562 个可航行栅格/图节点、50,432 条有向边和 10 条不同的空间无环候选航线。候选路径均通过安全水域几何覆盖检查，端点连接段也经过独立检查。

**研究边界：** ENC 图层测试采用 KVLCC2_L64 的 64 m × 11.6 m 基准尺寸，不是论文目标船参数；海图采用 10 m 最小水深等级，测试吃水 4.16 m、UKC 2.0 m。该地理处理阶段不含潮位、动态 UKC、squat 和受限区数据层；连续 MMG 跟踪筛选在下一节单独执行。Kartverket 数据按 CC BY 4.0 署名，仅用于离线研究仿真，不是导航产品。

## 9. 连续 MMG 航线操纵可行性筛选

ENC 路线生成后，可使用固定版本的 pymaneuvering 2.0.1 `pstep` 对每条候选航线执行连续三自由度 MMG 仿真：

```bash
uv sync --locked --extra dev --extra colav --extra pymaneuvering
uv run --locked python scripts/run_mmg_route_feasibility.py \
  --enc-output-dir results/enc_route_smoke \
  --output-dir results/mmg_route_feasibility \
  --preset KVLCC2_L64 --speed-mps 3.568 --dt-s 0.5 \
  --max-duration-s 1200 --lookahead-m 150 \
  --max-cross-track-m 75 --max-candidates 10
```

该 runner 使用项目 `PymaneuveringAdapter.step()` 和真实 MMG `pstep`，配合确定性 LOS/look-ahead 航线跟踪控制器，并对舵角、舵速、艏摇角速度、船速、横向偏差和整个轨迹的缓冲安全水域覆盖进行检查。ENC runner 同时输出精确的局部 ENU WKB 安全水域几何，供连续轨迹检查复用。

真实运行：[GitHub Actions run 46572191483](https://github.com/297947/autonomous-navigation/actions/runs/46572191483)，artifact `15450528963`。本轮 KVLCC2_L64 基准工况下 10/10 条候选航线到达目标，且均未违反配置的硬约束。航线跟踪时间为 867–948.5 s，最大横向偏差为 40.4–62.2 m，最大艏摇角速度为 0.0201–0.0257 rad/s。

**边界：** 这是单一船型基准、单一航速、静态海图和基线控制器的首轮软件可行性筛选，不是目标船物理验证或动态避碰验证。KVLCC2_L64 不是论文目标船；尚未加入移动目标船、COLREGs、风流、潮位、squat、推进器动态或独立 NMPC。候选 2/3 的最小剩余缓冲几何裕度约 2.38 m，候选 5/6 短时触及 35°舵角上限，应在后续敏感性试验中重点检查。

## 10. MMG 航线鲁棒性敏感性实验

运行单因素控制变量（OFAT）实验，分别改变初始航速、初始航向和控制器增益，不构造未经控制的笛卡尔积：

```bash
uv sync --locked --extra dev --extra colav --extra pymaneuvering
uv run --locked python scripts/run_mmg_route_robustness.py --enc-output-dir results/enc_route_smoke --output-dir results/mmg_route_robustness --preset KVLCC2_L64 --base-speed-mps 3.568 --speeds-mps 2.8,3.568,4.2 --heading-offsets-deg=-15,-10,0,10,15 --controller-profiles baseline,low_heading_gain,high_heading_gain,high_yaw_damping --dt-s 0.5 --max-duration-s 1200 --max-candidates 10
```

本轮共 10 个工况 × 10 条候选航线 = 100 次真实 pymaneuvering 2.0.1 pstep 仿真，通过 88 次（88%）。速度 2.8/3.568/4.2 m/s 均为 10/10 通过；初始航向 -15° 为 1/10，-10°、+10°、+15° 均为 10/10；控制器 Kp=0.6 为 7/10，Kp=1.0 与 Kd=2.0 均为 10/10。没有候选航线通过全部 10 个工况。

失效集中在两个条件：-15° 初始航向偏差导致 9 条路线横向误差达到 76.37 m，超过 75 m 限值；Kp=0.6 导致候选 1–3 越出缓冲安全水域。进一步 8 工况 × 10 航线的边界细化实验发现：-12.5° 时 10/10 通过，-15° 时 1/10 通过；Kp=0.65/0.70/0.75 分别通过 7/10、8/10、8/10。候选 2、3 在 Kp≤0.75 时持续越界。报告：[首轮鲁棒性报告](docs/mmg_route_robustness_report.md) 和 [边界细化报告](docs/mmg_route_robustness_refinement_report.md)。

**研究边界：** 两轮共 180 次确定性 OFAT 仿真，152 次通过；边界细化轮采用 1,500 s 上限。航向失效区间已缩小到 -12.5° 至 -15°，控制器增益失效区间因候选航线而异。仍未加入随机海况、目标船、COLREGs、风流、潮位、squat 或真实执行器辨识。结果不是目标船物理验证或实船安全证明。

## 11. 分段航速规划与 ETA / 能耗代理

对真实 ENC 生成的 10 条候选航线运行确定性分段航速规划基线：

```bash
uv sync --locked --extra dev --extra colav --extra pymaneuvering
uv run --locked python scripts/run_speed_planning.py \
  --route-points-csv results/enc_route_smoke/route_points.csv \
  --output-dir results/speed_planning \
  --objectives time,balanced,energy \
  --robustness-candidate-csv results/mmg_route_robustness_combined/combined_robustness_by_candidate.csv \
  --deadline-s 1800 --start-speed-mps 3.568 --terminal-speed-mps 0
```

该模块将每条航线拆分为 45 个米制航段，依据离散转向角和邻接航段长度计算曲率代理，再通过横向加速度、艏摇角速度、速度上下限和前/后向加减速传播生成节点速度。对 1.0/0.9/0.8/0.7 四种速度缩放进行确定性搜索，比较时间优先、平衡和能耗代理优先方案。上一阶段 18 个 OFAT 工况的候选通过率单独输出，不混入速度目标函数。

真实运行：[GitHub Actions run 46587332840](https://github.com/297947/autonomous-navigation/actions/runs/46587332840)，artifact `15457976446`。10 条候选路线共生成 30 个速度计划。时间优先方案平均 ETA 603.7 s；平衡方案平均 ETA 728.8 s；能耗代理优先方案平均 ETA 822.3 s。对应平均相对能耗代理分别为 6,141.9 m、4,088.0 m 和 3,179.0 m。三种方案均满足本次配置的速度、加减速、横向加速度和艏摇角速度约束，且 1,800 s deadline 均有正裕度。

**研究边界：** 曲率、加速度和艏摇限制是明确记录的规划假设，尚未用论文目标船参数标定。ETA 使用航点速度间的分段恒加速度近似。相对能耗代理基于积分 v² ds，仅在阻力/推进效率系数近似恒定时用于相对比较，不是轴功率、燃油或 kWh。当前未加入流速对地速换算、潮位、squat 和推进器功率曲线。完整报告：[分段航速规划报告](docs/speed_planning_report.md)。

## 12. 开发主线与早期实施记录

本轮开发以[路线图顶部的当前主线](docs/implementation_roadmap.md#active-stage)为准。以下为早期计划和完成记录，仅供追溯。

1. 工程基线、依赖锁定和状态文档统一（已完成）；
2. COLAV Simulator 真实端到端运行与双方向舵角响应验证（已完成）；
3. ENC/海图到可航行栅格与 NetworkX 图、航向约束 A* + Yen K（已完成）；
4. 10 条候选航线连续 MMG 筛选及三轮 270 次 OFAT 鲁棒性实验（已完成）；
5. 有符号几何指标修正与 270 次实验离线整合（已完成，未重跑 MMG）；
6. 30 个分段航速计划及三种偏好的 Pareto 航线排序（已完成）；
7. 32 次候选 2、3 航向偏差 × Kp 交互实验（已完成，未重复 OFAT 点）；
8. 进一步用少量新点确认 -12.5° 附近的 Kp 与航向边界；
9. 标定论文目标船 MMG、执行器和速度/能耗参数；
10. 完成目标船预测、CPA/TCPA、COLREGs、MPC 与独立安全校验；
11. 开展对照、消融和综合实验。

每一阶段必须有可复现输入、验收指标和失败回退；如果实验暴露新问题，允许调整算法与架构。

## 13. 开源复用与许可证

1. 上游仓库固定 commit，并保留原始 LICENSE。
2. 上游源码放在 `repos/`，本项目只在 `src/` 中维护适配器和研究代码。
3. 每项算法记录来源、许可证、版本、运行命令和验证状态。
4. 无许可证或来源不清的代码/数据不复制、不分发。
5. 区分 source-reviewed、adapter-added、contract-tested 和 real-backend-integration-verified。
6. 详细登记见 [opensource_register.md](docs/opensource_register.md)。

## 14. 研究边界

本项目面向离线研究仿真。任何规划/控制算法都必须经过适用的船舶动力学、执行器、海图和碰撞约束检查。不得将仿真通过、单元测试通过或 LLM 生成结果解释为实船适航、安全或法规符合性认证。


## 15. MMG 鲁棒性几何指标修正与 270 次实验整合

三轮真实 pymaneuvering OFAT campaign 已完成：100 + 80 + 90 = 270 次仿真，209 次通过（77.41%）。此通过率仅是确定性实验矩阵的描述性汇总，不是实船成功概率。

已新增有符号安全裕度：安全水域内部为正、边界为零、外部为负；并输出最大越界深度、观测区间累计越界线段长度、越界线段数、估计越界持续时间、首次越界时刻和内部采样点最小边界距离。原来的无符号 `min_buffer_margin_m` 仅保留为历史兼容诊断，不再用作安全判据。

本次几何修正直接复用 Artifact `15462784121` 中的原始轨迹和已做船体缓冲的 ENC WKB，没有重新运行 270 次 MMG 仿真。全局最小有符号安全裕度为 -0.692 m，最大越界深度为 0.692 m；总计识别出 16 个越界线段。详细定义、逐航线统计和局限见 [MMG 细边界与几何指标报告](docs/mmg_route_robustness_fine_boundary_report.md)。

PR 检查只运行轻量几何回归测试；完整 270 次真实 MMG campaign 需在手动工作流中显式启用，避免每次 PR 更新重复消耗仿真算力。


## 16. 270 条件航速规划与 Pareto 排序

已从原始 MMG Artifact `15462784121` 离线重建三种速度偏好下的 30 个计划，并生成 time、balanced、energy 三组 Pareto 排序。下游工作流 [run 47051068216](https://github.com/297947/autonomous-navigation/actions/runs/47051068216)，artifact `15693051340`；本次没有重跑 MMG，`mmg_simulations_executed=0`。

| 偏好 | 平均 ETA | 平均相对能耗代理 |
|---|---:|---:|
| 时间优先 | 603.739 s | 6,141.896 等效距离米 |
| 平衡策略 | 728.841 s | 4,087.977 等效距离米 |
| 能耗优先 | 822.264 s | 3,179.031 等效距离米 |

30 个计划均关联 27 条件鲁棒性通过率及有符号几何指标。Pareto 排序保留 ETA、相对能耗、通过率、横向偏差、越界长度、越界深度、越界时间和有效安全裕度等独立目标，不使用未经论证的加权总分。

**当前没有候选航线通过全部 27 个工况。** 候选 1 通过率最高（25/27），但存在两次水域越界；候选 4–10 没有记录到水域越界，但部分工况横向偏差超过 75 m。Pareto 第一层不代表安全验收。详细结果见 [270 条件下游决策报告](docs/mmg_270_downstream_decision_report.md)。


## 17. 航向偏差 × Kp 交互实验（32 次新仿真）

已针对候选航线 2、3 执行 16 组航向偏差 × 控制增益组合，共 32 次真实 MMG 仿真。所有组合均为此前 OFAT 中未出现的成对工况，没有重复 270 次已完成实验。

结果为 2/32 通过（6.25%）：唯一通过组合为初始航向偏差 -12.5°、Kp=0.79；其余失败中，6 次为安全水域越界，24 次为横向偏差超限。-13.5° 至 -14.5° 在四个 Kp 值下均超过 75 m 横向偏差限制。

详细结果见 [MMG 航向与 Kp 交互实验报告](docs/mmg_heading_kp_interaction_report.md)。本实验仍是 KVLCC2_L64 静态海图基准，不构成目标船物理验证或实船安全认证。


## 18. 航向 × Kp 局部边界细化（新增 6 次仿真）

在此前 32 次候选 2/3 交互实验后，又只补跑了三个此前未测试的组合：(-12.5°, Kp=0.785)、(-12.75°, Kp=0.79)、(-13.0°, Kp=0.79)，每个组合分别测试候选 2、3，共 6 次真实 MMG 仿真。

**结果：6/6 通过。**

- 三个组合均使候选 2、3 到达目标。
- 最大横向偏差 74.4835 m，低于 75 m 限制。
- 最小有符号安全裕度 +0.5558 m。
- 没有越界线段、越界长度或越界持续时间。
- 没有重复 32 次交互矩阵或原有 270 次 OFAT 的实验组合。

局部边界现已收窄：-12.5° 时 Kp 通过阈值位于 0.78 与 0.785 之间；Kp=0.79 时航向偏差通过边界位于 -13.0° 与 -13.5° 之间。该结论仅适用于当前 KVLCC2_L64 基准条件，不是通用控制器阈值。

详见 [MMG 航向 × Kp 局部边界细化报告](docs/mmg_heading_kp_boundary_refinement_report.md)，实验记录：[run 47054912216](https://github.com/297947/autonomous-navigation/actions/runs/47054912216)，artifact `15695170797`。


## 19. 航线硬性验收门槛（与 Pareto 排序分离）

Pareto 第一层只表示多目标非支配，不等于航线通过安全验收。排序器现在另外输出 `hard_gate_accepted` 和 `hard_gate_failure_reasons`，独立检查：

1. 27 个已记录工况全部通过；
2. 最大横向偏差不超过 75 m；
3. 27 个工况均未发生缓冲安全水域越界。

按现有 270 次 OFAT 数据，**10 条候选航线均未通过全部硬门槛**：候选 1 横向偏差合格但有两次水域越界；候选 4–10 没有记录到水域越界，但部分工况横向偏差超限；候选 2、3 两类问题均存在。因此目前没有可接受航线，Pareto 排名只能用于后续研究比较，不能直接作为航线放行依据。


硬门槛字段已在三套排序输出中验证：[run 47056554596](https://github.com/297947/autonomous-navigation/actions/runs/47056554596)，artifact `15695083091`。time、balanced、energy 三套结果均包含 `hard_gate_accepted` 与失败原因；三套均没有通过全部硬门槛的候选航线。本次仍是归档数据离线重建，未运行 MMG。


## 20. 新路线几何优化与 26 工况验收：候选 13

基于原始 ENC 已缓冲安全水域，新增转向惩罚与边界距离惩罚，生成候选 11、12、13。三条新路线名义 MMG 工况均通过，其中候选 13 的名义横向偏差为 33.644 m，轨迹最小有符号安全裕度为 +211.997 m。

随后对候选 13 执行 26 个唯一工况配置验证：**26/26 通过**，最大横向偏差 48.749 m，最小有符号安全裕度 +206.627 m，未记录任何安全水域越界。与原来的 10 条航线在相同 26 工况上合并比较后，候选 13 是唯一同时满足三项硬门槛的路线：
- 全部 26 个唯一工况通过；
- 最大横向偏差不超过 75 m；
- 无采样安全水域越界。

三种速度偏好均生成候选 13 航速计划，三套 Pareto 排序均将候选 13 排在第一优先级，且硬门槛接受名单均只有候选 13。

**算力说明：** 原 270 次 OFAT、32 次交互和 6 次边界细化均未重跑。候选 13 的 26 次鲁棒性运行中有一次与此前名义筛选完全重复，已核验两次原始结果一致，不作为独立工况证据；原始三轮矩阵中另一条完全重复的 fine nominal 也已排除。共同矩阵比较工作流没有执行 MMG。

详细报告：[候选 13 的共同 26 工况对比报告](docs/mmg_route13_common_matrix_comparison_report.md)。实验记录：[26 工况验证](https://github.com/297947/autonomous-navigation/actions/runs/47259764821)、[共同矩阵离线比较](https://github.com/297947/autonomous-navigation/actions/runs/47261114903)。

