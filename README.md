# Ship Autonomous Navigation

基于大语言模型多智能体协同的大型船舶自主航行路径规划研究工程。

**当前版本：0.8.0。** 本版本包含任务/导航数据结构、NetworkX 全局规划、航向状态搜索、CPA 与 CORALL 风险基线、双 MMG 后端适配、COLAV Simulator 模型/控制器/规划器接口，以及 LangGraph 工作流骨架。

> 重要：这是研究仿真工程，不是实船控制软件。上游源码已通过连接的 GitHub 文件接口核对版本、API 和许可证，但当前执行环境无法下载/安装上游包。此前基线的 55 项测试通过；本轮新增的参数映射和操纵指标测试尚待在目标 Python 3.11 环境重跑。上游真实运行尚未验收。

## 1. 研究模块映射

| 论文研究内容 | 工程模块 | 代码来源/接入方式 |
|---|---|---|
| 航行任务语义理解与动态约束建模 | `agents/task_agent.py`、`schemas/task.py` | LangGraph、Pydantic、LLM 结构化输出 |
| 多候选航线生成与航行策略决策 | `global_planner/`、`ship_model/` | NetworkX A*/Yen、航向状态图、ShipMMG、pymaneuvering |
| 动态避碰与多智能体协同重规划 | `local_planner/`、`simulation/`、`agents/` | CPA、COLREGs 接口、MPC/NMPC 接口、COLAV Simulator、LangGraph |
| 仿真与实验 | `simulation/`、`experiments/` | COLAV Simulator 适配、CORALL/MPAPF/RLMPC 独立基线 |

## 2. 目录结构

```text
ship-autonomous-navigation/
├── configs/                 # 默认参数、目标船参数模板、上游版本清单
├── docs/                    # 架构、开源登记、许可证、验证报告
├── repos/                   # 拉取的原始上游仓库（不混入本项目源码）
├── scripts/                 # 上游拉取、状态检查、基线运行和 smoke tests
├── src/shipnav/
│   ├── agents/               # 三个专业智能体及 LangGraph 工作流
│   ├── coordination/         # 共享状态、协同决策和重规划路由
│   ├── experiments/          # 实验评价指标
│   ├── global_planner/       # A*、Yen K、航向状态图、航线差异性
│   ├── local_planner/        # CPA、风险基线、COLAV/RLMPC/MPC 接口
│   ├── schemas/              # 任务、船舶状态、规划结果等数据结构
│   ├── ship_model/           # ShipMMG/pymaneuvering 适配器、坐标变换
│   └── simulation/           # COLAV Simulator IModel/IController/ICOLAV 适配器
└── tests/                    # 单元测试和接口契约测试
```

## 3. 安装

推荐 Python 3.11。

```bash
uv python install 3.11
uv sync --extra dev
```

按阶段安装可选依赖：

```bash
uv sync --extra dev --extra agents
uv sync --extra dev --extra shipmmg
uv sync --extra dev --extra pymaneuvering
uv sync --extra dev --extra colav
```

不要第一次就执行 `uv sync --all-extras`。CORALL、RLMPC 和 MATLAB MPAPF 保持独立环境/运行时。COLAV Simulator 要求 Python `>=3.10,<3.12`，所以使用 Python 3.11；RLMPC 还依赖 Acados、CasADi、RRT Rust bindings 和 PyTorch，建议按其官方 `install_project.sh` 建立隔离环境。

## 4. 运行本地测试

```bash
pytest
python scripts/run_demo.py
python scripts/check_upstream_status.py
```

本地适配器测试使用 fake backend 检查数据结构、单位和接口契约。它们不代替真实上游测试。

## 5. 上游项目拉取与验证

先预览，再拉取许可证已核实且固定 commit 的仓库：

```bash
python scripts/fetch_upstreams.py --dry-run
python scripts/fetch_upstreams.py
python scripts/check_upstream_status.py
```

实际拉取记录会写入 `docs/upstream-lock.json`。脚本会检查 commit 与 LICENSE 文件。未取得许可证或来源不明确的项目不会被拉取。各项目的独立安装命令见 `docs/upstream_installation.md`。

## 6. 船舶参数与模型选择

`configs/ship_parameters.example.yaml` 只列出参数字段，不提供虚构的目标船参数。

- `KVLCC2_L64` 是 64 m、1:5 比例的模型船；`KVLCC2_FULL` 是 320 m 全尺度 KVLCC2 基准船。二者都不是论文中的千吨级目标船。
- pymaneuvering 必须显式选择 benchmark preset，或通过完整 `MMGVessel` 参数/目标船标定参数构造。
- ShipMMG 需要完整的基本参数和操纵导数，当前 adapter 对外部风流扰动明确报错，不会静默忽略。
- COLAV MMG 模型接入必须显式给出目标船几何、速度上限和转艏角速度上限。

参数来源和验证要求见 `docs/mmg_parameter_provenance.md`。

### 阶段 1：双 MMG 后端操纵验证

先检查上游 benchmark 参数，避免在未核对船型尺度和水动力参数前直接运行长时间试验：

```bash
python scripts/inspect_mmg_preset.py --preset KVLCC2_L64 --speed-mps 3.568 --output results/mmg_validation/kvlcc2_l64_parameters.json
```

如果已有明确的参考航速工况，可附加 `--speed-mps`，脚本会输出 pymaneuvering 的螺旋桨转速平衡估计和纵向加速度残差。

安装两个上游依赖：

```bash
uv sync --extra dev --extra pymaneuvering --extra shipmmg
```

使用同一个 KVLCC2 benchmark 参数对象进行双后端对照。对照 MARIN 15.5 kn 参考工况时，使用 L64 尺度输入和有限舵速：

```bash
python scripts/run_mmg_comparison.py --preset KVLCC2_L64 --speed-mps 3.568 --propeller-rps 3.41744 --rudder-rate-deg-s 5.14296 --rudder-substep-s 0.05 --rudder-x-over-lpp -0.5 --dt-s 0.25
```

脚本运行直航、35°旋回和 10°/10° Z 型试验。ShipMMG 的 x_R 不在 pymaneuvering MMGVessel 参数字段中，但当前 pymaneuvering 偏航力矩方程硬编码了 x_R/Lpp=-0.5；基准脚本显式传入该值。若目标船的舵纵向位置不同，pymaneuvering 需要修改上游方程或更换后端，不能只改参数表。直航/旋回及一组 Z 型配对试验向两个后端回放相同舵角/螺旋桨输入；另对两个后端分别运行独立阈值触发 Z 型试验，计算各自超调角。输出 CSV、操纵指标和配对轨迹 RMSE。每次实验目录根据完整参数生成唯一摘要；相同配置重复运行需要显式传入 `--overwrite` 才会覆盖。两套 MMG 方程形式不同，RMSE 仅用于差异诊断，不代表模型正确性排序。

运行结束后可用 plot_mmg_comparison.py 绘制 ENU 航迹、航向、纵向速度、艏摇角速度和舵角曲线。执行：uv sync --extra visualization；python scripts/plot_mmg_comparison.py --run-dir results/mmg_validation/<run_tag>。完整验收步骤和指标见 [MMG 阶段 1 协议](docs/mmg_stage1_protocol.md)。KVLCC2 的 MARIN 15.5 kn 参考工况与 1:5 L64 尺度换算，以及 MARIN RPM 与上游预设平衡转速的差异，见 [KVLCC2 reference data](docs/mmg_reference_data.md)。完整操纵结果由 `scripts/validate_mmg_benchmark.py` 自动检查 90°/180° 旋回指标及 Z 型舵角反转次数；完整工作流还会自动比较 0.25 s 和 0.5 s 积分步长。GitHub Actions 中的 `MMG upstream integration` 会自动执行短时真实积分；`MMG full benchmark validation` 在相关 MMG 代码变更时自动运行，也可手动运行完整操纵试验并检查 90°/180° 旋回与 Z 型舵角反转。KVLCC2 验证仍不代表论文目标船已验证。

## 7. 坐标与单位约定

项目内部统一使用局部 ENU：x=East、y=North，位置 m；航向从 East 轴逆时针计，单位 rad；sway 正方向为左舷；yaw rate 正方向为逆时针。速度 m/s、时间 s。

COLAV Simulator 和 pymaneuvering 使用 NE 排列及相反的 sway/yaw 符号，必须经过适配器转换。不得在不同坐标约定之间直接传递裸数组。

## 8. 开源复用原则

1. `repos/` 保存原始上游仓库，保留 Git 历史和 LICENSE。
2. `src/` 只保存本项目的适配器、接口和研究方法代码。
3. 记录上游 URL、许可证、commit hash、运行命令和验证结果。
4. 无许可证或许可证不明确的代码不复制、不集成。
5. 未在目标环境实际运行的上游项目标记为“待验证”。
6. 运动计算、碰撞检查和硬约束校验由确定性模块完成；LLM 负责语义理解、工具编排和反馈解释。

## 9. 当前边界

目前 NetworkX 算法、CPA、风险评分、航向状态图、任务 schema 和本地协同路由已通过测试；MMG 与 COLAV 接口已建立。真正的 MMG 模型参数校准、完整 MPC 求解器、COLAV ENC 场景端到端运行，以及 LangGraph 实际图编译，仍需在 Python 3.11 开发环境中安装上游依赖并完成验证。
