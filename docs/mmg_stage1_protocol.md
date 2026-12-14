# MMG 阶段 1：基准操纵试验与双后端对照协议

## 1. 目的

本阶段验证项目中的两套 MMG 后端是否能按预期执行 3-DOF 船舶操纵仿真：

- pymaneuvering v2.0.1：主后端候选，提供 `Vessel.pstep()`、风流和浅水输入。
- ShipMMG 0.0.11：独立 MMG 实现，作为交叉实现比较。

本阶段只验证软件接口和基准船操纵响应，不得把 KVLCC2 参数当作论文中典型千吨级目标船的参数。

## 2. 为什么要进行同船参数映射

不能直接拿 pymaneuvering 的 KVLCC2_FULL 与 ShipMMG 测试中的 KVLCC2_L7 或 KVLCC2_L64 曲线做数值差异比较，因为船长、尺度、速度和时间尺度不同。

`ShipMMGAdapter.from_pymaneuvering_adapter()` 从同一个 pymaneuvering `MMGVessel` 对象构造 ShipMMG 的 `Mmg3DofBasicParams` 和 `Mmg3DofManeuveringParams`，统一主尺度、质量、附加质量、惯性矩、舵/推进器几何和 MMG 水动力导数，再使用相同初始状态、螺旋桨转速、舵角时间序列和采样间隔运行两个后端。

这属于**同参数输入下的跨实现对照**，不是要求两者轨迹完全相同。两者仍有模型形式差异：

- pymaneuvering 支持可选的 C1/C2 动态伴流修正，ShipMMG 使用其自身的指数伴流表达式；
- pymaneuvering 提供风、流和浅水修正输入，当前 ShipMMG 适配器不传递这些外力；
- 两个项目的 3-DOF 方程细节和数值积分方法不同；
- pymaneuvering 的 `pstep` 使用显式速度步进及位置梯形更新；ShipMMG 使用 SciPy `solve_ivp`。

因此，RMSE 是实现差异诊断指标，不能单独据此认定哪一个模型更准确。

## 3. 环境

主项目目标 Python 3.11。先安装两个可选依赖：

```bash
uv sync --extra dev --extra pymaneuvering --extra shipmmg
```

在 GitHub 仓库的 Actions 中有两种执行方式：`MMG upstream integration` 自动运行短时真实积分 smoke test；`MMG full benchmark validation` 手动运行完整直航、旋回和 Z 型试验，默认积分/输出步长为 0.25 s，并自动补跑 0.5 s 时间步敏感性工况，直航、旋回和 Z 型时长分别为 120 s、600 s 和 800 s。完整 workflow 会检查两个后端是否到达 90°/180° 旋回指标，并且各自至少发生两次 Z 型舵角反转，然后上传 CSV/JSON/PNG artifact。若未达到，延长 workflow 输入时长后重跑。\n\n检查上游导入并记录基准参数：

```bash
python -c "from pymaneuvering import Vessel, VTYPE; print(Vessel(new_from=VTYPE.KVLCC2_FULL))"
python -c "from shipmmg.mmg_3dof import simulate_mmg_3dof; print('ShipMMG import OK')"
python scripts/inspect_mmg_preset.py --preset KVLCC2_FULL --output results/mmg_validation/kvlcc2_full_parameters.json
```

选定并记录一个有来源的参考航速后，先运行短时 pymaneuvering 单步 smoke test：

```bash
python scripts/smoke_test_pymaneuvering.py --preset KVLCC2_FULL --speed-mps SPEED_VALUE --dt-s 0.5 --steps 10
```

SPEED_VALUE 必须替换成有出处的工况值；脚本不再设置任意默认航速。

如果在 Windows 上运行，请确保 SciPy、NumPy 和 ShipMMG 的依赖安装完成。正式实验推荐 Ubuntu 22.04/24.04 + Python 3.11。

## 4. 运行双后端同参数对照

默认使用 KVLCC2_FULL 基准船：

```bash
python scripts/run_mmg_comparison.py \
  --preset KVLCC2_FULL \
  --speed-mps <reference_speed_mps> \
  --rudder-x-over-lpp -0.5 \
  --dt-s 1.0 \
  --output-dir results/mmg_validation
```

必须显式指定初始航速 `--speed-mps`，使试验工况有明确来源；螺旋桨转速默认由 pymaneuvering 的 `nps_from_u()` 根据该速度估算，也可以通过 `--propeller-rps` 显式指定。每次运行都会记录该 nps 下 pymaneuvering 的初始纵向加速度残差；该残差只说明 pymaneuvering 自身的初始平衡程度，不代表 ShipMMG 在相同 nps 下也处于平衡。对照 MARIN KVLCC2 自由航行基准时，应显式传入按 Froude 相似换算的模型试验螺旋桨转速；同时记录初始纵向加速度残差。`nps_from_u()` 只作为当前上游参数集的自平衡诊断，不应替代来源明确的试验 RPM。ShipMMG 还需要 x_R，而 pymaneuvering 的 MMGVessel 没有该字段；因此 `--rudder-x-over-lpp` 必须作为独立假设记录。默认值 -0.5 同时复现当前 pymaneuvering 偏航力矩方程中硬编码的 x_R=-0.5*Lpp，并与 ShipMMG 自身 KVLCC2 示例一致。配对适配器拒绝其他 x_R/Lpp，以避免两套模型使用不同舵力矩臂；若目标船的实际舵纵向位置不同，必须先修改/验证 pymaneuvering 上游方程或更换主模型。不得把未注明来源的默认航速作为论文工况。 命令中的 `<reference_speed_mps>` 和 `<reference_model_speed_mps>` 是占位符，执行前必须替换为已选定并记录来源的数值，不能原样复制尖括号。 输出目录名包含所有影响结果的试验输入及配置摘要哈希（包括各操纵时长和舵角），不同工况不会相互覆盖。相同配置的目录已存在时，脚本默认拒绝覆盖；只有显式添加 `--overwrite` 才会删除并重建该次实验目录。建议至少用 `dt=1.0 s`、`0.5 s` 和 `0.25 s` 做步长敏感性检查，再确定用于正式实验的积分步长。

在运行真实 ShipMMG smoke test 前，先执行目标船参数/来源预检：

```bash
python scripts/validate_target_vessel_parameters.py --config configs/ship_parameters.yaml --json-out results/target_vessel_parameter_preflight.json
```

只有当结果为 `parameterized_not_physically_validated` 时，才进入参数化模型的后端 smoke test；该状态仍不代表物理验证通过。完整的目标船资料要求和识别步骤见 `docs/target_vessel_parameter_identification_protocol.md`。

若要单独测试 ShipMMG 自定义参数接口，先从 configs/ship_parameters.example.yaml 复制并填写完整的主尺度、质量/惯性、舵/推进器参数、水动力导数、坐标约定、水密度，以及与 `x_R`、`L_pp` 一致的 `shipmmg_x_R_over_Lpp`，再运行：

```bash
python scripts/smoke_test_shipmmg.py --config configs/ship_parameters.yaml --speed-mps SPEED_VALUE --propeller-rps NPS_VALUE
```

此命令适用于已有独立 ShipMMG 参数集的场景。若需要对比同一个 pymaneuvering preset，优先使用上面的 run_mmg_comparison.py，由适配器从同一个船舶参数对象映射 ShipMMG 参数。

运行缩尺 KVLCC2_L64：

```bash
python scripts/run_mmg_comparison.py --preset KVLCC2_L64 --speed-mps <reference_model_speed_mps>
```

与 MARIN KVLCC2 15.5 kn 自由航行基准对照时，优先按 [KVLCC2 参考工况与尺度换算](mmg_reference_data.md) 使用 L64 工况：U=3.56797 m/s、n=3.41744 rps、舵机速率=5.14296 deg/s。脚本通过 `--rudder-rate-deg-s` 和 `--rudder-substep-s` 对有限舵速建模；不提供舵速时才使用理想瞬时舵机。\n\n脚本生成三类操纵：

1. 直航：舵角为 0°；
2. 定舵旋回：默认 35° 左舵；
3. Z 型：默认 10°/10°，可通过 `--zigzag-heading-deg 20` 运行 20°/20°。

Z 型同时执行两类试验：首先由 pymaneuvering 生成舵角切换时序，并将相同输入回放给两个后端，用于配对轨迹 RMSE；其次，两个后端分别依据自身艏向响应独立触发舵角反转，用于计算各自的 Z 型超调角。两类结果分开保存，不能混用。

输出目录：

```text
results/mmg_validation/
└── KVLCC2_FULL/
    ├── benchmark_summary.json
    ├── straight/
    │   ├── pymaneuvering.csv
    │   ├── shipmmg.csv
    │   ├── control_schedule.csv
    │   └── summary.json
    ├── turning/
    │   └── ...
    └── zigzag/
        ├── pymaneuvering.csv
        ├── shipmmg.csv                  # paired schedule replay
        ├── shipmmg_independent_zigzag.csv
        ├── control_schedule.csv
        ├── shipmmg_independent_control_schedule.csv
        └── summary.json
```

## 5. 指标定义

### 5.1 直航

- 航速变化；
- 横向偏移；
- 航向漂移；
- 航迹长度；
- 艏摇角速度峰值。

### 5.2 旋回

- 90° 航向变化时的 Advance；
- 90° 航向变化时的 Transfer；
- 180° 航向变化时的 Tactical Diameter；
- 达到 90°、180° 航向变化所需时间；
- 航速损失和最大艏摇角速度。

### 5.3 Z 型

- 每次舵角反转时刻；
- 第一、第二及后续 overshoot angle；
- 最大艏摇角速度；
- 航速变化；
- 航迹偏移。

### 5.4 双后端差异

对同一时间采样计算：

- 位置 RMSE；
- 航向 RMSE；
- 纵向速度 RMSE；
- 艏摇角速度 RMSE。

必须结合模型形式差异解释这些误差，不设未经文献/试验依据的统一合格阈值。若 trusted benchmark/model-test 数据与仿真输出采样频率不同，使用 compare_traces_interpolated 在共同时间区间内插值比较，不允许对参考数据范围外进行外推。

## 6. 验收门槛

### 软件接口验收

- 两个上游包均能在目标 Python 3.11 环境导入；
- pymaneuvering `pstep` 和 ShipMMG `simulate_mmg_3dof` 均能完成真实积分；
- 两个后端输出均为有限数值；
- 同一舵角/转速输入能被两个后端正确接收；
- ENU/NE 航向、位置、横向速度、艏摇角速度和舵角符号通过正负舵角检查；
- 结果 CSV、summary JSON 和版本信息完整保存。

### 船舶模型验证

- 直航工况不出现非物理发散；
- 正、负舵角分别产生符合所采用坐标约定的相反转向；
- 旋回和 Z 型试验能够完成，且输出 advance、transfer、tactical diameter、overshoot 等指标；
- 对照 trusted benchmark / model-test 数据评估误差。

### 论文目标船验收

- KVLCC2 只用于上游软件基准验证；
- 目标千吨级船舶参数必须有技术资料、模型试验、海试或系统辨识来源；
- 参数来源、单位、装载工况、尺度、标定方法和验证误差完整记录；
- 在目标船参数完成核验前，不发布“目标船 MMG 模型验证通过”的结论。

## 7. 当前已知限制

已在 GitHub Actions 的 Python 3.11 环境完成 pymaneuvering 2.0.1 和 ShipMMG 0.0.11 的真实安装与短时积分，运行记录见 `docs/mmg_smoke_test_report.md`。90 项工程测试、真实后端短时积分和 15 张实验图生成均已通过。完整 90°/180° 旋回、至少两次 Z 型舵角反转，以及可信模型试验数据对照仍待完整验证工作流执行。禁止把短时 smoke test 或 fake backend 测试标记为完整船舶模型验证通过。


## 8. 参数映射审查补充

- x_P：pymaneuvering 保存米制坐标，ShipMMG 采用无量纲 `x_P/Lpp`，适配器显式除以 `Lpp`。
- x_R：ShipMMG 参数对象需要米制舵纵向坐标；pymaneuvering 的 MMGVessel 不提供该字段，但当前 pymaneuvering 偏航力矩方程硬编码 -0.5*Lpp。配对适配器要求显式给出 `x_R_over_Lpp=-0.5`，禁止从 `l_R` 推断或传入其他值，以保证两套后端的舵力矩臂一致。若目标船舵位置不同，需修改并验证 pymaneuvering 上游方程。
- x_H：pymaneuvering 保存无量纲 `x_H_dash`，映射到 ShipMMG 米制 `x_H=x_H_dash*Lpp`。
- 船舶质量和附加质量：位移体积乘水密度得到质量；附加质量和附加转动惯量按上游无量纲系数及特征尺度换算。
- ShipMMG 不支持 pymaneuvering 的 C1/C2 动态伴流修正、风流和浅水项；同参数配对试验只作为 calm-water/deep-water 跨实现差异诊断。
- Advance/Transfer/Tactical Diameter 现在相对于初始航向轴投影计算，不再假定初始航向必须为零。
