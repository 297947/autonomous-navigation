# Ship Autonomous Navigation

基于大语言模型多智能体协同的大型船舶自主航行路径规划研究工程。

当前代码工程版本：0.4.0。项目采用 Python 3.11，核心依赖包括 NetworkX、NumPy、Pydantic；可选集成 ShipMMG、pymaneuvering、COLAV Simulator、LangGraph。完整模块、适配器、测试、配置和上游版本登记将在后续提交中逐步上传。

## 重要说明

本项目仅用于研究仿真，不是实船控制软件。上游源代码保存在独立的 repos/ 目录，项目自己的适配器和研究代码放在 src/shipnav。无许可证或许可证未核实的项目不复制。未实际运行上游示例和集成测试的项目不标记为 runtime-verified。

## 安装

推荐 Python 3.11：

```bash
uv sync --extra dev
pytest
python scripts/run_demo.py
```

## 研究模块

- 任务理解与约束建模：Pydantic、LangGraph、LLM 结构化输出
- 全局规划：NetworkX A*、Yen K、离散航向状态搜索
- 船舶动力学：ShipMMG、pymaneuvering 适配器
- 局部避碰：CPA/TCPA、COLREGs、MPC/NMPC 接口
- 仿真：COLAV Simulator 适配器
- 协同决策：共享状态、局部避碰反馈、航线恢复和全局重规划

## 坐标约定

内部统一使用局部 ENU：x=East、y=North，位置 m；航向从 East 轴逆时针计，单位 rad；sway 正方向为左舷；yaw rate 正方向为逆时针。速度 m/s，时间 s。不同上游坐标系必须通过显式适配器转换。

## 安全边界

LLM 负责语义理解、工具编排和反馈解释；碰撞检测、安全约束校验及控制输出验证必须由确定性模块完成。KVLCC2 基准船参数不能直接当作论文目标船参数，目标船参数需要可靠来源或标定。