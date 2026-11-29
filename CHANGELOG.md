# Changelog

遵循语义化版本。**v0.1.0 起 API 冻结**（兼容政策见 README「兼容政策」）：
既有字段名 / 语义 / `calc` 签名只增不改，破坏性变更进 major。
v0.0.x 是库化与加固阶段（M0 之前，无兼容承诺）。路线见 `docs/roadmap.md`。

## [Unreleased] - 2026-10-04

### Changed
- 整理 PID 单拍计算：提取积分候选与微分处理，集中写回历史和观测；公开 API 与既有算法契约保持不变。
- 收敛文档阅读入口与开放问题，增加必需入口和临时材料的文档门禁。

### Fixed
- 黄金读取器拒绝空数据、损坏数值与不完整元数据，避免坏文件被误判通过。
- 本地 CI 缺工具或跳过未知步骤时明确报告未完整验证并默认非零退出；失败后停止依赖步骤。

### Added
- PID 状态性质回归与输出快照的黄金验证；文档门禁、本地 CI、黄金格式反例接入 CI。
- 条件积分、执行器反馈与完整初始化的候选方案，尚未实现。

### 后续增量（2026-10-04）
- 实现可选条件积分及正/负方向反馈：本拍 P/D 与已存积分判断限制，拒绝继续向外增长的梯形增量；默认关闭。
- 新增 `conditional_integration(bool)` 配置入口和 `status().i_blocked_`，既有公开字段与 calc 签名保持原义。
- 独立 Fraction 验证条件积分的完整状态黄金序列；分支默认保留，只有用户明确要求时才删除。

## [0.1.1] - 2026-09-17

### Added
- `PIDConfig` 具名链式设置器（`kp()/ki()/kd()/limit_out()/limit_i()/thresh_i_sep()/max_rate_out()/d_filter_Tf()`）：
  可读的构造写法（替代 8 个位置值）；结构保持聚合，既有位置初始化不失效
- `status().i_frozen_`：分离冻结出口（本该拍因积分分离而未积分；与 `i_saturated_` 互补且互斥）

### Changed
- `status().i_saturated_`：改为「只报**被采纳**的钳位」（分离冻结不再计入）——修正一处误导性上报

## [0.1.0] - 2026-09-17

### Changed
- **归档快照移出仓库**：第三方（`Liu-Curiousity/pid`）与历史（`cyclotron_foc`）源码快照
  不再随仓库分发，本地保留在 `docs/research/reference/`（已 gitignore），历史一并清理

### 冻结（Freeze）
- **API 冻结**：`calc(cmd, measure, dt, const PIDPorts *ports = nullptr)` 签名、
  `PIDConfig` / `PIDPorts` / `PIDState` / `PIDStatus` 的既有字段名与语义、五个组件的公开接口。
  新特性只允许“加字段 / 加组件 / 加重载”，破坏进 major。
- 支撑类型拆到 `inc/ctl/pid_types.hpp`（`pid.hpp` 只留类），此文件布局同为冻结面。


### Added
- **`Deadzone` 库化**：`inc/ctl/deadzone.hpp` + `src/deadzone.cpp`（原 `foc::algo::Deadzone`，行为未变）
  + `docs/spec/deadzone.md` 契约 + oracle/黄金向量覆盖（软/硬/range=0 三路径）
- **PID M0（部分）**：NaN/Inf 守卫（返回上一拍输出、零污染状态）、`set_integral`（clamp 注入）、
  `CTL_NODISCARD`（C++11 兜底宏）—— 有限输入行为不变，黄金回归 14/14 仍绿
- **PID M0：`0` 语义统一（roadmap D-1）**：限幅类 `<= 0` = 不限幅（原“0 = 钳死到 0”）；
  斜坡 “0 = 关闭” 在构造期归一化为无上限速率（不动 `Ramp` 的 `0 = 冻结`）。
  ⚠ 行为变更点：`limit = 0` 的既有配置；新增控覆盖 `pid_limit_unlimited` / `pid_i_unlimited_out_limited`（黄金向量 16 例）
- **PID 配置分组**：`PIDConfig` 扁平 8 字段 → `PIDGains` / `PIDLimits` / `PIDTunings`
  （`PIDConfig` 成员 `gains_` / `limits_` / `tunings_`；字段名不变、无旧路径别名，行为逐字等价）
- **唯一可信 oracle**：`oracle/refctl.py`（按 `docs/spec/` 独立重写）+
  `oracle/validate_oracle.py`（外借尺子：`scipy.signal.lfilter` / `fractions.Fraction` 精确有理数 / 解析式）
  + `oracle/gen_golden.py`（生成器）；说明见 `oracle/README.md`
- `tests/golden/*.csv`：11 个黄金向量用例（容差 `tol = 8·dev + 1e-6·scale` 逐用例推导并记录在头部）
- `tests/golden_test.cpp`：黄金向量回归（PID 饱和/积分分离/D 滤波/斜坡/dt 守卫、LPF、Ramp、SmoothPlanner）
- 文档体系与门禁：`AGENTS.md` · `docs/README.md` · `scripts/check_docs.py` ·
  `scripts/doc_lint_baseline.txt` · `scripts/ci_local.py` · `.github/workflows/ci.yml`（docs-gate + build-test）

### Notes
- 判别力已实测：4 个变异（PID 梯形系数/微分符号、LPF alpha、Ramp 上界）全部变红，
  实测偏差为容差的 2~80 倍；记录见 `oracle/README.md` §6
- 组件清单：PID · LPF · Ramp · SmoothPlanner · Deadzone（共 5 个，全部接入 CMake/spec/oracle）

## [0.0.1] - 2026-09-17

### Added
- 库化骨架：`inc`（公开头）与 `src/`（实现）分离；CMake 主机构建；`examples/`；`tests/`（冒烟测试）
- 组件纳入：`PID`、`LPF`、`Ramp`、`SmoothPlanner`（第 4 个来自 cyclotron，含 `set_state`）
- 文档体系三层：`docs/spec/`（现状契约）、`docs/design/`（设计稿）、`docs/research/`（调研归档，含第三方只读快照）
- `docs/roadmap.md`：M0~M4 路线图 + 工时估算 + 决策点（由调研蓝图升级）

### Changed
- 命名空间 `foc::algo` → `ctl`；包含路径 `algo/*.hpp` → `ctl/*.hpp`（**算法行为不变，与 cyclotron/foc 快照逐字一致**）
- 归档重组：原 `cyclotron_foc/`、`reference/` → `docs/research/reference/`（只读，不参与构建）

### Notes
- 未做任何算法/公式改动：本版本只确定结构与命名（上游库地基）
- 下游（cyclotron/foc、lunokhod/actuator/wheel）的接入迁移不在本版本范围内，见 `docs/roadmap.md` §6 D-6

## [1.0.0] - 2026-10-04（开发中，尚未发布）

- 按用户指定把实际定义迁入 ctl::pid、ctl::signal、ctl::planning；PID 支撑类型改用模块内短名。
- 源码与公开头移入各模块的 inc/src，取消根 inc/src；版本头迁到根 version.hpp。
- 各模块提供 CMake 目标及明确依赖；旧包含路径、根作用域类型名和链接符号需要迁移并重新编译。
- 控制算法与黄金向量保持不变；模块映射及构建接入统一见 docs/spec/README.md。

### 命名空间语法调整（2026-10-04）
- 所有模块统一使用 namespace ctl::模块名 写法，最低语言标准升为 C++17；模块 CMake、CI 与接入文档同步，控制算法不变。

## [2.0.0] - 2026-10-05（开发中，尚未发布）

- 按用户批准替换 PID 标量限幅配置，提供 out_range/i_range 的单参数、双参数与 LimitMode 重载。
- 运行层统一为独立上下界；条件积分、输出、积分注入与完整初始化使用对应区间。
- 新增区间黄金序列、Fraction 自验、配置/生命周期性质与源码/头文件变异；旧黄金数值轨迹保持。
- 破坏性迁移及支持范围见 [PID 契约](docs/public/spec/pid.md#限幅区间与迁移)，下游需重新编译。

### 版本规划更正（2026-10-05）

- 上述 2.0.0 是未发布规划，现按用户要求撤回；正式发布仍止于 v0.1.1。
- 命名空间迁移与区间限幅统一纳入首个未发布 1.0.0，版本头与当前契约同步修正；不新增虚构的 1.x 发布标签。
- 发布 major 每次只加 1；同一未发布开发线不按 topic 数量反复增加 major。版本与分支规则见 README「兼容政策」。


## 1.0.0 开发增量汇总 - 2026-10-11（尚未发布）

本节补记前述未发布草稿之后的实现，版本号仍以根版本头为准；当前使用方式从 [public 入口](docs/public/README.md) 查阅。

- LPF、Ramp、Deadzone 与 SmoothPlanner 增加自动受检 Solver；成功提交候选、失败交付错误并保持运行历史，短组件采用纯头实现。SmoothPlanner 支持完整三层状态读取与注入。
- PID 完成 core/solver 分层、完整初始化、周期策略、分离迟滞归一化、条件积分、内部反算、前馈、持续实际输出跟踪、完整运行快照及按需诊断。精确交付与兼容边界见 [PID 契约](docs/public/spec/pid.md)。
- 梯形规划完成离线 Planner 与在线 Solver，支持初始 rate、连续重规划和制动不足策略；修复严格限幅、阶段衔接与停止点附近的浮点判断，内部数值机制集中审阅。有效算术域与浮点前提见 [梯形契约](docs/public/spec/trapezoid.md)。
- 组件目录、命名空间、真实公开头和独立构建目标收敛；梯形 core 入口最终使用 trapezoid.hpp/trapezoid.cpp。旧路径与配置需按当前契约迁移并重新编译。
- public 入口集中列出全部组件能力及下游接入，梯形从全库索引提取为独立契约；清理失效施工草稿，原始决策与验收记录继续归档保留。
- 移除 PID 内置输出斜坡（max_rate_out、ramp_limited_），起步/回零/换向整形改由调用方在参考值一侧完成；原先关闭斜坡的配置删除设置即可，逐拍结果不变。Snapshot 版本升为 2，ctlkit::pid 不再依赖 ctlkit::ramp。迁移见 [PID 契约](docs/public/spec/pid.md#输出变化率整形迁移)。
- 本库进入内部下游试用维护阶段，未正式发布；新版下游同步、物理恢复/接管及目标环境验收仍按 [开放问题](docs/shared/OPEN_GAPS.md)处理。
- 文档瘦身（2026-11-30）：删除旧路线图、调研归档与 trash/ 日期归档（历史可从 Git 取回），抗饱和证据并入选用指引，开放问题改写为「现状与开放事项」；取消文档分类文件头，门禁改为必需文档、禁止行号、链接/路径存在与无孤儿文档。
