# Changelog

遵循语义化版本，兼容政策见 README「版本与兼容」。**v0.1.0 起冻结已发布 API**：既有字段名、语义与调用签名只增不改，
破坏性变更须经用户批准并进 major。v0.0.x 是库化与加固阶段，无兼容承诺。已发布条目保持原文，其中的路径与编号是当时的快照。

## [1.0.0] - 未发布

首个 major 版本，当前正式发布仍止于 v0.1.1。版本号以 [version.hpp](version.hpp) 为准，打标签时补上日期。
本条目合并了 1.0 开发线上的全部未发布草稿；开发期间曾以 2.0.0 草稿记录区间限幅，后按用户要求撤回并纳入本版本，
不存在 1.x 或 2.x 标签。下游试用状态与待验收事项见 [现状与开放事项](docs/shared/OPEN_GAPS.md)。

### 破坏性变更（旧调用方须迁移并重新编译）
- **目录与命名空间**：实际定义迁入 `ctl::pid`、`ctl::signal::{lpf,ramp,deadzone}`、`ctl::planning::{smooth_planner,trapezoid}`，
  公开头移入各模块目录，取消根 inc/src，版本头移到根 `version.hpp`；PID 支撑类型改用模块内短名（如 `Config`、`Status`）。
  旧包含路径与根作用域类型名不提供兼容转发，映射见 [命名空间与模块布局](docs/public/spec/README.md#命名空间与模块布局)。
- **语言底线**：最低 C++17。
- **PID 限幅配置**：标量限幅替换为独立上下界的 `LimitRange`（`out_range_`、`i_range_`），配置提供单参数、双参数与
  `LimitMode` 重载，零区间与关闭分开表达；见 [限幅区间与迁移](docs/public/spec/pid.md#限幅区间与迁移)。
- **移除 PID 内置输出斜坡**：删除 `max_rate_out` 及 `ramp_limited_`，起步/回零/换向整形改由调用方在参考值一侧完成；
  原先关闭斜坡的配置删除设置即可，逐拍结果不变。Snapshot 版本升为 2，`ctlkit::pid` 不再依赖 `ctlkit::ramp`；
  见 [输出变化率整形迁移](docs/public/spec/pid.md#输出变化率整形迁移)。
- **构建输入**：各模块提供独立 CMake 目标（如 `ctlkit::pid`、`ctlkit::trapezoid`）及明确依赖；手工构建须为 PID 与梯形
  实现文件加 `-ffp-contract=off`，见 [浮点收缩政策](docs/public/spec/README.md#浮点收缩政策)。fast-math、
  finite-math-only 与 no-signed-zeros 在编译期被拒绝。

### Added
- **受检 Solver**：LPF、Ramp、Deadzone、SmoothPlanner 新增受检入口，成功才提交候选，失败返回错误并保持运行历史；
  SmoothPlanner 支持完整三层状态读取与注入。
- **梯形规划**（新组件）：离线 Planner 与在线 Solver，支持初始 rate、连续重规划与制动不足策略；有效算术域与浮点前提见
  [梯形契约](docs/public/spec/trapezoid.md)，目标板须保持非规格化数（不支持 FTZ/DAZ）。
- **PID 受检入口与错误**：`solve()` / `solve_with_diagnostics()` 返回 `Result`（值 + `Error`），`configuration_error()`
  报告配置错误；`calc()` 保留。另提供前提由调用方保证、不做边界检查的 Core 层。
- **PID 控制能力**（均默认关闭或保持原行为）：可选条件积分与正/负方向限制端口、积分分离迟滞、反算抗饱和、前馈注入、
  持续实际输出跟踪、可配置周期策略 `PeriodPolicy`（替换或拒绝越界 dt）。抗饱和方案的选用见
  [抗饱和选用指引](docs/public/anti_windup.md)。
- **PID 状态管理**：`initialize()` 完整初始化；`snapshot()` / `restore()` 完整运行快照与精确恢复；
  只含运行状态的 `checkpoint()` / `rollback()`，供同一实例的每拍事务回滚；`status()` 新增 `i_blocked_`、`tracking_`。
- **验证**：区间限幅、条件积分、跟踪、快照、诊断与梯形规划的独立黄金序列与 Fraction 自验；源码与头文件变异测试；
  文档门禁、本地 CI、黄金格式反例与 Debug ASan+UBSan 接入 CI；PID 目标平台代价画像（仅本地）。

### Changed
- **PID 热路径**（结果、错误码与诊断逐位不变）：配置校验只在构造、`set_gains`、`restore` 时计算并保存；dt 相关系数
  按 dt 缓存，dt 不变时不做除法；单拍内核原地写历史与观测，不再每拍构造并拷贝候选；非有限检查合并到不会被掩盖的位置；
  单拍内核按编译期功能集模板化（目前只有全功能实例）。代价见 [PID 目标平台代价画像](docs/shared/research/pid_target_cost.md)。
- **LPF 与 SmoothPlanner**：受检入口每拍只演算一次，并按 dt 保存系数。
- **文档**：public 入口集中列出全部组件能力与下游接入，梯形拆为独立契约；删除旧路线图、调研归档与日期归档
  （历史可从 Git 取回），开放问题改写为「现状与开放事项」；文档门禁改为必需文档、禁止行号、链接与路径存在、无孤儿文档。

### Fixed
- 梯形规划：严格限幅、阶段衔接、停止点残差与边界阶段计算，以及普通浮点下限速卡死。
- Clang 不暴露 `-fno-signed-zeros`，PID 内核的带符号零守卫在 Clang 下不生效；CMake 目标改为给 PID 实现文件私有地加 `-fsigned-zeros`，手工构建须同样处理。
- 黄金读取器拒绝空数据、损坏数值与不完整元数据，避免坏文件被误判通过。
- 本地 CI 缺工具或跳过未知步骤时明确报告未完整验证并默认非零退出；失败后停止依赖步骤。
- 下游副本校验 `scripts/downstream_diff.py` 改为按当前模块布局识别上游，只比对 git 已跟踪文件并跳过构建目录与 . 目录；没有 vendor 副本时说明直接引用上游源码的下游应核对固定 SHA。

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
