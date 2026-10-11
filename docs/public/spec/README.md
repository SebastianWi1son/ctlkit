---
class: fact
generated: false
---
# 行为契约（Specs）

> 本目录是 ctlkit 的**唯一事实源**：描述每个组件「现在是什么行为」。
> 与源码不一致时以源码为准，并**立即**修正本目录；任何行为改动必须同步更新本目录 + `tests/`。
> 能力候选与调研从 [维护者入口](../../shared/README.md) 按需加载；旧草案不是现状契约。
>
> **期望值来源**：`tests/` 里的数值期望**只**从 `oracle/` 生成的黄金向量（`tests/golden/*.csv`）读；
> oracle 的定义、外借尺子与容差推导见 `oracle/README.md`（规则见 `AGENTS.md` §2）。

## 全局约定

| 约定 | 规则 |
|---|---|
| 语言/依赖 | C++17；纯 `float`；无 STL / 无堆 / 无异常 |
| 时间单位 | 秒（`dt` 由调用方每拍传入） |
| `0` 语义 | PID 区间启用与零端点分开表达，见 [PID 契约](pid.md#限幅区间与迁移)；分离阈值/斜坡速率零表示关闭，Tf 零直通，Deadzone.range 零直通 |
| 原语层保留自己的语义 | Ramp(0) 冻结；PID 关闭斜坡时在计算阶段直接旁路，不改 Ramp 的语义 |
| dt 守卫 | PID 与 LPF Solver 的检查策略分别见 [PID 契约](pid.md)和 [LPF 受检入口](lpf.md#受检调用入口)；LPF / Ramp / SmoothPlanner 原语由调用方保证 `dt > 0` |
| 限幅 | PID 输出与积分使用独立带符号区间；重载、默认值与有效范围见 [PID 契约](pid.md#限幅区间与迁移) |
| 状态注入 | `LPF` / `Ramp` / `SmoothPlanner` 有 `set_state(x)`；PID 的积分/增益注入与完整初始化见 [PID 契约](pid.md)；`Deadzone` 无状态，不需要 |
| 复位语义 | `reset()` 只清运行时状态，不动配置；`PID::reset()` 不清 ramp/LPF 配置（构造时固定） |

## 命名空间与模块布局

类型真实定义在所属组件作用域；家族共享类型与判断留在模块作用域，不保留旧类型或检查函数的兼容别名。

| 模块 / 作用域 | 类型 | 包含头 | CMake 目标 / 依赖 |
|---|---|---|---|
| pid / ctl::pid | PID、Core、History、StepInput、Candidate、Diagnostics、StepStatus、CoreError、Result、Error；Gains、LimitMode、LimitRange、Limits、Tunings、Config、Ports、State、Status、InitialState | `<pid/solver/pid_solver.hpp>`；`<pid/core/pid.hpp>`；配置 `<pid/core/contracts/configuration.hpp>` | ctlkit::pid，公开依赖 lpf、ramp、common |
| signal/lpf / ctl::signal::lpf | LPF；受检入口 Solver、Result | `<signal/lpf/core/lpf.hpp>`；`<signal/lpf/solver/lpf_solver.hpp>` | ctlkit::lpf，依赖 common，纯头文件 |
| signal/ramp / ctl::signal::ramp | Ramp；受检入口 Solver、Result | `<signal/ramp/core/ramp.hpp>`；`<signal/ramp/solver/ramp_solver.hpp>` | ctlkit::ramp，依赖 common，纯头文件 |
| signal/deadzone / ctl::signal::deadzone | Deadzone；受检入口 Solver、Result | `<signal/deadzone/core/deadzone.hpp>`；`<signal/deadzone/solver/deadzone_solver.hpp>` | ctlkit::deadzone，依赖 common，纯头文件 |
| planning/smooth_planner / ctl::planning::smooth_planner | SmoothPlanner；受检入口 Solver、State、Result | `<planning/smooth_planner/core/smooth_planner.hpp>`；`<planning/smooth_planner/solver/smooth_planner_solver.hpp>` | ctlkit::smooth_planner，依赖 lpf、ramp、common，纯头文件 |
| common / 标准数学设施 | 浮点编译模式约束 | `<common/numeric_predicates.hpp>` | ctlkit::common；既有 ctlkit::shared 是同一仅头目标的别名 |

include 路径统一相对仓库根；各模块与可独立消费的组件维护自己的 CMakeLists.txt。目录地图见 [文档入口](../../README.md#6-目录地图)。
外层 ctl 表示库，pid 为单成员模块作用域；signal/planning 下使用与组件目录同名的作用域。源码使用 C++17 嵌套 namespace 写法，梯形保持 ctl::planning::trapezoid。
类外成员定义仍写 PID::calc 等类限定符；这与外层 namespace 的限定职责不同。

链接 ctlkit::ctl 可一次取得所有模块与版本头；只链接单模块时，公开 include 和依赖按上表传递。
版本唯一来源在根 version.hpp。早先迁移模块公开路径和实际类型身份属于 1.0.0 的破坏性改动，
下游必须更新包含路径、调用类型和构建输入并重新编译；该次目录迁移的算法行为保持；同一未发布 1.0.0 中的限幅配置变更及迁移统一见 PID 契约。
本次经用户批准将组件目录直接放在 signal/planning 下，移除模块根纯转发头、旧 models 路径及 inc/src 分离；它属于同一未发布 1.0.0 的公开头路径迁移。
根共享目录命名为 common，模块共享目录仍为 shared；梯形算法目录统一为 core，算法入口文件为 trapezoid.hpp。
调用方须使用上表的真实定义头；检查入口见下文，旧包含路径不再提供兼容转发。本轮继续在未发布 1.0.0 内迁移 LPF/Ramp/Deadzone/SmoothPlanner 的实际类型作用域及专属检查作用域；原语字段、函数签名、数值公式和状态更新顺序保持。
既有公开 CMake 目标保持可链接；signal/planning 为聚合目标，实际生成的静态归档见下方按需构建。手动构建统一添加 ctlkit 根包含路径，并更新实现文件列表。

## 组件索引

| 组件 | 契约 | 上游血缘 | 备注 |
|---|---|---|---|
| `PID` | [pid.md](pid.md) | lunokhod wheel → cyclotron/foc → ctlkit | 候选清单 A/B/C/D 的主对象 |
| `LPF` | [lpf.md](lpf.md) | 同上 | PID 的 D 项滤波、SmoothPlanner 的两级圆角共用 |
| `Ramp` | [ramp.md](ramp.md) | 同上 | PID 输出斜坡、SmoothPlanner 限速共用 |
| `SmoothPlanner` | [smooth_planner.md](smooth_planner.md) | 同上（`set_state` 由 cyclotron 侧补齐） | 对齐/模式切换需要 bompless |
| `Deadzone` | [deadzone.md](deadzone.md) | cyclotron/foc（源自 lunokhod） | 唯一无状态组件；软/硬两模式；`range<=0` 直通 |

SmoothPlanner 的独立组合检查及其调用前提见 [组件契约](smooth_planner.md#独立组合检查)。

## 共享数值谓词

有限性判断统一直接使用 `<cmath>` 的 `std::isfinite`：所有有限 float（含负值、正负零与次正规数）为 true，NaN/正负 Inf 为 false。
不再定义库级、模块级或 PID 私有的 is_finite 包装函数；错误分类与符号政策仍由使用它的检查函数决定。
`<common/numeric_predicates.hpp>` 仅包含标准数学设施并集中拒绝 fast-math/finite-math-only；
`<signal/shared/numeric_predicates.hpp>` 与 `<planning/shared/numeric_predicates.hpp>` 保留包含路径、转发编译模式约束，不定义谓词命名空间或别名。
这次替换不改变有限值分类、既有 PID/梯形公式或 float 运算次序。

## 组织与声明约定

PID 的两个真实入口为 pid/core/pid.hpp 与 pid/solver/pid_solver.hpp；旧 pid/pid.hpp 与 pid/pid_types.hpp 已按用户要求移除，调用方直接包含实际入口或所属契约头。
Core::calc 接收配置、历史和本拍输入，完成整个控制周期的数学计算及中间数值检查，返回候选而不修改持久状态。core/terms/derivative.hpp 与 integral.hpp 保存 detail 中的内部微分、积分实现；IntegralResult 随积分实现隐藏。core/pid.cpp 保留匿名 namespace 中的 calc_step 主流程及 calc_output；Core 两种入口共用这条计算流程，按需诊断见 [PID 契约](pid.md#按需运行诊断)。
PID 在 solver/pid_solver.cpp 中检查配置与输入、执行 dt 策略、提交完整候选、保持拒绝拍状态并管理生命周期；既有 calc 与新增 solve 的交付区别见 [PID 契约](pid.md)。
契约按职责分为两处：core/contracts 的 configuration.hpp 保存算法配置，history.hpp 保存运行历史，step.hpp 保存 State、Diagnostics、StepStatus、StepInput、Candidate 和 CoreError；solver/contracts 的 input.hpp 保存 Ports/InitialState，result.hpp 保存 Status/Result，error.hpp 保存 Error。CoreError 报告单拍成功、数值失败或跟踪配平不可达，由 PID 映射为对应的受检调用错误；StepStatus 不含 dt 策略标志，PID 将算法标志与本拍 dt 判断合成为 Status，core 不依赖 solver；小型数学与检查优先仅头，完整计算和编排保留两份 .cpp。
本次保留既有调用签名、配置/端口/观测字段和控制序列；内部运行历史改由 History 集中持有，不承诺旧私有对象布局或 ABI。

目录表达职责，命名空间表达组件及检查归属，不增加 core 命名空间。组件专属检查位于成员作用域的 check 下；Signal 共享标量检查仍位于 ctl::signal::check。
契约类型、模板、小型数学和检查优先头文件；LPF/Ramp/Deadzone 与短组合 SmoothPlanner 的原语和独立检查均为头文件实现，类内定义隐式 inline，自由函数显式 inline。
PID 编排与候选计算、梯形规划构造与在线编排保留 cpp；梯形 solver/check 全部仅头，配置、输入、结构、参考与规划数值检查、制动判断及单次目标决策定义在各自头文件。
完整受检入口见 [LPF 契约](lpf.md#受检调用入口)、[Ramp 契约](ramp.md#受检调用入口)、[SmoothPlanner 契约](smooth_planner.md#受检调用入口) 与 [Deadzone 契约](deadzone.md#受检入口)。
PID/梯形的既有 nodiscard 保持；LPF/Ramp/SmoothPlanner 的 calc 允许仅推进状态而丢弃输出，Deadzone 的既有 calc 声明同样保留。此轮不为了声明对称新增调用警告。

## 按需构建

| 目标 | 直接依赖 / 内容 | 独立 add_subdirectory 路径 |
|---|---|---|
| ctlkit::common（ctlkit::shared 兼容别名） | 仅头，无其他依赖 | common |
| ctlkit::lpf | common；LPF core、Solver 与独立检查，INTERFACE 仅头 | signal/lpf |
| ctlkit::ramp | common；Ramp core 与独立数值检查，INTERFACE 仅头 | signal/ramp |
| ctlkit::deadzone | common；Deadzone core 与受检 Solver，INTERFACE 仅头 | signal/deadzone |
| ctlkit::signal_shared | common；Signal 共享标量检查，INTERFACE 仅头 | signal/shared |
| ctlkit::pid | lpf、ramp、common；PID 全部实现 | pid |
| ctlkit::smooth_planner | lpf、ramp、common；SmoothPlanner core 与组合检查，INTERFACE 仅头 | planning/smooth_planner |
| ctlkit::trapezoid | common；梯形 core、检查及在线 Solver | planning/trapezoid |
| ctlkit::signal | lpf、ramp、deadzone、signal_shared；INTERFACE 聚合 | signal |
| ctlkit::planning | smooth_planner、trapezoid；INTERFACE 聚合 | planning |
| ctlkit::ctl | pid、signal、planning；INTERFACE 聚合 | 仓库根 |

各入口自动导入尚未存在的依赖，公开传递仓库根 include 路径与 C++17 要求。通常只需 add_subdirectory 仓库根并链接所需目标；只构建该消费目标时，不编译其他已声明但无依赖关系的组件。
各组件递归收集本目录的 hpp 并用 target_sources 登记：仅头目标通过 INTERFACE 传递，静态目标按 PRIVATE 保存，使尚未被 include 的头也出现在 IDE 的目标模型中。CONFIGURE_DEPENDS 在构建时检测头文件增删并触发 CMake 重生成；CLion 的模型刷新仍须重新加载 CMake，不能保证创建文件后立即自动刷新。新增 cpp 仍显式加入构建列表。
裸 cmake --build 默认构建全部非排除目标；需要裁剪时构建指定消费目标，或只 add_subdirectory 上表的独立路径。
仅 PID 与梯形生成静态归档，纯头组件及 signal/planning 聚合目标均不生成静态归档；使用 CMake 的既有模块目标无需改链接名，手工链接归档的调用方须更新列表。
单组件目标包含该组件的 core 与独立检查，此轮不进一步拆分这两层的构建目标。构建了对象不等于最终固件链接了对象，链接体积仍取决于链接器策略。
消费验证位于 tests/test_module_build.py：检查真实消费程序编译、链接、运行、直接目标依赖与实际构建对象集合；同一组消费头跨两个翻译单元链接验证 inline 定义，并以错误扩大 PID 依赖的变异确认裁剪门禁有效。

## Signal 独立检查

SignalError 位于 `<signal/shared/error.hpp>`；纯函数位于 `ctl::signal::check`，公开头 `<signal/shared/input_checks.hpp>`。
共享标量检查为 signal/shared/input_checks.hpp 内的 inline 定义；各组件的独立检查位于自身 solver/check。signal 不依赖 planning 或 PID。
原有检查函数、类型身份与签名保持，调用方直接包含真实定义头。

| 函数 | 检查条件 | 失败类别 |
|---|---|---|
| validate_configuration_finite(value_config) | 单个配置标量有限，仅检查表示性 | invalid_configuration |
| validate_input(value_input) | 输入有限 | invalid_input |
| validate_state(value_state) | 待注入/已知状态标量有限 | invalid_state |
| validate_dt(dt) | 有限且严格为正 | invalid_dt |
| validate_output(value_output) | 候选输出有限 | numerical_failure |

通过返回 none，有限性函数均允许正负零、次正规数和有限负值；dt 不设额外大小门槛，正负零均拒绝。
配置有限性通过不代表特定组件的配置语义有效；LPF 的受检配置域由其专属 validate_configuration 定义，Ramp 原语仍由调用方保证配置前提。
零配置与 Deadzone 的负 range 行为保持各组件契约。检查不修改输入、不读取组件私有状态、不钳位或回退，拒绝 fast-math/finite-math-only。
调用方可在构造、状态注入、计算或发布候选值前显式使用；LPF/Ramp/Deadzone/SmoothPlanner 的原有 calc、reset 和 set_state 尚未接入这些检查。
因此新增入口不能代替调用方状态管理，也不能宣称既有原语已自动具备数值保护。

### Signal 单步数值检查

独立公开头为 `<signal/lpf/solver/check/step.hpp>`、`<signal/ramp/solver/check/step.hpp>`、`<signal/deadzone/solver/check/step.hpp>`；不再提供根层聚合头。

上述独立头内的 inline 纯函数返回 SignalError，不发布或修改组件状态。
LPF/Ramp 各自的 configuration.hpp 定义 validate_configuration：时间常数/速率必须有限且非负，允许正负零和正次正规数；失败为 invalid_configuration。
ctl::signal::lpf::check::validate_step(time_constant, value_raw, value_previous, dt) 和 ctl::signal::ramp::check::validate_step(rate_max, value_command, value_previous, dt)
先组合调用所属 validate_configuration，再按输入有限性 → 状态有限性 → dt 有限且严格为正 → 运算安全的顺序检查。
调用方无需预先验证配置；负配置直接返回 invalid_configuration，且优先于其他错误。

- LPF 检查 time_constant+dt 分母有限且严格为正，按原公式检查两个权重、加权项和最终输出有限；零 Tf 允许。
- Ramp 检查 rate_max·dt 及 upper=previous+step 有限；仅当 command≤upper 才检查 lower=previous-step 有限，与 core 的短路次序一致；零 rate 允许。
- 普通下溢/舍入为零的系数或步长允许；这些函数检查表示性，不承诺有效分辨率或误差上界。
- Deadzone 的固定配置和完整单步检查及旧 validate_request 兼容入口见 [Deadzone 契约](deadzone.md#可选独立检查)。

通过返回 none；任何被执行的公式中间量或候选输出不满足数值条件则返回 numerical_failure，不静默修正或回退。
实现拒绝不安全数学模式；原语 calc/set_state/reset 仍未自动受检。LPF/Ramp Solver 的 solve 使用自身真实状态接入专属检查；独立检查仍不保证调用方提供的 value_previous 与组件内部状态一致。
Deadzone 的无状态受检调用见 [受检入口](deadzone.md#受检入口)，SmoothPlanner 的完整状态受检调用见 [对应契约](smooth_planner.md)。

## 梯形轨迹

纯算法 Planner 提供静态规划与查询；在线 RateTrapezoidSolver 管理初始化、目标变化、时钟和候选提交，并串联配置、输入、规划、结构与本次参考求值检查。纯算法入口仍由调用者满足其前提。
这部分不属于上表已冻结组件。公开类型位于 `ctl::planning::trapezoid`，内部计算使用 detail，条件判断使用 check。
core 根层唯一调用入口为 trapezoid.hpp；solver 根层唯一调用入口为 trapezoid_solver.hpp。
算法契约位于 contracts，轨迹构造位于 plan，阶段求值位于 evaluate，基础公式位于 math。

| 职责 / 入口 | 内容 |
|---|---|
| core / `planning/trapezoid/core/trapezoid.hpp` | RateTrapezoidPlanner::plan_trajectory 与 reference_at，引用纯算法契约 |
| core/contracts | reference_state.hpp 保存 ReferenceState；constraints.hpp 保存 RateTrapezoidConstrains；profile.hpp 保存 Phase 与 RateTrapezoidProfile |
| solver / `planning/trapezoid/solver/trapezoid_solver.hpp` | RateTrapezoidSolver 的受检在线入口；trapezoid_solver.cpp 保存 solve 主流程与运行状态编排 |
| solver/contracts | policy.hpp 保存 BrakingPolicy；error.hpp 保存 SolverError；result.hpp 保存 TargetMode、TargetIssue、TargetDecision 及 SolverResult |
| solver/check | configuration.hpp 保存 validate_constraints 与 validate_policy；input.hpp 保存 validate_initial_state、validate_target 与 validate_dt；profile.hpp 保存 validate_profile_structure；evaluate.hpp 保存 validate_elapsed、validate_reference 与 validate_reference_limits；evaluate_numerics.hpp 保存阶段/轨迹单次受检求值，可同时交付已检查的参考值；在线 Solver 串联这些检查 |
| solver/check/plan_numerics.hpp | validate_plan_base_numerics 检查规划基础量；validate_plan_timing_numerics 保留独立时长检查入口，在线候选直接复用 calculate_plan 的有效性与时长，纯算法 Planner 保持原前提 |

Planner 不依赖 Solver。Solver 的制动判断位于 `planning/trapezoid/solver/check/braking_span.hpp`；
decide_target 的编排位于 `planning/trapezoid/solver/solve/target_decision.hpp`，两者为 inline 头文件定义。
在线规划候选位于 solver/solve/plan.hpp/.cpp；时钟推进位于 solver/solve/time.hpp。
公开契约仍仅分为 core/contracts 和 solver/contracts；内部 PlanCandidate 不新增契约目录。

planning 按组件及职责放置头文件和实现。ctlkit::planning 聚合 SmoothPlanner 和梯形的组件目标，依赖关系见上方按需构建；头文件只列入编辑器目标，不作为独立翻译单元编译。
顶层 CMake 导出编译数据库，用于编辑器获取 include 路径和 C++17 配置。

### 独立输入检查

检查位于 `ctl::planning::trapezoid::check`，返回 SolverError，不修改输入、钳位或替换默认值。
错误类型独立于轨迹结果契约；这些检查不存运行状态，也不调用 Planner。

| 函数 | 接受条件 | 拒绝错误 |
|---|---|---|
| validate_constraints(constraints) | max_rate_、max_accel_ 均有限且严格为正 | invalid_constraints |
| validate_policy(policy) | cross_and_return 或 bypass；拒绝其他枚举值 | invalid_policy |
| validate_initial_state(value, rate, constraints) | value、rate 有限，abs(rate) ≤ max_rate_ | invalid_initial_state |
| validate_target(target) | target 有限；允许零、同值及反向目标 | invalid_target |
| validate_dt(dt) | dt 有限且严格为正；不设置额外上下界 | invalid_dt |

validate_initial_state 要求 constraints 已通过 validate_constraints；它不重复检查配置。
rate 恰好等于正负上限合法；正负零 dt 均非法。正有限次正规数可通过输入检查，
但通过仅表示基本输入条件成立，不保证后续运算可表示、轨迹有效或时间累加安全。
两个检查实现均拒绝 fast-math 与 finite-math-only 编译模式，避免有限性判断被优化掉。
decide_target 与 RateTrapezoidPlanner 的调用前提保持原样；它们尚未自动调用这批检查。

### 轨迹结构检查

`check::validate_profile_structure(profile)` 返回 SolverError；以下条件全部成立时为 none，
否则为 numerical_failure，不修改轨迹或静默修正字段：

- target_、duration_ 及三个阶段的 phase_start_ 的 value_/rate_/accel_、阶段 duration_ 均有限。
- 总时长和每个阶段时长均非负；允许零时长，包括正负零，任意有限负时长均拒绝。
- 从零开始按 phase_ 的顺序进行 float 时长累加，每步结果有限，最后结果与 duration_ 精确相等。

顺序累加与 construct_profile 当前的三段求和顺序一致；不使用误差容差，
外部构造的轨迹若按另一种加法分组得到不同总时长也会被拒绝。
该实现同样拒绝 fast-math 与 finite-math-only 编译模式。
检查只证明存储字段和时长关系满足上述条件；不证明公式中间量安全、导数限幅、阶段连续、终点匹配或求值结果有限。
自然停止点附近的方向与时长修正见 [停止点残差与共同求解](#停止点残差与共同求解)。
在线 Solver 在接受规划前调用该检查；decide_target 与 Planner 保持原前提。

### 参考求值检查

`check::validate_elapsed(elapsed)` 接受有限且非负的时间，允许正负零及超过轨迹总时长的有限值，
不设置额外时间上限；非法时返回 numerical_failure，否则返回 none。
elapsed 是轨迹起点以来的运行时间，错误与调用方 dt 的 invalid_dt 区分。
`check::validate_reference(reference)` 接受 value_、rate_、accel_ 全部有限的参考，
允许有限负值和零；任何字段非有限均返回 numerical_failure，否则返回 none。
两者不改变输入，不推进时钟，不进行钳位或默认值回退；实现拒绝 fast-math 与 finite-math-only 模式。
在线 Solver 复用受检求值交付的参考，再以 validate_reference_limits 检查输出；纯算法 Planner 保持原前提。
单独输出有限性不证明任意公式中间量可表示；本组件固定公式的等价检查前提见下节，精度、导数限幅与阶段连续性仍需分别验证。

### 参考求值中间量检查

`check::validate_phase_evaluation_numerics(phase, elapsed)` 自行检查 phase_start_ 三字段有限及 elapsed 有限非负；
elapsed 从该阶段起点计时，公式不使用 duration_，因此本函数不验证或限制阶段时长。
与 core 共用 math::span 和 math::rate_at，保留 binary32 舍入检查点。输入有限后，乘积或和中的 Inf/NaN 必然传播到最终 value 或 rate：有限起点无法抵消 Inf，正负 Inf 相加成为 NaN；因此检查最终两项有限与检查全部上述中间量有限等价。该等价关系只适用于这里的固定公式及严格浮点运算，不能推广到带钳位、分支替换或任意 FMA 融合的公式。
不先算 elapsed²，避免零 accel 路径因无用平方溢出被拒绝；普通舍入与下溢允许，不承诺精度或导数限幅。
用于阶段构造时可检查前两阶段的终点；用于查询时检查本次实际阶段与局部时间。

`check::validate_profile_evaluation_numerics(profile, elapsed)` 要求 profile 已通过结构检查，自行校验 elapsed，
按 reference_at 同样的严格阶段边界及时间减法选段，再调用单段检查；到达/超过总时长只使用已通过结构检查的 target，不检查未求值阶段。
两者返回 none 或 numerical_failure，不改输入，拒绝不安全数学模式；声明和 inline 实现位于 solver/check/evaluate_numerics.hpp。
solver/check 不再生成编译单元；所有自由函数显式 inline，公开函数签名、错误类别、检查顺序和成功写入规则保持。
规划时长检查仍调用 cpp 中的共同求解，纯头文件检查不代表整个梯形模块仅头。
内部检查入口增加可选 ReferenceState *output，原两参数用法继续可用。非空 output 仅在成功时写入与 reference_at 相同的参考；阶段局部时间为零时保留起点位模式，终点交付 target 与零导数。失败不写 output；在线 Solver 使用该交付，避免检查后重复求值。
在线 Solver 检查构造阶段实际使用的前两段终点和本次查询；Planner、decide_target 保持原前提。单次查询通过不证明全时域精度或所有未来调用均可表示。

### 规划基础数值检查

`check::validate_plan_base_numerics(start, target, constraints, rate_initial)` 要求约束、初态和目标已通过独立输入检查，
不重新分类非法输入；所有检查通过返回 none，否则返回 numerical_failure，不修改输入。
首先要求 target-start 有限；跨度为零且初始 rate 为零时提前返回，保持 Planner 静止路径不计算后续公式的行为。
其余输入使用 float 检查以下基础量：

- 初始 rate 平方、max_rate_ 平方及两倍 max_accel_ 均有限，除法分母严格为正。
- 初始与最大 rate 的制动跨度幅值均有限；非零初始 rate 的制动跨度不得完全下溢为零，最大 rate 的制动跨度严格为正。
- 加速跨度及加速/最大制动跨度之和均有限；初始 rate 恰好达到正负上限时允许零加速跨度。

这些量与基础公式的 rate 平方、除法分母和制动跨度相对应；实现不引入 double 或默认回退，
拒绝 fast-math 与 finite-math-only 编译模式。
通过仅覆盖上述基础量，不保证平方根分支、阶段时长或阶段求值的全部中间量安全，也不保证一般相消误差、连续性或零时刻严格保留初态。
在线 Solver 在规划前调用该检查；decide_target 与 Planner 保持原前提。

### 规划时长数值检查

`check::validate_plan_timing_numerics(start, target, constraints, rate_initial)` 要求输入与 validate_plan_base_numerics 已通过，返回 none 或 numerical_failure。
静止路径提前通过；其余调用 core 的 detail::calculate_plan，直接使用共同求解的 numerics_valid_，
不另算一套方向或时长。残差、峰值平方及相关分母必须可可靠表示；
三个阶段时长均有限非负，按 core 顺序相加的总时长有限且严格为正。
允许恰好自然停止时的零峰值或零加速时长，不做钳位、容差修正或默认回退；拒绝不安全数学编译模式。
inline 实现位于 solver/check/plan_numerics.hpp，与基础数值检查共同呈现，作为独立检查入口保留。
在线 Solver 的规划候选直接复用共同求解的结果，不重复调用此入口。
通过不保证阶段构造/求值中间量安全或轨迹精度；原 N10 输入现在通过并生成合法时长。

### 算法与基础公式

`RateTrapezoidPlanner::plan_trajectory(start, target, constrains, start_rate = 0.0f)` 是唯一的轨迹规划声明，
接收起始参考 rate；省略 start_rate 时从零 rate 起步，结束 rate 均为零。
三段分别为匀加速、匀 rate、匀减速；短变化量的匀 rate 段时长通常为零。

加速终点 rate 复用实际阶段求值；原时长若不能满足速度上限和非负巡航余量，
在不超过原时长的非负 float 区间内选择最大的安全时长。内部 select_bounded_duration
按非负 IEEE binary32 的整数编码二分，最多 31 轮，另有固定的边界和候选确认；
已经安全的时长直接保留，不进行二分。无安全正峰值时明确交付无效解。
搜索只调用与阶段求值相同的 math::rate_at，不计算未使用的位移；
在线 Solver 每次重规划复用一次 calculate_plan 的结果进行数值判定和轨迹构造，
独立 validate_plan_timing_numerics 入口继续保留原行为。
搜索谓词随时长单调：实际有向终点速度递增；正速度的巡航余量递减。
跨零之前仅作为搜索前缀接受，最终峰值必须严格为正，不将零速度当成巡航默认值。
需要重新分配巡航时，以停止点残差及稳定的平方差计算余量，避免从舍入后的绝对位置反推距离；
制动时间使用实际峰值，阶段仍复用上一段终点。峰值邻接边界的三角形可能增加极短巡航段。
在线 Solver 的严格限幅、拒绝拍原子性和原有数值失败语义保持；不钳位输出或增大运行容差。
非负有限 binary32 编码上界为 0x7f7fffff，搜索区间元素数小于 2^31，
每轮至少将候选区间减半，因此 31 轮足以收敛；数值结果的误差预算仍仅覆盖独立测试用例。
极短巡航段沿用已存在的三段结构，允许正时长，不钳成零；三段均复用同一衔接参考。

math::span(initial_rate, accel, elapsed) 与 math::rate_at
通过 volatile float 中间结果固定原有 binary32 运算顺序，防止隐式融合乘加及 LTO
使构造终点与后续求值采用不同舍入路径；显式残差 FMA 保持。
该措施没有把数学运算改成 double；原有中间量可表示性检查与错误分类保持。

起始 rate 与目标反向时，允许先背离起点后转向目标；解析轨迹的 value/rate 连续，float 求值存在舍入，accel 可跳变。
`reference_at(profile, elapsed)` 按从整条轨迹起点计算的时间定位阶段，阶段内使用匀加速度解析式；
到达或超过总时长返回 target、零 rate 和零 accel。零变化量的合法静止输入产生零时长轨迹。
reference_at 不推进内部时钟，可按任意顺序查询轨迹；evaluate_phase_reference 的时间则从当前 Phase 的起点计算。

Planner 调用方须保证输入有限、max_rate/max_accel 为正、起始 rate 绝对值不超过 max_rate，
所有内部运算可表示。reference_at 要求 elapsed 有限且非负。
Planner 允许越过目标后返回：方向由目标相对自然停止点的位置决定；第一恒 accel 段可以
先减速到零再反向加速，仍使用三个 Phase。start 等于 target 且 rate 非零时也需要制动返回。
Planner 不代替独立输入检查；NaN/Inf、非法约束、越限初始 rate 不在有效输入域内。
共同求解遇到无法可靠表示的残差或时长时返回无效解，Planner 交付含 NaN 时长的轨迹，
对应时长检查返回 numerical_failure；不把失败静默钳成零时长或默认方向。

2026-10-07 修复 N10：start=0、target=0x1.8f9c18p-7、start_rate=1、max_rate=2、max_accel=41
及其镜像、邻接目标和减法/乘法尾项边界均纳入回归。方向、时长和制动不足判断采用
[共同数值求解](#停止点残差与共同求解)，阶段时长非负；合法非静止轨迹在零时刻精确保留输入 value/rate。
阶段构造跳过零时长算术，reference_at 在阶段局部时间为零时直接返回阶段起点。
独立边界轨迹及误差预算见 [oracle 说明](../../../oracle/README.md)，不据这些用例承诺所有 float 输入逐位连续。

基础公式位于 `planning/trapezoid/core/math/math.hpp`，作用域为
`ctl::planning::trapezoid::math`；它不依赖 Phase、轨迹、检查层或运行状态。
`RateChange` 的 initial_rate_/final_rate_ 区分同为标量的时间输入与 rate 变化输入。
下表中的 r₀/r₁ 为起止 rate、a 为带符号常量 accel、t 为时长、s 为带符号 span。

| 函数 | 公式 |
|---|---|
| span(rate, elapsed) | r·t |
| span(initial_rate, accel, elapsed) | r₀·t + ½·a·t² |
| span(RateChange, accel) | (r₁² − r₀²)/(2·a) |
| rate_at(initial_rate, accel, elapsed) | r₀ + a·t |
| duration(total_span, rate) | s/r |
| duration(RateChange, accel) | (r₁ − r₀)/a |

math 调用方保证输入及中间结果有限、可表示，除法分母非零。
带符号输入允许得到负 span 或负代数时长；用于真实阶段时长时由调用方保证非负。
math 不做钳位或默认值回退。trapezoid.cpp 只保留 plan_trajectory 与 reference_at 两条主流程；
plan_trajectory 保留静止处理与轨迹组织，reference_at 保留终点保持、阶段定位与参考输出。
plan/profile_construction.hpp/.cpp 保存 calculate_plan 与 construct_profile；
construct_next_phase 在该实现的匿名 namespace 内衔接相邻阶段。
evaluate/phase_reference.hpp/.cpp 保存 evaluate_phase_reference，供构造与求值共同使用。
这些辅助使用内部 detail 作用域，不属于稳定公开接口；数值修正保持数学关系与公开计算签名，
不承诺与修正前逐位相等。

### 内部浮点数值机制

core/math/numerics.hpp 是集中审阅的内部实现头，不依赖 Phase、约束契约、Solver 或运行状态。
detail::numerics::span 与 rate_at 保存上述固定舍入步骤，math.hpp 的既有函数直接委托它们；
detail::numerics::select_bounded_duration 保存有界可表示时长选择，安全前缀由 calculate_plan 的谓词定义。
detail::numerics::residual 内部辅助保存乘积尾项与固定长度补偿展开；
detail::calculate_stop_residual 的定义也集中于此，原符号及参数保持，profile_construction.hpp 继续包含其定义。
实现均为仅头的 inline 函数或模板；它们不是新的稳定公开接口。
补偿展开的三个辅助函数使用 gnu::noinline，在 GCC/Clang 上保留原有非内联调用，
避免头文件提取后重复展开；该属性仅控制代码生成，不承担数值正确性保证。
提取不改变公式、运算顺序、搜索上限、接受范围或失败交付，不增加 double、堆或持久状态。
峰值与巡航余量判断、时长重分配和阶段衔接仍归 calculate_plan/construct_profile；
输入与输出约束检查、时钟推进和成功提交仍归 Solver。数值机制不代替这些领域职责。

### 停止点残差与共同求解

内部 detail::calculate_stop_residual(value_start, value_target, rate_initial, accel_max)
定义位于 core/math/numerics.hpp，计算残差
D = accel_max·(value_target−value_start) − rate_initial·abs(rate_initial)/2。
TwoDiff 保留跨度减法尾项，FMA 保留三个乘积的尾项，TwoSum 将它们累计为最多六个 float 的
无堆分配展开，再返回 float 近似幅值。可接受算术域内保留精确残差的符号和零判定；不引入 double。
输入须有限且 accel_max 严格为正；任何乘积最低有效位低于 binary32 最小量子 2⁻¹⁴⁹、
中间量溢出或非零展开最终丢失为零均返回 NaN。该限制可能拒绝有限但极端的输入。
要求 IEEE binary32、round-to-nearest/ties-to-even、渐进下溢及按 float 精度执行；
不支持 FTZ/DAZ、额外中间精度或改变舍入模式，拒绝 fast-math/finite-math-only 编译模式。

detail::calculate_plan 一次求 D，同时给出 direction_、PhaseTiming 和 numerics_valid_，
Planner 与时长检查共享此实现。令 u=direction·rate_initial、R=abs(D)、a=max_accel：
峰值平方在 u≥0 时为 u²+R，否则为 R。三角形路径在 u≥0 时以 R/((peak+u)·a)
代替 (peak−u)/a，避免邻近停止点的相消；u<0 时使用 (peak−u)/a。
巡航路径先限峰值，再由剩余峰值平方计算巡航时长。非零所需时长若下溢为零也拒绝。
时长有限非负、总时长有限且正才标记有效；静止输入保留零时长路径。
这项数值修正归于共同规划计算；在线状态编排另见下方契约。
展开算法依据 [Shewchuk 的浮点展开方法](https://www.cs.cmu.edu/~quake/robust.html)；
解析回归、完整边界轨迹及期望值依据见 [oracle 说明](../../../oracle/README.md)。

### 制动不足的目标选择

`decide_target(start, request, constraints, start_rate, policy)` 是无状态的单次目标选择入口，
输入必须满足 Planner 的前提，policy 必须为声明的枚举值。它不负责时间推进、退出旧轨迹或重新初始化。

| BrakingPolicy | 行为 |
|---|---|
| cross_and_return | 总是调用 Planner 生成轨迹；制动不足时越过目标后返回 |
| bypass | 当 rate 非零、目标在当前变化方向上且 remaining_span 严格小于 rate²/(2·max_accel) 时旁路，否则正常规划 |

制动跨度恰好相等时仍规划；零 rate 的近目标和当前变化方向背后的目标不触发旁路。
insufficient_braking_span 用当前 rate 的符号与同一停止点残差判断严格制动不足，避免先舍入制动跨度。
其 bool 接口要求残差算术可表示；不满足时 abort，不能把数值失败伪装成“制动足够”。
同值目标且非零 rate 属于制动不足，bypass 可以旁路；cross_and_return 则规划返回。
TargetDecision 的 request_ 始终保留输入；planned 模式的 issue_ 为 none，profile_ 可用；
bypassed 模式的 issue_ 为 insufficient_braking_span，调用方直接使用 request_，不得求值 profile_。
旁路不提供规划导数，也不承诺 value/rate 连续或 rate/accel 上限。
直接调用 decide_target 的调用方负责清理旧轨迹并定义恢复起点。在线 Solver 的固定旁路策略见下节。


### 在线受检 Solver

`RateTrapezoidSolver(constraints, policy = BrakingPolicy::cross_and_return)` 保存配置，不自动初始化。
`configuration_error()` 先检查严格正有限的约束，再检查策略枚举；非法枚举返回 invalid_policy。
`initialize(value, rate = 0)` 检查配置及初态，成功后保存 `{value, rate, 0}`，清除旧目标、轨迹、时钟、旁路信息与完成标志；失败时保持全部原状态。
`reset()` 回到未初始化状态，保留配置；`initialized()`、`finished()` 观察生命周期。
构造后及 reset 后 `get_state()` 的三个字段均为 NaN；默认 SolverResult 同样为三字段 NaN、not_initialized、finished=false。
`get_state()` 仅交付当前 ReferenceState，不是完整轨迹运行快照。

`solve(target, dt)` 的主流程在 solver/trapezoid_solver.cpp，顺序为：

1. 检查配置、初始化、有限目标、有限且严格正的 dt；dt 不使用 PID 的替代策略。
2. 首次目标或 target 与已接受目标精确不等时，复制完整运行状态并从上一拍已接受的 value/rate 规划，候选 elapsed 清零；正负零是同一目标，不设置 epsilon。
3. 同目标沿旧轨迹继续，不复制完整运行状态。advance_runtime 在局部计算新 elapsed 和参考并完成全部检查后，才更新运行状态的 elapsed、reference 与 finished；换目标时对候选状态复用相同推进过程。完成后的同目标保持终点。
4. 受检求值同时交付已检查的参考，随后独立检查参考三字段有限，且 abs(rate) ≤ max_rate、abs(accel) ≤ max_accel；无钳位或误差容差。失败返回 numerical_failure。
5. 全部通过才同时提交参考、目标、轨迹、时钟、模式、原因与完成标志。

新目标的第一拍已经推进 dt，不返回零时刻样本。时钟到达终点时直接封顶，避免无用的 elapsed+dt 溢出；
未到终点但正 dt 太小，无法推进 float 时钟时返回 numerical_failure。阶段 accel 允许跳变。
finished 表示参考轨迹已交付终点，不表示物理执行器已到位。
规划成功不保证未来所有 float 查询都成功：普通舍入、下溢和精度损失并非全面检测；输出因舍入略超 rate 上限也拒绝，不默许越限。

任何失败均交付最后一次已接受的参考及当前 finished/mode/issue，附显式 error；未初始化时参考为 NaN。
失败不改变隐藏时钟、目标或轨迹，所以恢复后的有效调用与略过失败调用的历史等价。
SolverError 区分 invalid_constraints、invalid_policy、not_initialized、invalid_initial_state、invalid_target、invalid_dt 和 numerical_failure。

默认 cross_and_return 允许越过目标后返回。显式 bypass 策略在制动不足时直接交付 `{target, 0, 0}`，
finished=true、mode=bypassed、issue=insufficient_braking_span；这是参考起点重置约定，零导数不是跳变过程的真实导数，旁路不承诺连续性或实际变化率限制。
同目标后续调用保留旁路模式与原因；改目标后从该 target、零 rate 重新规划，恢复 planned/none。
即使将旁路也必须先通过本拍目标与 dt 检查；无法表示的制动残差交付 numerical_failure，不使用布尔接口的 abort 路径。
