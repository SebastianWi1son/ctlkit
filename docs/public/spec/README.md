# 行为契约（Specs）

> 本目录是 ctlkit 的**唯一事实源**：描述每个组件「现在是什么行为」。
> 与源码不一致时以源码为准，并**立即**修正本目录；任何行为改动必须同步更新本目录 + `tests/`。
> 能力选择与接入从 [使用入口](../README.md) 开始；本页维护全库约定、真实入口和构建映射。
>
> **验证依据**：数值期望来自独立 oracle 黄金向量、外借参考或注明推导的解析值与性质。
> 依据、容差与变异验证见 [oracle 说明](../../../oracle/README.md)；贡献规则见 [仓库边界](../../../AGENTS.md)。

## 全局约定

| 约定 | 规则 |
|---|---|
| 语言/依赖 | C++17；算法使用 `float`；无堆分配与异常，使用标准数学设施 |
| 浮点收缩 | PID 与梯形实现文件不做隐式乘加融合，纯头组件随下游设置，见 [浮点收缩政策](#浮点收缩政策) |
| 时间单位 | 秒（`dt` 由调用方每拍传入） |
| `0` 语义 | PID 区间启用与零端点分开表达，见 [PID 契约](pid.md#限幅区间与迁移)；分离阈值零表示关闭，Tf 零直通，Deadzone.range 零直通 |
| 原语层保留自己的语义 | Ramp(0) 冻结；LPF 的 Tf 零直通 |
| dt 守卫 | PID 使用 [周期策略](pid.md#周期策略)；LPF/Ramp/SmoothPlanner/梯形受检入口拒绝非有限或非正 dt；原语 calc 不自动受检，Deadzone 不接收 dt |
| 限幅 | PID 输出与积分使用独立带符号区间；重载、默认值与有效范围见 [PID 契约](pid.md#限幅区间与迁移) |
| 状态注入 | `LPF` / `Ramp` / `SmoothPlanner` 有 `set_state(x)`；PID 的积分/增益注入与完整初始化见 [PID 契约](pid.md)；`Deadzone` 无状态，不需要 |
| 复位语义 | `reset()` 只清运行时状态，不动配置；`PID::reset()` 不清 D 滤波等配置（构造时固定） |

## 命名空间与模块布局

类型真实定义在所属组件作用域；家族共享类型与判断留在模块作用域，不保留旧类型或检查函数的兼容别名。

| 模块 / 作用域 | 类型 | 包含头 | CMake 目标 / 依赖 |
|---|---|---|---|
| pid / ctl::pid | PID、Core、History、StepInput、Candidate、Diagnostics、StepStatus、CoreError、Result、Error；Gains、LimitMode、LimitRange、Limits、Tunings、Config、Ports、State、Status、InitialState、PeriodPolicy、PeriodAction、Snapshot | `<pid/solver/pid_solver.hpp>`；`<pid/core/pid.hpp>`；配置 `<pid/core/contracts/configuration.hpp>` | ctlkit::pid，公开依赖 lpf、common |
| signal/lpf / ctl::signal::lpf | LPF；受检入口 Solver、Result | `<signal/lpf/core/lpf.hpp>`；`<signal/lpf/solver/lpf_solver.hpp>` | ctlkit::lpf，依赖 common，纯头文件 |
| signal/ramp / ctl::signal::ramp | Ramp；受检入口 Solver、Result | `<signal/ramp/core/ramp.hpp>`；`<signal/ramp/solver/ramp_solver.hpp>` | ctlkit::ramp，依赖 common，纯头文件 |
| signal/deadzone / ctl::signal::deadzone | Deadzone；受检入口 Solver、Result | `<signal/deadzone/core/deadzone.hpp>`；`<signal/deadzone/solver/deadzone_solver.hpp>` | ctlkit::deadzone，依赖 common，纯头文件 |
| planning/smooth_planner / ctl::planning::smooth_planner | SmoothPlanner；受检入口 Solver、State、Result | `<planning/smooth_planner/core/smooth_planner.hpp>`；`<planning/smooth_planner/solver/smooth_planner_solver.hpp>` | ctlkit::smooth_planner，依赖 lpf、ramp、common，纯头文件 |
| planning/trapezoid / ctl::planning::trapezoid | RateTrapezoidPlanner、RateTrapezoidSolver、RateTrapezoidConstrains、RateTrapezoidProfile、ReferenceState、BrakingPolicy、SolverResult、SolverError、Phase、TargetMode、TargetIssue、TargetDecision | `<planning/trapezoid/core/trapezoid.hpp>`；`<planning/trapezoid/solver/trapezoid_solver.hpp>` | ctlkit::trapezoid，依赖 common，需编译 cpp |
| common / 标准数学设施 | 浮点编译模式约束 | `<common/numeric_predicates.hpp>` | ctlkit::common；既有 ctlkit::shared 是同一仅头目标的别名 |

include 路径统一相对仓库根；各模块与可独立消费的组件维护自己的 CMakeLists.txt。目录职责见下文「组织与声明约定」。
外层 ctl 表示库，pid 为单成员模块作用域；signal/planning 下使用与组件目录同名的作用域。源码使用 C++17 嵌套 namespace 写法，梯形保持 ctl::planning::trapezoid。
类外成员定义仍写 PID::calc 等类限定符；这与外层 namespace 的限定职责不同。

链接 ctlkit::ctl 可一次取得所有模块与版本头；只链接单模块时，公开 include 和依赖按上表传递。
当前版本与兼容政策见 [项目入口](../../../README.md#版本与兼容)。旧包含路径和根作用域类型不提供上游兼容转发；下游迁移须更新头路径、类型及构建输入并重新编译。PID 旧标量限幅配置的迁移见 [PID 契约](pid.md#限幅区间与迁移)。手工构建统一添加仓库根包含路径，实现文件列表见 [接入指南](../README.md#手工构建)。

## 组件索引

| 组件 | 契约 | 主要内容 |
|---|---|---|
| PID | [pid.md](pid.md) | 控制计算、配置、周期、积分策略、端口、状态与诊断 |
| LPF | [lpf.md](lpf.md) | 一阶滤波、状态及受检调用 |
| Ramp | [ramp.md](ramp.md) | 变化率限制、状态及受检调用 |
| SmoothPlanner | [smooth_planner.md](smooth_planner.md) | Ramp 与两级 LPF 组合、完整三层状态及受检调用 |
| Deadzone | [deadzone.md](deadzone.md) | 无状态软/硬死区及受检调用 |
| Trapezoid | [trapezoid.md](trapezoid.md) | 离线轨迹、在线重规划、制动策略及浮点前提 |

SmoothPlanner 的独立组合检查及其调用前提见 [组件契约](smooth_planner.md#独立组合检查)。

## 共享数值谓词

有限性判断统一直接使用 `<cmath>` 的 `std::isfinite`：所有有限 float（含负值、正负零与次正规数）为 true，NaN/正负 Inf 为 false。
不再定义库级、模块级或 PID 私有的 is_finite 包装函数；错误分类与符号政策仍由使用它的检查函数决定。
`<common/numeric_predicates.hpp>` 仅包含标准数学设施并集中拒绝 fast-math/finite-math-only；
`<signal/shared/numeric_predicates.hpp>` 与 `<planning/shared/numeric_predicates.hpp>` 保留包含路径、转发编译模式约束，不定义谓词命名空间或别名。
编译模式约束不代替各组件的输入域和中间量检查。

## 组织与声明约定

PID 的两个真实入口为 pid/core/pid.hpp 与 pid/solver/pid_solver.hpp；旧 pid/pid.hpp 与 pid/pid_types.hpp 已按用户要求移除，调用方直接包含实际入口或所属契约头。
Core::calc 接收配置、历史和本拍输入，完成整个控制周期的数学计算及中间数值检查，返回候选而不修改持久状态。core/terms/derivative.hpp 与 integral.hpp 保存 detail 中的内部微分、积分实现；IntegralResult 随积分实现隐藏。单拍主流程是 core/kernel.hpp 声明、core/kernel_impl.hpp 定义的 detail::step 模板，输出限制 detail::calc_output 与它同在 kernel_impl.hpp；core/pid.cpp 保存 Core 的两种入口和全功能实例，Core 两种入口与 PID 共用这条计算流程，按需诊断见 [PID 契约](pid.md#按需运行诊断)。
PID 在 solver/pid_solver.cpp 中检查配置与输入、执行 dt 策略、提交完整候选、保持拒绝拍状态并管理生命周期；calc 与 solve 的交付区别见 [PID 契约](pid.md)。
契约按职责分为两处：core/contracts 的 configuration.hpp 保存算法配置，history.hpp 保存运行历史，step.hpp 保存 State、Diagnostics、StepStatus、StepInput、Candidate 和 CoreError；solver/contracts 的 input.hpp 保存 Ports/InitialState，result.hpp 保存 Status/Result，error.hpp 保存 Error。CoreError 报告单拍成功、数值失败或跟踪配平不可达，由 PID 映射为对应的受检调用错误；StepStatus 不含 dt 策略标志，PID 将算法标志与本拍 dt 判断合成为 Status，core 不依赖 solver；小型数学与检查优先仅头，完整计算和编排保留两份 .cpp。
既有调用签名、配置/端口/观测字段的兼容范围见 PID 契约；内部运行历史由 History 集中持有，不承诺私有对象布局或 ABI。

目录表达职责，命名空间表达组件及检查归属，不增加 core 命名空间。组件专属检查位于成员作用域的 check 下；Signal 共享标量检查仍位于 ctl::signal::check。
契约类型、模板、小型数学和检查优先头文件；LPF/Ramp/Deadzone 与短组合 SmoothPlanner 的原语和独立检查均为头文件实现，类内定义隐式 inline，自由函数显式 inline。
PID 编排与候选计算、梯形规划构造与在线编排保留 cpp；梯形 solver/check 全部仅头，配置、输入、结构、参考与规划数值检查、制动判断及单次目标决策定义在各自头文件。
完整受检入口见 [LPF 契约](lpf.md#受检调用入口)、[Ramp 契约](ramp.md#受检调用入口)、[SmoothPlanner 契约](smooth_planner.md#受检调用入口) 与 [Deadzone 契约](deadzone.md#受检入口)。
PID/梯形的既有 nodiscard 保持；LPF/Ramp/SmoothPlanner 的 calc 允许仅推进状态而丢弃输出，Deadzone 的既有 calc 声明同样保留。调用方按各入口的实际声明处理返回值。

## 按需构建

| 目标 | 直接依赖 / 内容 | 独立 add_subdirectory 路径 |
|---|---|---|
| ctlkit::common（ctlkit::shared 兼容别名） | 仅头，无其他依赖 | common |
| ctlkit::lpf | common；LPF core、Solver 与独立检查，INTERFACE 仅头 | signal/lpf |
| ctlkit::ramp | common；Ramp core、Solver 与独立数值检查，INTERFACE 仅头 | signal/ramp |
| ctlkit::deadzone | common；Deadzone core 与受检 Solver，INTERFACE 仅头 | signal/deadzone |
| ctlkit::signal_shared | common；Signal 共享标量检查，INTERFACE 仅头 | signal/shared |
| ctlkit::pid | lpf、common；PID 全部实现 | pid |
| ctlkit::smooth_planner | lpf、ramp、common；SmoothPlanner core、Solver 与组合检查，INTERFACE 仅头 | planning/smooth_planner |
| ctlkit::trapezoid | common；梯形 core、检查及在线 Solver | planning/trapezoid |
| ctlkit::signal | lpf、ramp、deadzone、signal_shared；INTERFACE 聚合 | signal |
| ctlkit::planning | smooth_planner、trapezoid；INTERFACE 聚合 | planning |
| ctlkit::ctl | pid、signal、planning；INTERFACE 聚合 | 仓库根 |

各入口自动导入尚未存在的依赖，公开传递仓库根 include 路径与 C++17 要求。通常只需 add_subdirectory 仓库根并链接所需目标；只构建该消费目标时，不编译其他已声明但无依赖关系的组件。
各组件递归收集本目录的 hpp 并用 target_sources 登记：仅头目标通过 INTERFACE 传递，静态目标按 PRIVATE 保存，使尚未被 include 的头也出现在 IDE 的目标模型中。CONFIGURE_DEPENDS 在构建时检测头文件增删并触发 CMake 重生成；CLion 的模型刷新仍须重新加载 CMake，不能保证创建文件后立即自动刷新。新增 cpp 仍显式加入构建列表。
裸 cmake --build 默认构建全部非排除目标；需要裁剪时构建指定消费目标，或只 add_subdirectory 上表的独立路径。
仅 PID 与梯形生成静态归档，纯头组件及 signal/planning 聚合目标均不生成静态归档；使用 CMake 的既有模块目标无需改链接名，手工链接归档的调用方须更新列表。
单组件目标包含该组件的 core 与独立检查，不提供分层构建目标。构建了对象不等于最终固件链接了对象，链接体积仍取决于链接器策略。
消费验证位于 tests/test_module_build.py：检查真实消费程序编译、链接、运行、直接目标依赖与实际构建对象集合；同一组消费头跨两个翻译单元链接验证 inline 定义，并以错误扩大 PID 依赖的变异确认裁剪门禁有效。
它同时检查只有库实现文件的编译命令带 `-ffp-contract=off`，下游自己的翻译单元不带。

### 浮点收缩政策

编译器把 `a*b + c` 隐式融合成一条乘加指令时只舍入一次，结果可能和逐步舍入差最后一位；Cortex-M4F、启用 FMA 指令集的 x86（如 `-march=native`）都会这样做，GCC 的 C++ 默认允许这种融合。
是否融合取决于编译器怎样内联和排布每个公式，所以同一段运算出现在两条调用路径里时，可能在最后一位上不同。

- PID 与梯形两个静态目标用 GCC/Clang 编译自身实现文件时，私有地加 `-ffp-contract=off`，库实现按逐步舍入的 binary32 运算执行，不随内联变化。源码中显式调用的 `std::fma` 不受影响。PID 目标同时私有地加 `-fsigned-zeros`，原因见 [PID 完整数值异常保护](pid.md#完整数值异常保护)。
- 这个选项不传给下游。纯头组件（LPF、Ramp、Deadzone、SmoothPlanner）在下游的翻译单元里编译，按下游自己的浮点选项执行。
- 黄金向量按推导出的容差比对，不要求逐位相同；隐式融合造成的末位差异在容差之内。
- 不经 CMake 手工编译 PID 或梯形实现文件，或使用 GCC/Clang 以外的编译器时，下游可以自行加等效选项；不加时库仍满足契约，只是实现内部的舍入随内联变化。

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
独立检查不能代替调用方状态管理；自动受检入口使用各组件 Solver，原语仍要求调用方满足前提。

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

完整定义见 [梯形契约](trapezoid.md)，包括 [在线受检 Solver](trapezoid.md#在线受检-solver)、[算法与基础公式](trapezoid.md#算法与基础公式)和 [严格浮点前提](trapezoid.md#停止点残差与共同求解)。
