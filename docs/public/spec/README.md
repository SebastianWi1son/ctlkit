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
| dt 守卫 | 仅 PID 内部有，精确边界与故障出口见 [PID 契约](pid.md)；LPF / Ramp / SmoothPlanner **无守卫**，调用方保证 `dt > 0` |
| 限幅 | PID 输出与积分使用独立带符号区间；重载、默认值与有效范围见 [PID 契约](pid.md#限幅区间与迁移) |
| 状态注入 | `LPF` / `Ramp` / `SmoothPlanner` 有 `set_state(x)`；PID 的积分/增益注入与完整初始化见 [PID 契约](pid.md)；`Deadzone` 无状态，不需要 |
| 复位语义 | `reset()` 只清运行时状态，不动配置；`PID::reset()` 不清 ramp/LPF 配置（构造时固定） |

## 命名空间与模块布局

类型直接定义在所属模块作用域，不保留 ctl 根作用域的旧类型别名或旧包含路径。

| 模块 / 作用域 | 类型 | 包含头 | CMake 目标 / 依赖 |
|---|---|---|---|
| pid / ctl::pid | PID；Gains、LimitMode、LimitRange、Limits、Tunings、Config、Ports、State、Status、InitialState | `<pid/pid.hpp>`；支撑类型 `<pid/pid_types.hpp>` | ctlkit::pid，公开依赖 signal |
| signal / ctl::signal | LPF、Ramp、Deadzone | `<signal/lpf.hpp>`、`<signal/ramp.hpp>`、`<signal/deadzone.hpp>` | ctlkit::signal，无其他模块依赖 |
| planning / ctl::planning | SmoothPlanner | `<planning/smooth_planner.hpp>` | ctlkit::planning，公开依赖 signal |

每个模块拥有 inc/公开路径、src/实现与自己的 CMakeLists.txt；根目录不再设置 inc/src。
外层 ctl 表示库，内层作用域表示模块；源码使用 C++17 的嵌套 namespace 写法。
本次开发中的梯形轨迹进一步使用组件作用域，见下方声明说明；既有组件的类型身份不随本次调整迁移。
类外成员定义仍写 PID::calc 等类限定符；这与外层 namespace 的限定职责不同。

链接 ctlkit::ctl 可一次取得所有模块与版本头；只链接单模块时，公开 include 和依赖按上表传递。
版本唯一来源在根 version.hpp。这次路径和实际类型身份迁移属于 1.0.0 的破坏性改动，
下游必须更新包含路径、调用类型和构建输入并重新编译；该次目录迁移的算法行为保持；同一未发布 1.0.0 中的限幅配置变更及迁移统一见 PID 契约。

## 组件索引

| 组件 | 契约 | 上游血缘 | 备注 |
|---|---|---|---|
| `PID` | [pid.md](pid.md) | lunokhod wheel → cyclotron/foc → ctlkit | 候选清单 A/B/C/D 的主对象 |
| `LPF` | [lpf.md](lpf.md) | 同上 | PID 的 D 项滤波、SmoothPlanner 的两级圆角共用 |
| `Ramp` | [ramp.md](ramp.md) | 同上 | PID 输出斜坡、SmoothPlanner 限速共用 |
| `SmoothPlanner` | [smooth_planner.md](smooth_planner.md) | 同上（`set_state` 由 cyclotron 侧补齐） | 对齐/模式切换需要 bompless |
| `Deadzone` | [deadzone.md](deadzone.md) | cyclotron/foc（源自 lunokhod） | 唯一无状态组件；软/硬两模式；`range<=0` 直通 |

## 梯形轨迹（开发中）

这部分正在开发，核心已列入构建；完整规划器与运行时检查尚未实现，不属于上表已验收组件。
公开梯形轨迹类型位于 `ctl::planning::trapezoid`；core 与 planner 是职责分组，不另建公开层级命名空间。

| 分组 / 头文件 | 内容 |
|---|---|
| core / `planning/inc/planning/trapezoid/core/trapezoid_core.hpp` | 当前包含 `ReferenceState`、`RateTrapezoidConstrains`、`Phase`、`RateTrapezoidProfile` 及 `RateTrapezoidCore::plan`、`evaluate` 声明 |
| planner / `planning/inc/planning/trapezoid/planner/trapezoid_planner.hpp` | BrakingPolicy、TargetDecision 与 decide_target 声明；保留完整 TrapezoidPlanner 的声明空间 |

planner 头引用 core 头；core 头不引用 planner 头。decide_target 的定义位于
`planning/src/trapezoid/planner/trapezoid_planner.cpp`，制动不足判断在匿名 namespace 内。
完整 TrapezoidPlanner 的构造、initialize 和 clac 仍只有预留声明，尚无在线执行实现。

用户回填中的 `planning/inc/planning/trapezoid/core/core.cpp` 已列入 `ctlkit::planning`
的构建输入；头文件也列入目标供编辑器显示，不作为独立翻译单元编译。
顶层 CMake 配置开启编译数据库导出，生成的编译命令文件用于编辑器获取 include 路径和 C++17 配置。

### 核心与基础公式

`RateTrapezoidCore::plan(start, target, constrains, start_rate = 0.0f)` 是唯一的 plan 声明，
接收起始参考 rate；省略 start_rate 时从零 rate 起步，结束 rate 均为零。
三段分别为匀加速、匀 rate、匀减速；短变化量的匀 rate 段时长为零。
起始 rate 与目标反向时，允许先背离起点后转向目标；value/rate 连续，accel 可跳变。
`evaluate(profile, elapsed)` 按绝对轨迹时间定位阶段，阶段内使用匀加速度解析式；
到达或超过总时长返回 target、零 rate 和零 accel。零变化量的合法静止输入产生零时长轨迹。

核心调用方须保证输入有限、max_rate/max_accel 为正、起始 rate 绝对值不超过 max_rate，
所有内部运算可表示。evaluate 要求 elapsed 有限且非负。
核心允许越过目标后返回：方向由目标相对自然停止点的位置决定；第一恒 accel 段可以
先减速到零再反向加速，仍使用三个 Phase。start 等于 target 且 rate 非零时也需要制动返回。
核心不执行运行时检查；NaN/Inf、非法约束、越限初始 rate 和不能表示的内部运算不在本批有效输入域内。

基础公式位于 `planning/inc/planning/trapezoid/core/math.hpp`，作用域为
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
math 不做钳位或默认值回退。core.cpp 只保留 plan 与 evaluate 两条主流程；
plan 保留静止处理与轨迹组织，evaluate 保留终点保持、阶段定位与参考输出。
私有辅助位于 `planning/src/trapezoid/core/profile_helpers.hpp` 和
`planning/src/trapezoid/core/profile_helpers.cpp`，使用内部 detail 作用域，不通过公开 include 路径导出。
calculate_direction 根据停止点选择方向，calculate_phase_timing 选择三角形/梯形并求阶段时长，
evaluate_phase_reference 求单段参考，construct_next_phase 在匿名 namespace 内衔接相邻阶段，
construct_profile 组装完整三段轨迹。此次搬运保持函数体与公式运算次序。
本次公式拆分重排部分 float 运算，数学关系保持，不承诺与拆分前逐位相等。

### 制动不足的目标选择

`decide_target(start, request, constraints, start_rate, policy)` 是无状态的单次目标选择入口，
输入必须满足 core 的前提，policy 必须为声明的枚举值。它不负责时间推进、退出旧轨迹或重新初始化。

| BrakingPolicy | 行为 |
|---|---|
| cross_and_return | 总是调用 core 生成轨迹；制动不足时越过目标后返回 |
| bypass | 当 rate 非零、目标在当前变化方向上且 remaining_span 严格小于 rate²/(2·max_accel) 时旁路，否则正常规划 |

制动跨度恰好相等时仍规划；零 rate 的近目标和当前变化方向背后的目标不触发旁路。
同值目标且非零 rate 属于制动不足，bypass 可以旁路；cross_and_return 则规划返回。
TargetDecision 的 request_ 始终保留输入；planned 模式的 issue_ 为 none，profile_ 可用；
bypassed 模式的 issue_ 为 insufficient_braking_span，调用方直接使用 request_，不得求值 profile_。
旁路不提供规划导数，也不承诺 value/rate 连续或 rate/accel 上限。
调用方负责清理旧轨迹、报告旁路原因，以及明确后续恢复规划的参考起点和 rate；本批不擅自指定该状态策略。
