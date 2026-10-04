---
class: fact
generated: false
---
# 行为契约（Specs）

> 本目录是 ctlkit 的**唯一事实源**：描述每个组件「现在是什么行为」。
> 与源码不一致时以源码为准，并**立即**修正本目录；任何行为改动必须同步更新本目录 + `tests/`。
> 未来打算怎么做（设计稿）在 `../design/`；为什么这么做（调研）在 `../research/`；排期在 `../roadmap.md`。
>
> **期望值来源**：`tests/` 里的数值期望**只**从 `oracle/` 生成的黄金向量（`tests/golden/*.csv`）读；
> oracle 的定义、外借尺子与容差推导见 `oracle/README.md`（规则见 `AGENTS.md` §2）。

## 全局约定

| 约定 | 规则 |
|---|---|
| 语言/依赖 | C++17；纯 `float`；无 STL / 无堆 / 无异常 |
| 时间单位 | 秒（`dt` 由调用方每拍传入） |
| `0` 语义（已统一，D-1 定案） | 分三类：① **`0` = 不限幅**（`limit_out_` / `limit_i_`）；② **`0` = 关闭特性**（`thresh_i_sep_` / `max_rate_out_`，PID 层）；③ **`0` = 自然退化值**（`d_filter_Tf_=0` 直通、`Deadzone.range=0` 直通） |
| 原语层保留自己的语义 | `Ramp(0)` = **冻结输出**（不是“关闭”）；PID 关闭斜坡时在**构造期**把速率归一化为“无上限”，不改 `Ramp` 的 0 语义、也不依赖它 |
| dt 守卫 | 仅 PID 内部有，精确边界与故障出口见 [PID 契约](pid.md)；LPF / Ramp / SmoothPlanner **无守卫**，调用方保证 `dt > 0` |
| 限幅 | 对称 `clamp(x, ±limit)`；非对称限幅为候选 A3（未实现） |
| 状态注入 | `LPF` / `Ramp` / `SmoothPlanner` 有 `set_state(x)`；PID 的积分/增益注入与完整初始化见 [PID 契约](pid.md)；`Deadzone` 无状态，不需要 |
| 复位语义 | `reset()` 只清运行时状态，不动配置；`PID::reset()` 不清 ramp/LPF 配置（构造时固定） |

## 命名空间与模块布局

类型直接定义在所属模块作用域，不保留 ctl 根作用域的旧类型别名或旧包含路径。

| 模块 / 作用域 | 类型 | 包含头 | CMake 目标 / 依赖 |
|---|---|---|---|
| pid / ctl::pid | PID；Gains、Limits、Tunings、Config、Ports、State、Status、InitialState | `<pid/pid.hpp>`；支撑类型 `<pid/pid_types.hpp>` | ctlkit::pid，公开依赖 signal |
| signal / ctl::signal | LPF、Ramp、Deadzone | `<signal/lpf.hpp>`、`<signal/ramp.hpp>`、`<signal/deadzone.hpp>` | ctlkit::signal，无其他模块依赖 |
| planning / ctl::planning | SmoothPlanner | `<planning/smooth_planner.hpp>` | ctlkit::planning，公开依赖 signal |

每个模块拥有 inc/公开路径、src/实现与自己的 CMakeLists.txt；根目录不再设置 inc/src。
外层 ctl 表示库，内层作用域表示模块；源码统一使用 namespace ctl::模块名 的 C++17 写法。
类外成员定义仍写 PID::calc 等类限定符；这与外层 namespace 的限定职责不同。

链接 ctlkit::ctl 可一次取得所有模块与版本头；只链接单模块时，公开 include 和依赖按上表传递。
版本唯一来源在根 version.hpp。这次路径和实际类型身份迁移属于 1.0.0 的破坏性改动，
下游必须更新包含路径、调用类型和构建输入并重新编译；算法字段与行为契约保持不变。

## 组件索引

| 组件 | 契约 | 上游血缘 | 备注 |
|---|---|---|---|
| `PID` | [pid.md](pid.md) | lunokhod wheel → cyclotron/foc → ctlkit | 候选清单 A/B/C/D 的主对象 |
| `LPF` | [lpf.md](lpf.md) | 同上 | PID 的 D 项滤波、SmoothPlanner 的两级圆角共用 |
| `Ramp` | [ramp.md](ramp.md) | 同上 | PID 输出斜坡、SmoothPlanner 限速共用 |
| `SmoothPlanner` | [smooth_planner.md](smooth_planner.md) | 同上（`set_state` 由 cyclotron 侧补齐） | 对齐/模式切换需要 bompless |
| `Deadzone` | [deadzone.md](deadzone.md) | cyclotron/foc（源自 lunokhod） | 唯一无状态组件；软/硬两模式；`range<=0` 直通 |
