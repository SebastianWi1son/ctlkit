---
class: fact
generated: false
---
# SmoothPlanner — 行为契约

> 源码：`planning/smooth_planner/core/smooth_planner.hpp`（纯头文件）
> 血缘：cyclotron `FOC_MATH_SPEC.md` §3.3（已退役；与 legacy `dsp_traj` 完全同构）；精确定义**以本文为准**

## 接口

```cpp
class SmoothPlanner {
public:
    SmoothPlanner(float max_rate, float Tf);
    float calc(float cmd, float dt);
    void reset();               // ramp/f1/f2 全清零
    void set_state(float x);    // ramp/f1/f2 三层状态统一置 x（bumpless transfer）
    void set_state(const State &state); // 完整快照注入
    float get_max_rate() const;
    float get_time_constant() const;
    State get_state() const;
private:
    Ramp ramp_;
    LPF f1_, f2_;
};
```

## 计算

```
ramped = ramp_.calc(cmd, dt)          # 梯形限速（max_rate）
return f2_.calc(f1_.calc(ramped, dt), dt)   # 两级一阶 LPF（同一 Tf）→ S 曲线圆角
```

即：**先限速、后两级平滑**。`max_rate` 决定梯形斜坡，`Tf` 决定拐角圆滑度（越大越平滑、滞后越大）。

## 状态与复位

- 三层状态：`ramp_.prev_`、`f1_.prev_`、`f2_.prev_`（初始 0）。
- `reset()`：三层全清零。
- `set_state(x)`：三层统一置 `x`——**整体注入**，用于统一接管值。完整快照注入保留三个不同阶段的历史，不将它们强行统一。
  用途：对齐完成 / 模式切换时把规划器同步到当前物理量，避免首帧从 0 渐变造成阶跃。
  （此接口由 cyclotron 侧补齐，等价 legacy `dsp_traj` 的 `ramp_target/filter1/filter2 = settled` 三行赋值。）

`<planning/smooth_planner/core/contracts/state.hpp>` 的 State 包含 ramp_、filter_first_、filter_second_，默认均为零。
get_state 返回真实三层状态的值副本；set_state(State) 分别恢复各层，原有 set_state(float) 保持统一注入语义。配置不包含在运行快照中。

## 继承的语义注意

- `max_rate = 0` → Ramp 层冻结（见 `ramp.md`）。统一初始化/注入后三层相同，输出保持该值；完整快照中的两级滤波状态若不同，仍会朝冻结的 Ramp 值演化。
- `Tf = 0` → 两级 LPF 均直通，退化为纯 Ramp。
- 无 dt 守卫，调用方保证 `dt > 0`。

## 独立组合检查

公开头 `<planning/smooth_planner/solver/check/checks.hpp>`，纯函数作用域 `ctl::planning::smooth_planner::check`；
错误类型复用 [SignalError](README.md#signal-独立检查)，没有新增 signal→planning 依赖。
contracts/stage_values.hpp 中 StageValues 的 ramp_、filter_first_、filter_second_ 是调用方提供的三个标量；
这不是读取 SmoothPlanner 私有状态的接口，也不承诺精确运行快照或自动更新。

| 函数 | 条件 / 失败 |
|---|---|
| validate_configuration_finite(rate_max, time_constant) | 两配置均有限，否则 invalid_configuration；仅检查有限性 |
| validate_state(state) | 三层状态均有限，否则 invalid_state |
| validate_candidate(candidate) | 三层候选均有限，否则 numerical_failure |
| validate_step_numerics(rate_max, time_constant, value_command, dt, state_previous, state_candidate) | 依次校验配置、输入、全部初始状态、dt、全部候选，再复用 Ramp 与两级 LPF 的 validate_step |

通过返回 none；组合检查仍以非负 rate_max/time_constant 为调用前提；底层 [Signal 单步检查](README.md#signal-单步数值检查) 已自行完整验证配置，但本组合入口前置的 validate_configuration_finite 仍只检查有限性，不据负配置定义整个组合入口的错误优先级。
第一 LPF 使用 candidate.ramp_ 和 previous.filter_first_，第二 LPF 使用 candidate.filter_first_ 和 previous.filter_second_。
所有值由调用方计算或维护；函数只检查这些已提供数值的表示性，不验证候选确实源自所述计算，或初始状态确实等于组件内部状态。
不能单靠这些函数保证真实 calc 故障拍不部分写入或状态回滚；原有 calc、reset、set_state 尚未接入，零配置语义保持。
函数不改变输入，不钳位、不静默回退；不安全数学编译模式由复用的 signal 检查实现拒绝。

## 受检调用入口

`<planning/smooth_planner/solver/smooth_planner_solver.hpp>` 定义 `ctl::planning::smooth_planner::Solver`，内部仅持有一个 SmoothPlanner 作为持续运行状态。

```cpp
class Solver {
public:
    explicit Solver(float rate_max, float time_constant);
    Result solve(float cmd, float dt);
    ctl::signal::SignalError set_state(float value);
    ctl::signal::SignalError set_state(const State &state);
    void reset();
    State get_state() const;
    ctl::signal::SignalError configuration_error() const;
};
```

- check/configuration.hpp 的 validate_configuration 组合 Ramp 与 LPF 的完整配置规则；速率和时间常数均须有限且非负。Solver 构造时缓存其错误，不替换非法配置，reset 不清除配置错误。
- check/step.hpp 的 validate_step(rate_max, time_constant, value_command, dt, state_previous) 可独立调用，按配置 → 外部输入 → 全部既有状态 → dt → 运算安全的顺序检查；dt 必须有限且严格为正。
- 单步检查复用 Ramp/LPF 的受检条件，并用原语在局部快照上计算 Ramp 与第一滤波的实际输出，作为下一层的检查输入；不要求调用方提供候选值，不改变输入快照。中间量保护及零配置语义遵循各原语契约。
- solve 按 check::validate_step 的顺序与错误类别给出结果，但每一级只算一次：不再逐拍检查配置；三层状态只可能经构造、reset、set_state 与成功的 solve 写入有限值，因此不逐拍检查。Ramp 跨度 `max_rate·dt` 与两级共用的一组 LPF 权重只在 dt 与上次接受的不同时重算，运算顺序与原语相同，结果与 SmoothPlanner::calc 逐位相同；`Tf + dt` 溢出在准备时拒绝，被拒绝的 dt 不会留下已准备的标记。
- 每拍在真实快照上依次计算 Ramp 与两级 LPF：Ramp 用到的上界（及未越上界时的下界）先检查有限，第二级输出最后检查有限（第一级的非有限值必然传到第二级）；全部通过才一次写回三层状态。失败返回对应 SignalError，value_ 为 NaN，三层运行状态全部保持。
- 两种 set_state 都先拒绝配置错误，再检查所有待注入值有限；任何失败返回错误并保持全部状态，成功返回 none。reset 清零全部状态，get_state 返回实际快照。
- solver/contracts/result.hpp 的 Result 包含 value_ 和 error_；默认 NaN 与 numerical_failure，仅 none 表示有效输出。

原有 checks.hpp 与 StageValues 接口继续保留上述独立组合检查语义，Solver 使用新增的完整检查与真实 State 快照。
受检输出复用已提交的 planner_step.csv 与原容差；状态复制、拒绝拍、恢复、零配置和短路边界性质，按本节与 Ramp/LPF 公式逐位比对、无缓存孪生实例比对，以及与 check::validate_step 的错误类别逐格比对见 tests/smooth_solver_test.cpp，变异与输出保护验证见 tests/test_smooth_solver_mutations.py。

## 变更历史

| 版本 | 变更 |
|---|---|
| v0.0.1 | 库化（`foc::algo` → `ctl`），行为未变；收录 cyclotron 的 `set_state` |
