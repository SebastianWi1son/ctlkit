---
class: fact
generated: false
---
# Ramp — 行为契约

> 源码：`signal/ramp/core/ramp.hpp`（纯头文件） ｜ 血缘：cyclotron `FOC_MATH_SPEC.md` §3.2（已退役）；精确定义**以本文为准**

## 接口

```cpp
class Ramp {
public:
    Ramp(float max_rate);   // 速率上限（单位/秒）；构造后不可变
    float calc(float cmd, float dt);
    void reset();                    // prev_ = 0
    void set_state(float x);         // prev_ = x（bumpless transfer）
    float get_max_rate() const;      // 只读配置
    float get_state() const;         // 只读精确运行状态
private:
    float max_rate_, prev_;
};
```

## 计算

```
step = max_rate · dt
out  = cmd
if cmd > prev + step:  out = prev + step
if cmd < prev - step:  out = prev - step
prev = out                       # 关键：每帧都写回（含直通帧）
return out
```

- ⚠ **`max_rate = 0` → `step = 0` → 输出被拉回 `prev_`（初始 0）→ 冻结输出**，**不是直通**。
  这是 wheel 的历史语义；与 LPF 的 0=直通 冲突，属 D-1（`0` 语义统一）定案的输入之一。
- 无 dt 守卫（与 LPF 同）：调用方保证 `dt > 0`；`dt = NaN` 时两个比较均为假 → **原样透传 cmd**（静默）。

## 状态与复位

- 唯一状态 `prev_`（初始 0，`reset()` 清零，`set_state(x)` 注入）。
- 端点语义：比较为严格不等号（`cmd == prev ± step` 时走直通分支，`out = cmd`）——浮点下等价，无需关心。

## 用法约定

- PID 输出斜坡（`max_rate_out_ > 0` 时启用；PID 的 `0` = 关闭，**与 `Ramp(0)` = 冻结不同层**：PID 在计算时直接旁路，所以本原语自己的 0 语义始终是“冻结”）。
- SmoothPlanner 的限速级（`max_rate = 0` 时同样冻结，与 Ramp 一致）。
- 上层若要"0 = 不限速"的直通语义，应在调用点跳过 Ramp（cyclotron 的 P1 决策即此方案），
  而不是依赖 Ramp 内部行为。

## 可选独立检查

调用入口与前提见 [Signal 单步数值检查](README.md#signal-单步数值检查)；原有 calc 尚未自动接入。

## 受检调用入口

`<signal/ramp/solver/ramp_solver.hpp>` 定义 `ctl::signal::ramp::Solver`，内部持有一个 Ramp，拥有唯一持续运行状态；检查、结果契约与编排均为头文件实现。

```cpp
class Solver {
public:
    explicit Solver(float rate_max);
    Result solve(float cmd, float dt);
    SignalError set_state(float value);
    void reset();
    float get_state() const;
    SignalError configuration_error() const;
};
```

- 构造时缓存 check::validate_configuration(rate_max)，configuration_error 读取该错误；配置有效域见 [Signal 单步检查](README.md#signal-单步数值检查)。配置不可变，不替换非法配置。
- solve 先拒绝缓存的配置错误，再调用 check::validate_step；完整检查顺序与 dt 有效域见 Signal 单步检查。零 rate 保持原语冻结含义。
- 检查通过后推进 Ramp 副本，再检查实际输出有限；全部成功才提交副本。任何失败返回对应 SignalError，value_ 为 NaN，既有状态保持。
- set_state 先检查配置，再要求注入值有限；失败返回 invalid_configuration 或 invalid_state，并保持状态；成功返回 none。
- reset 清零运行状态，不清除配置错误；get_state 读取实际 Ramp 状态。
- solver/contracts/result.hpp 的 Result 包含 value_ 和 error_；默认值为 NaN 和 numerical_failure。只有 error_ 为 none 的 value_ 才可作为有效输出。

黄金轨迹复用已提交的 Ramp CSV 及其容差；拒绝拍、恢复、注入、复位和溢出短路性质见 tests/ramp_solver_test.cpp，单处缺陷验证见 tests/test_ramp_solver_mutations.py。

## 变更历史

| 版本 | 变更 |
|---|---|
| v0.0.1 | 库化（`foc::algo` → `ctl`），行为未变 |
