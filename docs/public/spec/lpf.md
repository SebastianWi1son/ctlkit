---
class: fact
generated: false
---
# LPF — 行为契约

> 源码：`signal/lpf/core/lpf.hpp`（纯头文件） ｜ 血缘：cyclotron `FOC_MATH_SPEC.md` §3.1（已退役）；精确定义**以本文为准**

## 接口

```cpp
class LPF {
public:
    LPF(float Tf);      // Tf: 时间常数（秒）；构造后不可变
    float calc(float raw, float dt);
    void reset();                // prev_ = 0
    void set_state(float x);     // prev_ = x（bumpless transfer）
    float get_time_constant() const; // 只读配置
    float get_state() const;         // 只读精确运行状态
private:
    float Tf_, prev_;
};
```

## 计算

```
alpha = dt / (Tf + dt)
prev_ = alpha · raw + (1 - alpha) · prev_
return prev_
```

- `Tf = 0` → `alpha = 1` → **直通**（`dt/(0+dt)`，无除零）；这是 0=disabled 语义的原始出处。
- **无 dt 守卫**：`calc` 不检查 `dt`；调用方必须保证 `dt > 0`（`dt = 0` 且 `Tf > 0` 时得到 `alpha = 0`，输出冻结；`dt = 0` 且 `Tf = 0` 时为 `0/0`，输出 NaN；`dt = NaN` → 输出 NaN（无守卫）；
  `dt < 0` 行为未定义）。这是与 PID 的刻意差异——LPF 是最底层原语，不做策略性兜底。

## 状态与复位

- 唯一状态 `prev_`（初始 0，`reset()` 清零，`set_state(x)` 注入）。
- 注入语义：`prev_` 直接赋值，下一拍从 `x` 连续演化（无跳变）。

## 用法约定

- PID 的 D 项滤波（`d_filter_Tf_` 校验后用于内部 LPF；PID 的候选/拒绝策略见 [PID 契约](pid.md)）。
- SmoothPlanner 的两级圆角（同一 `Tf` 先用两级，构成二阶低通）。
- 与 Ramp 的 0 语义**不同**：LPF 的 0 = 直通；Ramp 的 0 = 冻结（见 `ramp.md`；0 语义已定案，docs/shared/roadmap.md §6 D-1）。

## 可选独立检查

调用入口与前提见 [Signal 单步数值检查](README.md#signal-单步数值检查)；原有 LPF::calc 尚未自动接入。

## 受检调用入口

`<signal/lpf/solver/lpf_solver.hpp>` 定义 `ctl::signal::lpf::Solver`；原语 LPF 的作用域与构建身份见 [契约索引](README.md#命名空间与模块布局)。
Solver 内持有一个 LPF，拥有唯一持续运行状态；独立检查、结果契约与编排均为头文件实现。

```cpp
class Solver {
public:
    explicit Solver(float time_constant);
    Result solve(float raw, float dt);
    SignalError set_state(float value);
    void reset();
    float get_state() const;
    SignalError configuration_error() const;
};
```

- 构造时缓存 `check::validate_configuration(time_constant)`：配置有效域见 [Signal 单步检查](README.md#signal-单步数值检查)。非法配置返回 invalid_configuration，不替换配置；reset 不清除该错误。
- solve 先拒绝缓存的配置错误，再调用 check::validate_step；其完整检查顺序与 dt 有效域见 Signal 单步检查。零 Tf 保持原语直通含义。
- 检查通过后推进 LPF 副本，再检查输出有限；全部成功才提交副本。任何失败返回对应 SignalError，value_ 为 NaN，既有状态保持。
- set_state 先检查配置，再要求注入值有限；失败返回 invalid_configuration 或 invalid_state，并保持状态；成功返回 none。
- reset 清零运行状态，get_state 读取实际 LPF 状态；配置不可变。
- `solver/contracts/result.hpp` 的 Result 包含 value_ 和 error_；默认值为 NaN 和 numerical_failure。只有 error_ 为 none 的 value_ 才可作为有效输出。

黄金轨迹复用已提交的 LPF CSV 及其容差；拒绝拍、恢复、注入与复位性质见 `tests/lpf_solver_test.cpp`，单处缺陷验证见 `tests/test_lpf_solver_mutations.py`。

## 变更历史

| 版本 | 变更 |
|---|---|
| v0.0.1 | 库化（`foc::algo` → `ctl`），行为未变 |
