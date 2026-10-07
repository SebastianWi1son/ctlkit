---
class: fact
generated: false
---
# LPF — 行为契约

> 源码：`signal/inc/signal/models/lpf/core/lpf.hpp` + `signal/src/models/lpf/core/lpf.cpp` ｜ 血缘：cyclotron `FOC_MATH_SPEC.md` §3.1（已退役）；精确定义**以本文为准**

## 接口

```cpp
class LPF {
public:
    explicit LPF(float Tf);      // Tf: 时间常数（秒）；构造后不可变
    float calc(float raw, float dt);
    void reset();                // prev_ = 0
    void set_state(float x);     // prev_ = x（bumpless transfer）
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

调用入口与前提见 [Signal 单步数值检查](README.md#signal-单步数值检查)；原有 calc 尚未自动接入。

## 变更历史

| 版本 | 变更 |
|---|---|
| v0.0.1 | 库化（`foc::algo` → `ctl`），行为未变 |
