---
class: fact
generated: false
---
# Deadzone — 行为契约

> 源码：`signal/deadzone/core/deadzone.hpp`（纯头文件）
> 血缘：cyclotron `foc::algo::Deadzone` → ctlkit `ctl::signal::deadzone::Deadzone`（行为未变）
> 血缘：与 cyclotron 侧 `soft_deadzone` 一致（`FOC_MATH_SPEC.md` §7，已退役）；精确定义**以本文为准**

## Core 接口

类型位于 `ctl::signal::deadzone`，原始入口为 `<signal/deadzone/core/deadzone.hpp>`。

```cpp
class Deadzone {
public:
    Deadzone(float range = 0.0f, bool soft = true);   // 构造后不可变
    float calc(float error) const;                    // 无状态纯函数
    float get_range() const;                          // 读取固定配置
private:
    float range_;
    bool soft_;
};
```

- 不保存运行历史：没有 `reset()` / `set_state()`（没有状态需要注入）。

## 受检入口

包含 `<signal/deadzone/solver/deadzone_solver.hpp>`，使用同一命名空间的 `Solver` 与 `Result`：

```cpp
class Solver {
public:
    explicit Solver(float range = 0.0f, bool soft = true);
    Result solve(float value_error) const;
    SignalError configuration_error() const;
};
struct Result {
    float value_;        // 默认 NaN
    SignalError error_;  // 默认 numerical_failure
};
```

Solver 持有固定配置的 Deadzone，构造时缓存配置错误；无运行历史，`solve` 可经 const 对象调用。
每次调用按配置 → 输入检查，再调用 core，最后确认实际结果有限。
成功返回 `{value, none}`；失败返回 `{NaN, error}`，不钳位或替换输入。
配置错误为 invalid_configuration，输入错误为 invalid_input，实际输出非有限为 numerical_failure；配置错误优先。
任何有限 range（包括负值和正负零）均合法；NaN/Inf 配置不可使用。
不增加 dt、reset、set_state 或运行状态快照；拒绝一次输入不影响后续调用。
不安全数学编译模式被拒绝，原因见 [共享数值谓词](README.md#共享数值谓词)。

## 计算

```
a = |error|
if a < range:
    if soft:  return error · (a / range)      # 抛物线软衰减
    else:     return 0.0f                     # 硬死区
return error                                   # 区外原样
```

| 参数 | 语义 |
|---|---|
| `range <= 0` | **直通**（软分支要求 `a < range`，恒不成立）——即 `0 = disabled`；且**天然无除零**（与那种先把 `a/range` 算出来的写法不同） |
| `soft = true` | 抛物线衰减：`e·(|e|/range)`；`e → 0` 时增益 → 0；`|e| = range` 处与区外连续 |
| `soft = false` | 硬死区：带内归零；在 `|e| = range` 处**不连续**（设计意图，不是缺陷） |

## 性质（可直接当测试锚点）

- 不放大：`|out| ≤ |error|`
- 同号：`error · out ≥ 0`（不过零）
- 软模式在边界连续：`|e| = range` 时 `e·(range/range) = e`
- `range <= 0` → 恒等映射
- 软模式单调：`|e|` 增大 → `|out|` 不减

## 调用前提与行为边界

- 原有 `Deadzone::calc` 无 NaN/Inf 防护：`error = NaN` → 比较为假 → 原样返回 NaN
- 需要受检调用时使用 Solver；直接调用 core 时，由调用方保证配置和输入有限。
- 软衰减在带内**有意**保留稳态误差（抑制超调/抖动的代价，属设计取舍）

## 用法约定

- 典型用法（cyclotron）：对位置误差 `planned - tracker_.angle_abs()` 做软衰减，
  抑制稳态超调与低频震荡；级联链路中 `range = 0` 与 `> 0` 两条路径都要出现在锚点测试里。
- 禁用请用 `range = 0`，不要靠"调用点跳过"来禁用（调用点会忘，参数不会）。

## 可选独立检查

`solver/check/configuration.hpp` 的 validate_configuration(range) 只判断固定阈值是否有限。
`solver/check/step.hpp` 的 validate_step(range, value_error) 组合配置检查，再检查本次输入是否有限。
有限操作数在带内满足 range>0、|error|/range≤1，因此软衰减不会溢出；带外/非正阈值不求比值，硬模式直接归零。
原有 `solver/check/input.hpp` 的 validate_request(range, value_error) 转调 validate_step，签名和错误顺序保持兼容。
独立检查不调用 core；受检 Solver 自动使用完整单步检查。

## 变更历史

| 版本 | 变更 |
|---|---|
| 0.1.0 | 库化（`foc::algo` → `ctl`，接入 CMake、spec、oracle），行为未变 |
