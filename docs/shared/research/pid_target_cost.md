---
class: fact
generated: false
---
# PID 目标平台代价画像

本页回答“PID 交到嵌入式目标上的代码有多重”，是 PID 热路径改动的质量证据。
PID 的行为以 [PID 契约](../../public/spec/pid.md) 为准，本页不定义行为。

## 为什么要有这一页

主机测试只证明结果对，不说明代价。PID 常被放进每拍都要跑完的控制中断，
下游在这里能做的是平台侧的事：选优化级别、把热路径放进零等待存储器、决定诊断和事务的开销。
库这一侧的责任是默认带检查、不做多余的工作，让下游做完平台侧的事以后，PID 不成为瓶颈。
这一页把库这一侧的代价变成每次改动都看得见的数字。

## 怎么读

- **可达代码**：从公开求解入口出发，沿目标文件里的调用重定位能到达的全部库函数。
  可达函数越多，每拍的调用开销越多；在 `-Os` 下被编译器拆成独立函数的小工具会出现在这里。
- **静态调用点**：可达函数里调用指令的条数，包括错误分支上的调用。
- **`vdiv`**：可达代码里浮点除法的条数。Cortex-M4F 上一次单精度除法要十几个周期，乘法只要一个。
- **融合乘加**：画像按 PID 目标自己的 [浮点收缩政策](../../public/spec/README.md#浮点收缩政策) 编译，这一列必须为 0；
  不为 0 时脚本直接失败，说明 PID 实现的舍入又会随内联变化。
- **库外调用**：可达代码调用但不在 PID 目标文件里的函数，例如编译器为清零结构体生成的 `memset`。

这是静态画像，不是周期数。它不区分常走和不常走的分支，也不包含存储器等待、缓存和中断的影响；
板上周期由下游在自己的平台上测。

## 画像

由 [scripts/pid_target_profile.py](../../../scripts/pid_target_profile.py) 生成。修改 PID 源码或画像选项后运行 `--write`，
确认代价变化是预期的，再和源码在同一次改动里提交。`scripts/ci_local.py` 的仅本地 job 用 `--check` 核对；
GitHub 上的工具链版本和这里记录的不同，所以 GitHub CI 不跑这一项。

<!-- pid_target_profile:begin -->
工具链：`arm-none-eabi-g++ (Fedora 15.2.0-4.fc44) 15.2.0`

公共选项：`-std=c++17 -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -fno-exceptions -fno-rtti -ffunction-sections -fdata-sections -ffp-contract=off -DNDEBUG`，不加 LTO。

### 目标文件代码量

单位是字节，统计 `.text*` 段（含字面量池）。

| 翻译单元 | -Os | -O2 |
|---|---:|---:|
| `pid/core/pid.cpp` | 1254 | 1500 |
| `pid/solver/pid_solver.cpp` | 2734 | 4260 |

### 入口可达代码（`-Os`）

| 入口 | 可达函数 | 代码字节 | 静态调用点 | `vdiv` | 融合乘加 | 库外调用 |
|---|---:|---:|---:|---:|---:|---|
| `PID::solve` | 11 | 2312 | 18 | 3 | 0 | `memset` |
| `PID::solve_with_diagnostics` | 11 | 2382 | 18 | 3 | 0 | `memset` |
| `Core::calc` | 3 | 1114 | 7 | 3 | 0 | `memset` |

可达函数（深度优先，入口在前）：
- `PID::solve`：`PID::solve`、`PID::solve_tick`、`PID::configuration_error`、`check::validate_configuration`、`check::gains_valid`、`check::range_valid`、`check::validate_period_policy`、`Core::calc_with_diagnostics`、`calc_step`、`detail::clamp_value`、`Core::calc`
- `PID::solve_with_diagnostics`：`PID::solve_with_diagnostics`、`PID::solve_tick`、`PID::configuration_error`、`check::validate_configuration`、`check::gains_valid`、`check::range_valid`、`check::validate_period_policy`、`Core::calc_with_diagnostics`、`calc_step`、`detail::clamp_value`、`Core::calc`
- `Core::calc`：`Core::calc`、`calc_step`、`detail::clamp_value`

### 入口可达代码（`-O2`）

| 入口 | 可达函数 | 代码字节 | 静态调用点 | `vdiv` | 融合乘加 | 库外调用 |
|---|---:|---:|---:|---:|---:|---|
| `PID::solve` | 6 | 2498 | 7 | 3 | 0 | `memset` |
| `PID::solve_with_diagnostics` | 6 | 2570 | 7 | 3 | 0 | `memset` |
| `Core::calc` | 2 | 1362 | 2 | 3 | 0 | `memset` |

可达函数（深度优先，入口在前）：
- `PID::solve`：`PID::solve`、`PID::configuration_error`、`PID::solve_tick`、`Core::calc_with_diagnostics`、`calc_step`、`Core::calc`
- `PID::solve_with_diagnostics`：`PID::solve_with_diagnostics`、`PID::configuration_error`、`PID::solve_tick`、`Core::calc_with_diagnostics`、`calc_step`、`Core::calc`
- `Core::calc`：`Core::calc`、`calc_step`
<!-- pid_target_profile:end -->
