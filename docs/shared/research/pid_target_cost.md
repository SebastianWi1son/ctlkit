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
- **稳态 `vdiv`**：除去 `detail::prepare` 之后的除法条数。`detail::prepare` 只在 dt 或配置变化时运行，所以 PID 入口这一列必须为 0；它用 `CTL_NOINLINE` 保持为独立函数，否则 `-O2` 会把它内联进调用方，画像就分不出除法在哪条路径上。`Core::calc` 每次调用都会运行 `detail::prepare`，它这一列为 0 只说明除法都在 `detail::prepare` 里。
- **函数名**：内核是按功能集实例化的模板，名字里的 `<detail::FullFeatures>` 是功能集；画像按去掉模板实参和返回类型后的名字匹配 `detail::prepare` 与 `detail::step`。
- **融合乘加**：画像按 PID 目标自己的 [浮点收缩政策](../../public/spec/README.md#浮点收缩政策) 编译，这一列必须为 0；
  不为 0 时脚本直接失败，说明 PID 实现的舍入又会随内联变化。
- **库外调用**：可达代码调用但不在 PID 目标文件里的函数，例如编译器为清零结构体生成的 `memset`。

`--check` 除了核对文档与重新编译一致，还强制以下结构不变量（不满足时直接失败）：
融合乘加为 0；没有软件双精度调用（`__aeabi_d*`）；`detail::step` 不外调任何函数；PID 入口的求解路径不调用 `check::validate*`，稳态路径没有除法。
静态画像看不出 `detail::prepare` 是否每拍都被调用（那只多花时间，结果不变），这一点由代码审阅保证。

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
| `pid/core/pid.cpp` | 1322 | 1492 |
| `pid/solver/pid_solver.cpp` | 3012 | 5216 |

### 入口可达代码（`-Os`）

| 入口 | 可达函数 | 代码字节 | 静态调用点 | `vdiv` | 稳态 `vdiv` | 融合乘加 | 库外调用 |
|---|---:|---:|---:|---:|---:|---:|---|
| `PID::solve` | 4 | 1686 | 3 | 3 | 0 | 0 | 无 |
| `PID::solve_with_diagnostics` | 4 | 1756 | 3 | 3 | 0 | 0 | 无 |
| `Core::calc` | 3 | 1126 | 3 | 3 | 0 | 0 | `memset` |

可达函数（深度优先，入口在前）：
- `PID::solve`：`PID::solve`、`PID::solve_tick`、`detail::prepare<detail::FullFeatures>`、`detail::step<detail::FullFeatures>`
- `PID::solve_with_diagnostics`：`PID::solve_with_diagnostics`、`PID::solve_tick`、`detail::prepare<detail::FullFeatures>`、`detail::step<detail::FullFeatures>`
- `Core::calc`：`Core::calc`、`detail::prepare<detail::FullFeatures>`、`detail::step<detail::FullFeatures>`

### 入口可达代码（`-O2`）

| 入口 | 可达函数 | 代码字节 | 静态调用点 | `vdiv` | 稳态 `vdiv` | 融合乘加 | 库外调用 |
|---|---:|---:|---:|---:|---:|---:|---|
| `PID::solve` | 4 | 1882 | 3 | 3 | 0 | 0 | 无 |
| `PID::solve_with_diagnostics` | 4 | 1966 | 3 | 3 | 0 | 0 | 无 |
| `Core::calc` | 3 | 1308 | 3 | 3 | 0 | 0 | `memset` |

可达函数（深度优先，入口在前）：
- `PID::solve`：`PID::solve`、`PID::solve_tick`、`detail::step<detail::FullFeatures>`、`detail::prepare<detail::FullFeatures>`
- `PID::solve_with_diagnostics`：`PID::solve_with_diagnostics`、`PID::solve_tick`、`detail::step<detail::FullFeatures>`、`detail::prepare<detail::FullFeatures>`
- `Core::calc`：`Core::calc`、`detail::prepare<detail::FullFeatures>`、`detail::step<detail::FullFeatures>`
<!-- pid_target_profile:end -->

## 按画像做的取舍（2026-11-28，热路径批 3）

- **`detail::step` 不强制内联。** 它定义在 `pid/core/pid.cpp`，PID 每拍跨翻译单元调用一次。结果直接写入 PID 成员，不经过候选副本，所以不内联也没有结构拷贝；强制内联要在两个翻译单元各放一份约 1 KB 的内核，只省一次调用。
- **`detail::clamp_value` 强制内联（`CTL_FORCE_INLINE`）。** `-Os` 下 GCC 原本把它外调，内核每拍 5 次调用；强制内联后 `PID::solve` 可达代码增加 88 字节，调用点从 9 个降到 4 个，内核不再外调。初始化、积分注入和快照校验里的调用点也随之内联，它们不在每拍路径上。
- **每拍输入只写一次。** `check::snapshot_input` 原来先整体清零再覆盖，`-Os` 下每拍调用一次 `memset`；改为每个字段只写一次后，PID 入口不再调用 `memset`，`-Os` 可达代码增加 56 字节。`Core::calc` 按值返回的 Candidate 仍先清零，它不在 PID 路径上。
- 相对热路径工作开始前的基线（`-Os`）：`PID::solve` 可达代码 2312 → 1686 字节，可达函数 11 → 4 个，静态调用点 18 → 3 个，稳态除法 3 → 0 条，库外调用 `memset` → 无。板上周期数仍须在目标平台实测，不以本页代替。
