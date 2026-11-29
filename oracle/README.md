---
class: fact
generated: false
---
# oracle —— 本项目的唯一可信期望值来源

> **类：B 事实** —— 规矩写在 [AGENTS.md](../AGENTS.md) §2；本文件是 oracle 的说明书与验证记录。
> 谁要用期望值（测试、对账、验收），都从这里取；**别处不许再有一个"真相"**。

## 1. 是什么 / 不是什么

| | 内容 |
|---|---|
| **是** | `oracle/refctl.py` —— 按 `docs/public/spec/` **独立重写**的参考实现（float64 主源 + float32 仅用于推导容差） |
| **是** | `tests/golden/*.csv` —— 由它生成、已提交的黄金向量；CI 不需要 Python 即可回归 |
| **不是** | 不是被测代码的另一种写法：它**不读、不调** C++ 源码，也不把 C++ 输出当输入 |
| **不是** | 不是规范本身：规范在 `docs/public/spec/`；oracle 是规范的**可执行版本**（两者不一致时以 spec 为准并修 oracle） |

## 2. 三条铁律（对应 AGENTS.md §2）

1. **期望值不得由被测对象算出** —— 测试只读 `tests/golden/*.csv`；
2. **测试输入也不由被测对象生成** —— 输入序列在 `gen_golden.py` 里显式写死（无随机数）；
3. **容差必须推导** —— `tol = 8·dev + 1e-6·scale`，其中 `dev` 是 oracle 自身 float32 偏差实测值，
   与 `tol` 一起写在每个 CSV 头部，可审计。

## 3. 用法

```bash
python3 oracle/validate_oracle.py     # 给 oracle 找尺子：外借实现 + 精确算术，必须全绿
python3 oracle/gen_golden.py          # 重新生成 tests/golden/*.csv（改 oracle 后必须重跑）
cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure
```

改动 oracle 的正确姿势：改 `refctl.py` → 跑 `validate_oracle.py`（全绿）→ 跑 `gen_golden.py`
（CSV 头部的 `oracle-sha256` 会变，diff 里一眼可见）→ 跑 ctest → 确认变化符合预期再提交。

## 4. oracle 自己的尺子（都是"外借"的）

`validate_oracle.py` 用三种独立来源交叉验证 oracle：

| 尺子 | 用途 | 结果（2026-09-17 实测） |
|---|---|---|
| `scipy.signal.lfilter`（BSD-3） | LPF 差分方程的教科书实现；PID **线性部分**（无限幅/无分离时，P + 梯形 I + 微分先行 D 三通道叠加） | LPF `max|Δ| = 0`；PID 三通道 `max|Δ| = 6.3e-14` |
| `fractions.Fraction`（stdlib） | **精确有理数**逐字重算（含钳位、积分分离、D 滤波、软死区等全部非线性路径）——不依赖任何浮点实现 | 含钳位/分离用例相对误差 ≤ 1.2e-15；软死区 `0.3·(0.3/0.5)` 精确 |
| 解析式 | LPF 阶跃闭式解 `y[k] = 1-(1-α)^k`；Ramp 速率上界/单调性/冻结语义；SmoothPlanner 首步手算 | 全部 ≤ 2.2e-16 或精确成立 |

**未采纳的候选（记录在案，防考古困惑）**：

- `simple_pid`（MIT，Python 生态最常用的 PID）：本机无 pip、装不上；且它是**矩形积分**，
  与本库的梯形积分不同源，即使装上也只能做受限子集对比。不列为 oracle。
- SimpleFOC `PIDController`（MIT）：语义最近（同为 Tustin + 限幅 + 斜坡），但与本库血缘过近
  （本地实现极可能受其影响）——**同源风险**，只作语义参考（见 `docs/shared/research/`），不作 oracle。
- ArduPilot `AC_PID`：**GPLv3**，代码不可借用；只作语义参考（条件积分/外部 limit 反馈）。
- 精确有理数版虽在 `validate_oracle.py` 内，但它是**验证工具**不是第二 oracle：
  黄金向量只由 `refctl.py` 生成，保持"唯一"。

## 5. 容差怎么推（不许手拍）

```
dev   = max|oracle(f32) − oracle(f64)|        # 同一算法、同输入、同精度的自身舍入上界（实测）
scale = max(1, max|oracle(f64)|)              # 量纲归一
tol   = 8·dev + 1e-6·scale                    # 8 = 安全系数；1e-6·scale = 绝对下限
```

pid_conditional、pid_initialized 与 pid_feedforward 固定序列单独使用 tol=0：Fraction 自验逐拍证明全部数值状态可精确表示，
且 oracle float32/float64 与精确有理数一致，舍入偏差 dev=0；这些序列的滤波步骤亦满足该条件。
输出/error/P/I/D 与前馈序列的 FF 共用零预算，所有布尔字段始终精确比较；不从 C++ 输出反推容差。
若新增输入不满足精确表示，须重新推导预算，不能直接沿用零容差。原有黄金预算不变。

- 8 的来源：覆盖 C++ 侧算子顺序/常量折叠差异（实测 C++ 与 f64 的偏差 ≈ dev 的 0.1~1 倍，
  即安全余量 8~80 倍；见下节实测表）。
- CSV 头部同时记录 `dev`、`scale`、`tol`，测试打印实测 `max_dev` —— 偏差随实现漂移一眼可见。

## 6. 判别力（改坏一行 → 必须变红）

2026-09-17 实测（改 `inc/`/`src/` 一行，重编译，跑 `golden_test`）：

| 变异 | 结果 | 最大实测偏差 vs 该用例 tol |
|---|---|---|
| PID 梯形系数 `0.5f` → `0.6f` | ✅ 变红（9 行超差） | 3.5e-2 vs 3.76e-5 |
| PID 微分符号翻转 | ✅ 变红（4 行超差） | 1.0e-2 vs 1.01e-6 |
| LPF `alpha` 公式改坏 | ✅ 变红（12 行超差） | 2.5e-1 vs 2.0e-6 |
| Ramp 速率上界 ×2 | ✅ 变红（1 行超差） | 5.0e-1 vs 3.0e-6 |

正常实现的实测偏差（2026-09-17 全量重测）：`max_dev ≤ 9.6e-07`（最大在 `pid_limit_unlimited`），对应 tol 余量 2~80 倍。

2026-10-04：PID 状态性质的判别力在临时源码副本验证，不修改工作区实现。
每个副本仅改下表一处，按 C++11 编译后单独运行 pid_state_test，均退出 1；正常实现退出 0。

| 变异 | 被检出的性质 |
|---|---|
| 非法输入早退时重置 D 滤波器 | 故障拍后恢复应等价于省略该拍 |
| reset 不清内部历史 | reset 后应等价于相同配置的新对象 |
| 积分冻结时保留旧误差历史 | 分离解除后仍采用上一拍误差 |
| 外部微分时保留旧测量历史 | 回到环内差分时，恒定测量的 D 项应为零 |
| 漏写本拍积分饱和标志 | 状态标志应逐拍反映实际钳位 |
| 漏写输出快照 | 观测输出应与本拍返回值一致 |

2026-10-04：条件积分另在临时源码副本验证 18 个单处变异，按 C++11 编译后运行完整黄金回归，全部退出 1。
覆盖开关漏用/强制关闭、误用候选积分、正负边界漏掉等号、误用误差方向、遗漏当前 P 或 D、
遗漏任一外部方向、内部判断覆盖外部反馈、误报被拒候选的积分饱和、遗漏分离优先级、
零增量误报阻止、漏写阻止标志，以及阻止时错误停止误差或测量历史。
负边界与阻止期间测量变化的固定序列已补齐，正常实现仍通过 Fraction 自验与黄金回归。
另验证阻止标志误设为粘滞、reset 后误置位、配置设置器忽略参数，以及读取器漏查布尔输入或开关
这五处变异，分别由状态性质、冒烟与损坏 CSV 反例检出；正常交付快照的本地 CI 全组合及黄金同步通过。

2026-10-04：完整初始化在临时源码副本验证 25 个单处变异，全部由状态性质或初始化黄金轨迹检出。
覆盖遗漏控制历史、D 滤波状态、缓存或瞬态标志，遗漏各有限性/范围守卫，P 溢出守卫、
清掉粘滞故障、拒绝时漏置故障或错误返回成功，以及误拒绝两种限幅的相等边界。
非正限幅的非法种子另有性质覆盖，避免正限幅钳位掩盖 Inf 守卫遗漏。
正常实现及黄金读取器缺初值反例通过；不将这种主机判别力当作下游接管效果验收。

## 7. 覆盖范围与局限

- **覆盖**：`PID`（含饱和/积分分离/D 滤波/dt 守卫/NaN-Inf 守卫/带符号区间限幅）、`LPF`（含 Tf=0）、
  `Ramp`（含 max_rate=0）、`SmoothPlanner`、`Deadzone`（软/硬/range=0 三路径）—— 用例条数以 `tests/golden/` 目录为准。
- **NaN/Inf 为什么不在黄金向量里**：CSV 判定用 `|got − expected| ≤ tol`，NaN 参与比较恒为假，无法在 CSV 里表达；
  所以它由 `tests/smoke_test.cpp` 的 `test_pid_nan_recovery` 覆盖，oracle 侧在 `validate_oracle.py` 同步验证。
- **未覆盖**：`set_state` 注入路径（由 `tests/smoke_test.cpp` 的解析断言覆盖）。
- **精度**：oracle 主源是 float64；float32 仅用于推导容差，不是被测实现的镜像。

PID 黄金回归同时核对返回值与 output_ 快照，沿用 CSV 的独立容差。
状态关系另见 [PID 契约](../docs/public/spec/pid.md)「状态与复位」及 `tests/pid_state_test.cpp`：
它验证不变性与等价历史，不生成数值期望或控制输入，也不把两个实现互相当 oracle。

条件积分的黄金组件 pid_conditional 覆盖完整快照和五个瞬态标志，固定输入还携带外部导数来源与正/负限制位。
独立 Fraction 自验覆盖首次跨界、边界相等、反向恢复、梯形增量跨符号、负 ki、当前 P/D、
积分分离/积分钳位、D 滤波、外部双向限制、默认关闭和不限幅路径。

初始化的 pid_initialized 固定输入覆盖非零测量历史、非零 D 滤波与输出种子、首拍梯形积分、
条件积分、分离/钳位与不限幅；全部数值状态和瞬态标志借 Fraction 逐拍交叉验证。
初始缓存、拒绝不部分写入、限幅边界、默认初始化和故障/reset 生命周期另有状态性质验证；
黄金读取器要求五个初值参数完整，缺任何一项均拒绝。

数值异常由 `tests/pid_numeric_test.cpp` 验证 IEEE binary32 上界、拒绝恒等性质、隐藏历史恢复与配置/注入生命周期。
`tests/test_pid_numeric_mutations.py` 在临时目录编译单处缺陷，要求性质测试退出非零；另验证不安全数学编译模式被明确拒绝。
后段拒绝性质测试使用非零 I/D 增益恢复，并在故障前形成非零瞬态标志；变异另注入后段误差/测量历史写入及标志清空，验证这些缺陷被检出。
变异依赖源码锚点，内部重命名或提取函数时必须同步更新；运行前检查全部锚点，失效显式报错。
CI 在 GCC/Clang C++17 下执行两者。oracle 的 validate_numeric_protection 独立借 Fraction 推导最大有限值与溢出输入，
在 float32/float64 下核对拒绝恒等性质。异常用例无需添加含 NaN 的 CSV；正常黄金序列继续生成并回归。

前馈的 pid_feedforward 固定序列逐拍验证 FF、全部数值快照与五个瞬态标志；
覆盖动态/恒定/零补偿、反馈与 FF 相消、总输出限幅、正负边界、首次跨界与恢复、负 ki、
外部方向反馈、条件积分关闭、积分分离/钳位、内部/外部微分、D 滤波、非零初始化及 dt 守卫。
Fraction 验证器按契约独立计算完整轨迹，并证明所用固定输入与全部状态在 float32/float64 下精确，使用零容差。
数值性质另验证默认/正负零兼容、缺省不记忆 FF、故障拍 FF 缓存保持、恢复后历史等价、
初始化/reset 生命周期以及合成/条件基准/最终请求溢出拒绝；完整状态比较包含 ff_term_。
变异脚本新增 FF 注入/符号/合成/条件基准、错误预限幅、故障缓存早写和初始化清除的单处缺陷。
它先验证正常性质及黄金回归，再要求每个临时缺陷被相应测试检出；编译失败不算检出。

区间限幅的 pid_range_* 序列复用 pid_feedforward 格式，固定输入与完整快照借 Fraction 独立验算。
覆盖不同上下边界、单向/零宽区间、I 独立钳位、CI 两端相等与恢复、负 ki、外部方向、分离、FF 相消与初始化；
全部状态证明为可精确表示，dev=0、tol=0。原有 50 组黄金向量仅迁移配置元数据与 oracle 哈希，输入/期望/预算保持。
黄金 PID 参数改为 out_enabled/out_lower/out_upper 与 i_enabled/i_lower/i_upper，区间参数出现时须完整，
开关严格为 0/1，启用区间须包含零；读取器的损坏参数反例独立验证这条规则。

validate_ranges 在 float32/float64 下核对非法端点与不含零区间拒绝、注入端点、初始化边界、故障保持与 reset。
validate_oracle 中 legacy_pid 只迁移历史标量测试夹具；refctl.PID 运行层只接收规范化区间，不含旧标量回落。
C++ 数值性质核对配置重载等价、最后写入生效、非法枚举、关闭端点的非有限值、初始化拒绝与极值注入。
极值注入证明未钳位 I 与同方向最大增量相加必溢出，避免后续候选钳位掩盖注入入口缺陷。
变异脚本同时编译临时 PID 源码与配置头缺陷，检查上下端点/启用/CI/注入/初始化及数字/枚举重载的判别力。

2026-10-05：完整本地 CI 在当前交付快照的临时副本通过；GCC/Clang C++17 均通过四项 CTest、
74 个实际编译的单处源码/配置头变异、两种不安全数学编译模式拒绝、黄金读取器反例与独立模块构建。
oracle 的 Fraction/性质自验与黄金重生成一致性通过；该结果为主机验收，下游仍需迁移和实机验证。

## 8. 可复现性

黄金读取器要求 `case` / `component` / `params` / `tol` / `columns` 元数据各一次、至少一行数据、
组件对应列数与合法参数名；数值必须完整且有限，tol 非负、标志为 0/1。
LPF/Ramp/SmoothPlanner 的构造参数必须显式提供；PID 未指定字段与 Deadzone 可选参数保留其默认语义。
空数据、坏数值、截断/多列、缺字段或重复字段均退出 2；数值回归不符退出 1。
CI 的 `test_golden_cli.py` 使用已提交向量及其损坏变体看守格式；C++ 回归本身仍不依赖 Python。

- 依赖版本见 `oracle/requirements.txt`（本机：Python 3.12.3 / numpy 1.26.4 / scipy 1.11.4）。
- 每个 CSV 记录生成时的 `oracle-sha256`（前 12 位）+ `params` + `tol`，diff 可审计。
- 黄金向量**提交进仓库**：CI（无 Python 环境假设）只跑 ctest，不重新生成。

梯形组件的基础公式由 trapezoid_math 黄金向量覆盖六个标量重载，共 89 个固定输入。
公式契约见 [契约索引](../docs/public/spec/trapezoid.md#算法与基础公式)。
validate_kinematic_math 借 Fraction 逐项核对 float32/float64；固定输入、所有中间量及结果
均为精确可表示的二进制有理数，dev=0，使用 tol=0。输入不由 C++ 或 oracle 输出生成。
黄金读取器拒绝未知/非整数操作编号和零分母；该向量只验证公式；在线验收另见下方“梯形在线 Solver”。

2026-10-06：基础公式黄金回归在临时头文件副本验证六个单处变异，覆盖两个 span 时间公式、
rate 变化 span、rate_at 和两个 duration；所有缺陷实际编译成功后均由零容差黄金回归检出。
黄金读取器另有五种未知/非整数编号与零分母反例。
梯形核心的 164 个固定解析采样点在 GCC/Clang C++17 下通过 Fraction 核对；
此项临时回归不替代后续完整轨迹黄金向量与在线规划器验收。

梯形核心另有 10 组已提交轨迹向量，共 132 个固定时间点，覆盖正负梯形/三角形、
非零初始 rate、初始背离目标、越过再返回、平移、恰好制动和静止。
gen_golden 的夹具直接指定解析阶段时长，不调用规划算法求输入或期望；
refctl.prescribed_trapezoid 用 rate 面积积分，validate_prescribed_trapezoid 借 Fraction
独立验证端点、各段 rate/accel 上限及每个采样。全部结果精确可表示，dev=0、tol=0；
C++ 同时核对阶段时长、总时长与参考三通道，零初始 rate 另验证省略参数调用。
此验收范围不覆盖所有带无理数峰值的输入，也不代表完整在线规划器或数值检查层已完成。

trapezoid_state_test 覆盖同目标非零 rate 的初态/平移性质和两种策略的边界；
两个独立翻译单元共同使用 Solver 头及 decide_target，编译/链接验证声明完整与无重复定义。
test_trapezoid_mutations 先验证正常回归，再编译 21 个单处缺陷，覆盖制动公式参数、静止判定、
停止点方向、有符号 rate、旁路相等/反向/舍入边界、策略选择、残差补偿及初态保持；编译失败不算检出。
脚本的源码锚点失效时明确报错；GCC/Clang C++17 的 CI 均运行它。

梯形输入检查的契约见 [独立输入检查](../docs/public/spec/trapezoid.md#独立输入检查)。
trapezoid_checks_test 使用独立分类的 IEEE-754 固定值、标准浮点极值与 nextafter 邻接值，
验证错误类别、包含等号的边界和配置输入不变性；期望来自契约谓词的解析分类，不比较近似数值，不使用容差。
test_trapezoid_check_mutations 验证 17 个实际编译成功的单处缺陷均由该回归检出，
另检查三个头的独立包含以及两个实现各自对 fast-math/finite-math-only 的编译拒绝；CI 在 GCC/Clang C++17 下运行。
这些验证不需要改动数值 oracle，也不代表完整公式/结果检查或在线 Solver 已验收。

轨迹结构检查的条件与限制见 [轨迹结构检查](../docs/public/spec/trapezoid.md#轨迹结构检查)。
trapezoid_profile_test 独立指定解析轨迹与字段损坏输入，不调用 Planner 或辅助实现生成输入；
验证每个阶段/字段、零和负时长、次正规数、浮点极值、总时长邻接差异、累加溢出、加法顺序与输入不变性。
错误期望来自契约谓词，解析夹具的阶段值由 rate 面积推导，加法舍入例由 float32 的 24 位有效精度推导，无近似数值容差。
test_trapezoid_profile_mutations 在 GCC/Clang C++17 下验证 12 个实际编译成功的单处缺陷均由该回归检出，
另检查头文件独立包含和 fast-math/finite-math-only 模式拒绝；结构验收不替代完整数值保护或在线 Solver 验收。

参考求值检查的条件与限制见 [参考求值检查](../docs/public/spec/trapezoid.md#参考求值检查)。
trapezoid_evaluate_test 使用独立分类的 12 个 IEEE-754 输入检查 elapsed，并以三字段全部 1,728 种组合检查参考及输入不变性。
期望来自契约谓词的解析分类，不由 Planner、求值器或被测输出生成，不使用近似数值容差。
test_trapezoid_evaluate_mutations 在 GCC/Clang C++17 下验证 8 个实际编译成功的单处缺陷均由回归检出，
另检查头文件独立包含及 fast-math/finite-math-only 模式拒绝；有限性验收不替代完整数值保护或在线 Solver 验收。

规划基础数值检查的条件与限制见 [规划基础数值检查](../docs/public/spec/trapezoid.md#规划基础数值检查)。
trapezoid_plan_numerics_test 使用独立选定的二进制幂及 IEEE-754 极值/邻接值；错误期望由平方、除法与加法的解析指数范围及 ties-to-even 舍入推导，注释逐组说明，无近似数值容差。
覆盖静止旁路、移动同值目标、跨度/平方/分母/商/累加的异常、次正规数边界、正负初始 rate 和输入不变性；不调用 Planner 或被测输出生成输入。
test_trapezoid_plan_numerics_mutations 在 GCC/Clang C++17 下验证 14 个实际编译成功的单处缺陷均由回归检出，
另检查头文件独立包含及 fast-math/finite-math-only 模式拒绝；本批未修改数值 oracle，基础验收不替代完整公式或在线 Solver 验收。

规划时长检查见 [规划时长数值检查](../docs/public/spec/trapezoid.md#规划时长数值检查)。
trapezoid_plan_timing_test 的固定输入借二进制有理数与指数范围分类，无数值容差；
覆盖双向三角形/巡航、等号、静止、非零初态/反向/同值/自然停止、被开方量下溢、阶段和总时长溢出及 N10/镜像/跨度尾项修复后的接受。
测试先确认基础前提，输入不由 core 或检查器生成。
test_trapezoid_plan_timing_mutations 验证 9 个实际编译成功的共享求解/检查委托缺陷均被检出，另验独立包含和不安全数学模式拒绝；CI 在 GCC/Clang C++17 下运行。

参考求值中间量检查见 [对应契约](../docs/public/spec/trapezoid.md#参考求值中间量检查)。
trapezoid_evaluate_numerics_test 使用固定参考与时间，以零恒等式、二进制指数范围判定各运算是否可表示，无近似数值容差。
独立结构夹具覆盖三段选择、边界/局部时间、跳过零阶段、未使用阶段和终点保持；极值测试覆盖输入异常、乘法/最终值/最终 rate 溢出、相消与允许的次正规数舍入，并比较输入字节不变性。
test_trapezoid_evaluate_numerics_mutations 验证 14 个实际编译成功的单处缺陷，覆盖时间校验、最终值/rate 检查、运算符、乘法顺序与阶段选择，新增 output 成功交付、终点交付及 signed zero 保持；另验独立包含和不安全数学模式拒绝，CI 在 GCC/Clang C++17 下运行。

Signal 独立检查见 [对应契约](../docs/public/spec/README.md#signal-独立检查)。
signal_checks_test 使用 13 个独立 IEEE-754 分类输入，逐项检查配置/输入/状态/dt/输出的精确错误类别，不比较近似数值，无容差。
有限负配置被允许只说明该入口检查有限性，不为尚未定案的配置符号策略背书。
test_signal_check_mutations 验证 13 个实际编译成功的缺陷均被检出，覆盖有限性/符号/零边界和错误分类，另验公开头独立包含及不安全数学模式拒绝；CI 在 GCC/Clang C++17 下运行。

Signal 单步数值检查见 [对应契约](../docs/public/spec/README.md#signal-单步数值检查)。
signal_numerics_test 以零配置恒等式、binary32 指数范围和独立有限性分类验证 LPF/Ramp 的正常、异常和错误优先级；
Deadzone 用 11×11 个固定标量组合验证有限域（含负 range）。无 DUT 生成输入、近似数值期望或容差；普通舍入为零的系数/步长明确接受。
Ramp 的 upper 相等、lower 溢出且未使用等输入由 ±最大有限值的加减解析构造，用于判别检查的短路边界。
test_signal_numerics_mutations 验证 19 个实际编译成功的缺陷均被检出，覆盖配置符号与组合调用、错误拒绝、分母/权重、步长/边界符号、短路等号及 Deadzone 域分类；另验独立包含和不安全数学模式拒绝，CI 在 GCC/Clang C++17 下运行。

SmoothPlanner 独立组合检查见 [组件契约](../docs/public/spec/smooth_planner.md#独立组合检查)。
smooth_checks_test 使用 11×11 配置组合与 11³ 三层值组合核对精确错误分类和字节不变性；
单步固定夹具以零恒等式、binary32 上界检查优先级及共享数值拒绝，无 DUT 生成输入或数值容差。
极值候选有意只用于分类，不作为真实 core 状态轨迹或候选来源一致性的证据。
test_smooth_check_mutations 验证 14 个实际编译成功的缺陷，覆盖各层字段/类别、错误优先级、共享 Ramp/LPF 数值保护；另验公开头独立包含和底层数学模式拒绝，CI 在 GCC/Clang C++17 下运行。

停止点残差与共同求解的范围见 [契约](../docs/public/spec/trapezoid.md#停止点残差与共同求解)。
trapezoid_stop_residual_test 使用 17 个固定二进制输入；期望值是精确 dyadic 解析常量，
按 D = a·(target−start) − rate·abs(rate)/2 用 fractions.Fraction 独立复算，各组注释给出推导。
例如 N10 的 D 为 −5·2⁻²⁸，跨度尾项用例为 ±2⁻²⁷；rate=1+2⁻²³ 的停止项含 2⁻⁴⁷，组合跨度尾项得到 −3·2⁻⁴⁸。
选定结果均可精确表示，使用零容差；另以 10 组固定边界验证阶段非负、初态/终态保持，
并以最小量子乘积验证无法可靠表示时明确失败。策略回归验证 N10 双向边界及邻接目标，期望由精确制动位置分类。

完整边界轨迹增加 8 组黄金向量、48 个固定时间点，覆盖 N10、邻接目标、跨度尾项和停止乘积尾项及各自镜像。
输入先规范为 binary32；refctl.boundary_profile 用 Fraction 精确计算停止位置及峰值能量，
Decimal 80 位计算根与阶段时长，boundary_trapezoid 用 rate 面积积分生成参考；不借 C++ 残差或时长算法。
validate_boundary_trapezoid 用 Fraction 多项式逐段检查未钳位终点与采样，80 位舍入预算按 64 次运算及尺度的三次放大推导。

这些夹具在正常数值范围内，按 u=2⁻²⁴、γₙ=n·u/(1−n·u) 给出各列预算，写入每个 CSV 行：
时间预算 γ₁₆·T；rate 预算 γ₃₂·(|rate_initial|+a·T+peak)；
value 预算 γ₆₄·(|start|+|target|+|rate_initial|·T+a·T²/2)。
残差展开的精确部分不积累舍入；最终残差估计、峰值、平方根、除法与三段累加按最多 16 次有效舍入预留，
rate 再计阶段传播/时间定位，value 再计两段传播与查询面积项，以 32/64 次作安全预算。
采用项的绝对值之和覆盖相消放大；T 与 peak 取独立高精度模型，预算不读取或拟合被测输出。
accel 为精确常量，零时刻 value/rate 另强制零容差；预算仅用于这些夹具，不宣称全输入误差界。
既有黄金轨迹数值保持，只随 oracle 内容更新哈希；黄金读取器另拒绝非法边界输入、负时间或负预算。

组件目录整理保留原测试输入、错误期望、容差及黄金向量；变异脚本跟随真实实现路径，Signal 单步脚本编译三个独立组件检查翻译单元。
public_header_probe 与 namespace_test 同目标编译，直接包含组件定义头并静态核对既有工具的计算签名，防止搬运引入重复定义或接口漂移。

标准有限性判断与编译模式约束见 [对应契约](../docs/public/spec/README.md#共享数值谓词)。
numeric_predicates_test 使用 13 个独立 IEEE-754 分类值，逐项核对 Signal 共享配置有限性检查的错误类别，零容差；test_numeric_predicate_mutations 编译五个单处分类缺陷，要求全部被检出，并验证不安全数学模式拒绝。
单独 common/shared 消费构建证明无需加载 signal/planning 即可取得标准数学设施与编译模式约束；不再测试自定义函数地址身份。

LPF/Ramp 的受检入口使用已提交的 lpf_step/lpf_passthrough 与 ramp_rate_limit/ramp_frozen CSV 及原容差，逐拍核对 solve 输出。
生命周期回归以注入恒等式、复位零状态、故障拍状态不变和等历史等输入的恢复性质为依据；期望数值不由 core 推导。
Ramp 零速率冻结与溢出短路边界按 binary32 最大有限值的精确加减构造。
test_lpf_solver_mutations 验证六个单处缺陷，test_ramp_solver_mutations 验证八个单处缺陷；均验证入口独立包含和不安全数学模式拒绝。

SmoothPlanner 新增受检入口复用 planner_step.csv 的独立输出与容差；精确 State 的注入/读取/复位使用复制与零状态恒等式，故障拍与恢复使用等历史等外部输入性质。
滤波分母溢出输入由 maximum+maximum 的 binary32 边界构造，验证 Ramp 不会在拒绝拍部分前进；未从 core 生成期望值或容差。
test_smooth_solver_mutations 验证 16 个实际编译成功的单处缺陷，包括配置组合、三层状态分类、错误优先级、提前推进、统一提交及快照注入；另验证独立包含和编译模式拒绝。
另在临时目录中预设 core 返回 NaN 或候选第一滤波状态为 NaN，要求 Solver 拒绝并保留三层状态，再分别编译两个最终守卫缺陷并要求测试变红。
故障夹具 smooth_solver_fault_test.cpp 仅由变异脚本针对这些预设故障编译，CMake 将它按 HEADER_FILE_ONLY 登记到测试目标以提供 IDE 上下文，不作为正常回归执行。

Deadzone 受检入口复用 deadzone_soft/deadzone_hard/deadzone_disabled CSV 的独立输出与原容差；额外回归验证非放大、不过零、重复调用、错误后无历史影响与边界/非正阈值的精确恒等式。
输入含 binary32 最大有限值、最小正规值、次正规值和正负零；配置与输入错误优先级按契约核对，不手写软衰减数值期望或从实现反推容差。
test_deadzone_solver_mutations 验证 11 个实际编译成功的单处缺陷及独立头包含、数学编译模式拒绝；另在临时目录预设 core 返回 NaN，要求正确 Solver 拒绝，并在删除最终输出守卫后变红。
故障夹具 deadzone_solver_fault_test.cpp 仅由变异脚本针对该预设故障编译，CMake 按 HEADER_FILE_ONLY 登记以提供 IDE 上下文。

2026-10-08：旧 smoke 的数值断言改用整数增益和二进制精确输入；乘积、增量与有限步累加均可精确表示，容差为零。复制/直通、限幅端点、故障保持及等效输入历史使用契约性质，不再使用 near 的默认容差。
积分阶数锚点来自复合梯形对 t² 的解析式 T_n=1/3+1/(6n²)，用 6T_n−2=dt² 验证 n=16/32/64；采样、增量和部分和位于 2^(−3m−1) 网格（n=2^m），有效位数低于 24，所有运算精确。
参考回放由独立离散对象 y[k+1]=(7/8)y[k]+u[k]/8 和 PI 的 kp=15/16、ki=1、dt=1/8 推导：零初值下单位目标有 u[k]=1、y[k]=1−(7/8)^k。前七个测量点预先固定，各中间量至多 22 个二进制有效位；测试不将 PID 输出反馈为输入，也不声称验证实际耦合系统的响应性能。
饱和恢复依据限幅端点与梯形误差和的精确抵消，不再以实测离开饱和拍数设阈值。dt 守卫以“被替换周期”和显式 0.001f 的等效输入历史比较，不手写该小数周期的数值期望。
test_smoke_mutations 编译 10 个单处缺陷，验证积分系数、微分符号、积分钳位、dt 替换、测量历史、LPF/Ramp/Deadzone 数学及 SmoothPlanner 注入/复位均被检出；接入双编译器 CI。原 oracle、CSV 与容差未修改。


### PID 单拍内核与受检入口验证

2026-10-08：PID 数学计算与控制器编排分离后，既有黄金、数值及状态回归使用实际两份实现文件，不重写输入、期望或容差。
`tests/pid_solver_test.cpp` 另核对本拍 Error 与保持输出：非有限输入按字段分类，故障拍与省略该拍的相同历史对象继续轨迹完全相同，配置修复不清故障锁存，有限越界 dt 与明确输入 1ms 的轨迹相同。
数值失败夹具以 binary32 最大有限值乘 2 必然溢出为依据；P=1×1 且 I/D/FF 为零的接受夹具使用不可再分解的解析恒等式，所有性质比较零容差。
`tests/test_pid_numeric_mutations.py` 在真实 .cpp 或对应 include 路径的临时头副本注入缺陷；数值、区间、前馈、候选提交及受检错误分类必须在运行时被检测，编译失败不算检测。
旧冒烟变异同步指向新内核和编排实现，独立头包含与单模块消费覆盖真实 Core/PID 入口及两层职责契约；旧根部头按用户要求移除。Core 三个内部计算阶段继续使用既有输入、独立期望和容差，公开 Status 由算法标志与 dt 判断合成。

2026-11-28：配置校验改为在配置变化时计算并保存。`pid_solver_test` 增加两类性质：restore 修复构造时无效的增益后，结果与快照来源对象继续轨迹相同，并满足 P=1×1 的解析值；
颠倒端点的周期策略在 set_gains 后仍报告 invalid_configuration。`tests/test_pid_configuration_cache_mutations.py` 注入构造不校验、缓存漏掉周期策略、
set_gains 或 restore 不刷新、set_gains 只按增益刷新、求解忽略缓存和观测入口失真七类缺陷，要求编译成功后被拒绝。
2026-11-28：单拍算法收为内部 `detail::step`，PID 原地写历史与观测。数值保护变异的提交原子性缺陷改为注入内核：积分失败分支写入滤波、误差、测量历史或观测，以及在后续检查前写滤波历史；`pid_diagnostics_test` 用同一份快照黄金行驱动 `Core::calc_with_diagnostics`，候选与诊断按 CSV 逐位核对，并用场景 6 的推导构造 Core 后段失败，覆盖 Core 不传诊断、失败不清空和 PID 不传诊断等缺陷。
2026-11-28：状态检查点按 oracle 第 ⑤ 级性质验证。`tests/pid_checkpoint_test.cpp` 以同配置、未执行被回滚调用的双胞胎实例为期望，覆盖故障锁存两个方向、其间接受增益与修复配置、reset/initialize/拒绝拍，回滚后及后续固定输入下逐位比较全部可观测状态；`tests/test_pid_checkpoint_mutations.py` 注入检查点或回滚漏掉任一部分、回滚重算故障共 9 类缺陷。
2026-11-28：dt 系数缓存与检查合并。`tests/pid_coefficient_test.cpp` 有两类依据：其一按本契约「每拍计算」「反算抗饱和」与 LPF 契约的公式和书写顺序独立建模，用非二进制分数的参数和来回切换的 dt 逐拍链式计算，逐位比较 P、D、I、输出与下一拍积分（测试目标同样加 `-ffp-contract=off`，两侧执行相同的 binary32 运算序列，故容差为零）；其二为第 ⑤ 级性质：每拍之前用缓存实例的快照恢复一个无缓存的新实例，二者结果与状态逐位相同，覆盖 dt 切换、其间 set_gains 与 restore 换增益。`tests/test_pid_coefficient_mutations.py` 注入 set_gains/restore 不清缓存、缓存键错误、各系数及滤波/积分增量改变结合顺序、反算系数缺失共 10 类缺陷；`ki·dt·0.5` 内部的任何重排都是等价变异（乘 0.5 精确），不列入。检查合并后，原针对逐个中间量的变异改为注入到对应表达式（钳位掩盖溢出、删除保留的检查点），已有数值保护用例全部仍能抓住；反算“关闭时仍运行”在系数缓存下成为等价变异（Tt≤0 时系数为零），改为“启用时系数缺失”。
独立 oracle 证据：`gen_golden.py` 新增 `pid_cache_dt_switch`（dt 来回切换）、`pid_cache_retune`（dt 不变时第 12 拍前在线改增益）与 `pid_cache_retune_dt_switch`，滤波与反算同时启用并出现饱和；refctl 逐拍现算、没有缓存，容差按既有 `pid` 场景由 float32/float64 偏差推导。`pid` 场景新增可选参数 `retune_step`/`retune_kp`/`retune_ki`/`retune_kd`，读取器要求四者齐全且拍号为 1 到行数减 1 的整数，坏参数由 `test_golden_cli.py` 验证失败；黄金变异“改增益不清系数缓存”使 `pid_cache_retune` 超差。restore 换配置不进黄金向量：refctl 模拟它等于重写 restore，不再独立，由无缓存双胞胎性质覆盖。


### 梯形在线 Solver

2026-10-08：trapezoid_solver_test 将现有十组 prescribed_trapezoid 黄金轨迹重放到受检在线入口。
跳过不属于合法 solve 调用的 t=0 样本，以固定相邻时间之差作为 dt，核对其余 122 拍的 value/rate/accel、完成标志、模式、原因及已提交状态。
数值期望与容差仅取自已提交 CSV，继续使用 Fraction 验证的 tol=0；不修改 oracle 或既有向量。
重规划的少量固定 dyadic 结果按匀加速度解析恒等式推导，注释给出全过程；其余错误恢复采用略过失败调用的历史等价性质，不把复制运行状态作为数值 oracle。

性质回归覆盖未初始化与默认结果、初始化/重置、非法约束/策略/初态/目标/dt 的错误优先级、
同目标继续与换目标重规划、正负零目标、同值非零 rate、正负旁路/制动边界、旁路恢复、
终点保持、巨大 dt 封顶、时钟停滞、有限目标的残差溢出，以及拒绝后的参考和隐藏轨迹历史保持。
输出上限以 nextafter 邻接值独立分类；不使用经验容差或被测输出生成后续输入。

CI 的 test_trapezoid_solver_mutations 编译并检出 25 处单独变异，另以 11 类预定错误规划解/轨迹/参考验证：
非有限三通道、rate/accel 越限、轨迹总时长不一致、构造阶段溢出、本次查询溢出、复用解无效及同目标求值错误均拒绝且可继续原轨迹。
各故障再忽略对应检查结果，必须编译成功并由回归检出；同目标算术失败和输出越限另验证提前提交 live clock 的两个变异。链接替身仅用于错误分类和原子性，不作为数值 oracle。
同时检查新增头独立包含及 unsafe math 模式拒绝；GCC/Clang C++17 均运行。
验收边界与旁路参考重置语义统一见 [在线受检 Solver 契约](../docs/public/spec/trapezoid.md#在线受检-solver)。


check 层仅头后，数值检查变异在真实包含路径覆盖 hpp，使每个调用翻译单元使用同一变异定义；
在线 Solver 的受检求值故障也通过测试目录中的头覆盖注入，保留实际数值计算，再交付固定故障结果。
生产头不设置测试开关；原故障分类、拒绝保持与恢复等价验证继续保留。

### 普通非 dyadic 舍入与严格限幅回归

`oracle/gen_trapezoid_rounding.py` 独立选择固定输入，以已有 Fraction 停止点分类、Decimal 能量模型及 gamma 运算预算生成
`tests/golden/trapezoid_rounding/cases.csv`。默认 1,121 条轨迹、14,117 个采样：N17 正负方向、30 的限速、普通非 dyadic 配置、制动/三角形边界的相邻 float、固定种子尺度扫描。
输入、阶段采样时刻及容差均不从 C++ 输出生成；`--extended --output <临时路径>` 扩展为一万余条，`--check` 必须与现存夹具逐字节相同。
`oracle/gen_golden.py` 同时更新此夹具；CI 在重生成前运行 `--check` 独立比对，缺失或漂移不能被重生成掩盖。

`trapezoid_rounding_test` 除黄金重放外，固定 initialize(0, 0.1)、solve(1, 0.1) 逐拍验证 N17；
速度/加速度不使用容差，阶段共享端点精确比较，终点残余与阶段时间使用上述独立预算，完成后精确保持目标。
固定 100 拍是独立测试期限：该输入的能量模型总时长小于 10 秒，0.1 秒步长足够覆盖；不是从被测实现估计的拍数。
`trapezoid_replanning_test` 以预设目标和 dt 序列验证 100 个场景的严格限幅、无卡死与最终完成，不用被测输出构造输入。
`trapezoid_duration_selector_test` 直接包含内部 numerics.hpp 并链接正常梯形归档，验证 196 组边界对的精确最大安全值、最多 33 次谓词求值、空集/非法输入拒绝及拒绝后恢复；不再包含实现 cpp，不增加公开接口。

`test_trapezoid_rounding_mutations.py` 的四类构造缺陷和 `test_trapezoid_duration_selector_mutations.py` 的六类搜索缺陷必须编译成功后运行变红，CI 在 GCC/Clang C++17 下运行。
另用 `test_trapezoid_rounding_checkpoint_mutation.py` 在支持 FMA 的 x86 GCC/LTO 配置中验证移除舍入检查点会被检出；这项硬件相关实验不是通用构建前提。

### PID 周期策略验证

2026-10-09：tests/pid_period_test.cpp 验证项目范围、配置默认值、基础范围约束、替代值与枚举校验、两种决策方式，以及端点和相邻 binary32 值。
周期选择的期望来自 [PID 契约](../docs/public/spec/pid.md#周期策略) 的区间成员关系与字段恒等式；固定基础边界来自契约，不读取被测常量生成输入。
三个非有限类别由 IEEE 分类构造；这些分类与配置检查不比较近似数学输出，不使用容差。

控制器性质验证默认构造与显式默认策略相同、替换与显式输入替代周期的轨迹相同、拒绝与省略该拍的等历史对象继续轨迹相同。
这些比较只证明调度与状态保持的等价性，不拿另一 PID 实例当数值 oracle；算法数值继续由既有 PID 黄金 CSV 独立验证，未改生成器、期望值或预算。
固定输入不依赖被测输出；恢复时保留非零 I/D 和滤波历史，并比较完整 State 与五个 Status 字段。
另验证拒绝保持已有非零标志、initialize 保留故障锁存、reset 清故障且保留策略、非法策略无法通过注入/改增益修复，以及替换后 P 运算溢出不提前提交。

周期变异纳入 tests/test_pid_numeric_mutations.py；定位检查指向实际的 solver 实现、check/period.hpp 与 contracts/period.hpp。
独立头包含、不安全数学模式拒绝、单模块消费的新构造重载与双编译器 CTest 同时纳入现有 CI；编译失败不算变异检出。

## PID 积分分离迟滞验证

`pid_hysteresis_*` 黄金轨迹使用预定的 dyadic 输入，覆盖正负误差、两个阈值端点、
区间内记忆、零恢复阈值、默认关闭、条件积分/积分钳位及滤波组合。
`validate_conditional_integration` 用独立的 Fraction 状态转移表和有理数算术
核对完整数值快照与五个瞬态标志；全部运算精确可表示，容差为零。
`pid_hysteresis_test` 验证相邻可表示值、配置拒绝、初始化/reset、注入与增益修改、
输入拒绝和后段运算失败后的历史保持；恢复轨迹等价比较是性质，不作为数值 oracle。
组合配置入口另验证 Config 复用时的单/双阈值模式替换、旧设置器继续生效、非法参数拒绝及其他控制配置保持。
golden_test 将全部 PID CSV 分别通过直接字段和组合入口配置后独立重放，两条路径均使用原有外部期望与容差，
不互相生成期望；oracle 数学、黄金数值及精度预算未改变。
`test_pid_hysteresis_mutations.py` 验证遗漏模式/阈值写入、参数交换、非法参数静默修复及既有历史/边界保护；
要求错误变体成功编译后被测试拒绝，编译失败不算检出。

## PID 反算抗饱和验证

`pid_back_calculation_*` 使用预定 dyadic 输入、Tt 与周期；反馈权重可精确表示。
Fraction 根据契约独立核对用于本拍输出的积分贡献及用于下一拍的修正历史，全部快照/标志零容差。
覆盖正负限幅、关闭、条件积分、分离/迟滞、积分范围和非零初始化。
`pid_back_calculation_test` 以凸组合的单调性和无残差恒等关系验证恢复，
以 binary32 上界构造差值/相加溢出，要求拒绝后历史与省略故障拍等价。
编译变异同时检测权重、方向、提交、积分范围及有限性保护；编译失败不算检测。

## PID 持续跟踪验证

`pid_tracking_*` 的命令、测量、导数、前馈、实际输出与模式切换均预先规定，不使用 PID 输出生成输入。
Fraction 独立核对实际输出配平、D 滤波、模式退出及分离记忆；完整数值/六个状态位零容差。
性质测试核对精确可表示的配平恒等式、输出历史、未使用积分候选、模式清除、不可达/非法输入与故障恢复。
编译变异验证端口读取、错误分类、范围、前馈扣除、状态提交与模式选择。

## PID 完整运行快照验证

`gen_golden.py` 将 `reference_snapshot_pairs` 生成的恢复前完整镜像、十个固定输入字段与恢复后完整镜像
写入 `tests/golden/pid_snapshot/`。C++ 输入只来自这些独立文件，不把 DUT 生成的 snapshot 当作测试输入。
`validate_conditional_integration` 用 Fraction 验证镜像的五项数值历史、分离记忆、六项观测、六个标志及锁存；
float32/float64 结果及零符号核对一致，镜像重放零容差。
夹具覆盖迟滞、滤波、反算的 pending 积分、I 钳位、正负跟踪、模式切换和周期替换。
`pid_snapshot_test` 比较全部配置、策略、数值位表示和布尔字段，独立注入/改增益期望保留旧缓存；
验证锁存恢复、非法增益修复、非默认周期绑定、未知版本/非有限/范围/缓存/标志矛盾拒绝及后续轨迹。
编译变异覆盖每种交付、恢复原子性和关键校验；失败编译不视为通过。


## PID 按需运行诊断验证

行为与字段定义见 [PID 契约](../docs/public/spec/pid.md#按需运行诊断)。
pid_diagnostics_test 复用已提交的 pid_snapshot 黄金 CSV：完整 before/input/after 来自 refctl，
输入与数值状态不来自被测对象。请求输出、幅值限制和反算修正从 CSV 中的独立分量按契约推导，
下一拍积分直接读取 after 历史；不是用 C++ 输出反推诊断期望。
test_pid_diagnostics_fraction 使用 Fraction 对这些诊断表达式的每个算术节点验证 binary32 精确表示，
并核对反馈后积分与既有黄金历史一致；因此数值比较使用零容差，不增加经验阈值。
跟踪未执行阶段按契约验证 NaN，不把缺失过程伪造为零。

性质回归覆盖默认/重复交付、配置/输入/周期/跟踪拒绝、后段运算及反算溢出、Core 拒绝、替代周期，
拒绝保持完整运行历史，以及普通入口与诊断入口的逐拍等价性；等价比较不作为数值 oracle。
极值回归证明关闭反算时诊断不会额外计算可能溢出的请求与实际输出差值。
test_pid_diagnostics_mutations 要求每个单处缺陷实际编译成功，并由黄金或性质回归退出 1 检出；
覆盖阶段误报、反馈修正/钳位、下一拍积分、采用周期、拒绝清空、跟踪未执行阶段和重复推进。
这些验证与原 PID 生命周期、数值保护和其他策略回归共同在 GCC/Clang C++17 下执行。
