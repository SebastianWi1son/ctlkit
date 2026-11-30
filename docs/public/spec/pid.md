# PID — 行为契约

> 源码：`pid/solver/pid_solver.hpp`（控制器）、`pid/core/pid.hpp`（单拍计算）；契约分别位于 core/contracts 与 solver/contracts，旧根部头已移除。组织见 [组织与声明约定](README.md#组织与声明约定)
> 血缘：lunokhod `control/wheel` → cyclotron `foc::algo::PID` → ctlkit `ctl::pid::PID`（库化时行为未变，M0 起按本文件演进）
> 血缘：cyclotron `FOC_MATH_SPEC.md` §3.4（该文档已随本库独立而退役）；精确定义**以本文为准**

## 接口

| 成员 | 说明 |
|---|---|
| `PID(const Config &)` | 算法配置一次注入，使用默认周期策略；构造后只有增益可通过 `set_gains` 改变 |
| `PID(const Config &, const PeriodPolicy &)` | 注入算法配置与独立周期策略；策略构造后固定，见「周期策略」 |
| `[[nodiscard]] float calc(cmd, measure, dt, const Ports *ports = nullptr)` | 每拍计算；`ports` = 每拍端口（见下节），缺省 `nullptr` = 旧行为（环内差分）。**签名自模块 5 起冻结**：新特性只往 `Ports` 加字段。返回值标记为 C++17 `[[nodiscard]]`；调用方应使用返回值，显式丢弃可写 `(void)calc(...)` |
| `[[nodiscard]] Result solve(command, measure, dt, const Ports *ports = nullptr)` | 与 calc 使用同一条计算路径；返回本拍错误和输出，见「受检结果与单拍内核」 |
| `[[nodiscard]] Result solve_with_diagnostics(command, measure, dt, Diagnostics &, const Ports *ports = nullptr)` | 同一次受检计算附带运行诊断，见「按需运行诊断」 |
| `[[nodiscard]] Error configuration_error() const` | 返回当前配置的校验结果，不改状态；结果在构造、set_gains 和 restore 改变配置时重新计算，求解和其他入口只读取它；set_gains 或 restore 可修复构造时无效的增益 |
| `void reset()` | 清全部运行时状态（含上一输出）；不动配置；配置仍非法时故障保持置位 |
| `void set_integral(float x)` | 积分注入（bumpless transfer）；有限注入值钳位到 `i_range_`；非有限值或非法配置拒绝并置故障；区间关闭时不钳位 |
| `void set_gains(const Gains &g)` | 在线改增益：全部有限时**成组替换**；否则整组拒绝并置故障；只动 `gains_`（`tunings_` 里的滤波、分离与反算常数构造期已固化，在线改需重建，不在本接口范围） |
| `[[nodiscard]] bool initialize(const InitialState &initial)` | 完整初始化控制历史；成功返回 true，拒绝时返回 false 并置粘滞故障；见「完整状态初始化」 |
| `[[nodiscard]] Snapshot snapshot() const` | 按值取得完整运行检查点；与 get_state 的观测缓存不同，见「完整运行快照」 |
| `[[nodiscard]] bool restore(const Snapshot &)` | 校验并恢复完整检查点；失败保持原历史并置故障，成功采用快照中的故障锁存 |
| `[[nodiscard]] Checkpoint checkpoint() const noexcept` | 按值取得只含运行状态的检查点，不含配置；见「状态检查点」 |
| `void rollback(const Checkpoint &) noexcept` | 回滚到本实例先前的检查点：原样写回运行状态，不校验、不改配置；见「状态检查点」 |
| `const State &get_state() const` | 观测出口：**零拷贝**引用内部缓存；内容及生命周期见「观测出口」 |
| `Status status() const` | 观测出口：按值返回本拍瞬态标志，语义见「观测出口」节 |
| `bool input_fault() const` | 观测出口：粘滞故障标志；触发条件见「观测出口」，`reset()` 按配置重设；`restore()` 采用快照锁存 |

## 受检结果与单拍内核

PID::solve 是新增的受检入口；PID::calc 委托它并返回 Result::value_，既有数值路径保持。
Result 的默认值为 value_=NaN、error_=numerical_failure，表示尚无可用结果。
实际调用成功返回输出及 none；实际调用失败返回上一已接受输出及明确错误，同时置粘滞故障，保持全部运行历史和观测缓存。

| Error | 触发条件 |
|---|---|
| none | 本拍完整候选已提交；input_fault 仍可能保留之前的故障 |
| invalid_configuration | 当前算法配置或周期策略非法，优先于输入检查 |
| invalid_input | command/measure 或启用的外部微分、前馈非有限 |
| invalid_dt | 非有限 dt，或周期策略拒绝有限的越界 dt；替换后成功的拍仍返回 none，并报告 dt_rejected，见「周期策略」 |
| numerical_failure | 已执行的数学中间量或候选结果无法有限表示 |
| tracking_unreachable | 有限的实际输出超出输出范围，或配平所需积分超出积分范围；拒绝整拍 |

Core::calc(configuration, previous, input) 是无持久状态的完整单拍内核。
调用前提是配置已通过 check::validate_configuration，历史有限且符合相应限幅范围，输入有限、dt 为处理后的合法 PID 周期（1e-9 到 0.5，含端点）。
StepInput 保存端口值的副本，外部微分在 solver 读取一次；core 不读取外部指针或替换 dt。
History 保存下一拍需要的五项数值记忆及上一已接受拍的分离冻结状态，State 保持既有观测含义，InitialState 保持既有初始化用途。
core/contracts 的 configuration.hpp 保存 Gains、LimitMode、LimitRange、Limits、Tunings、Config；history.hpp 保存 History；step.hpp 保存 State、Diagnostics、StepStatus、StepInput、Candidate 和 CoreError。
StepStatus 包含原四个算法标志与 tracking_；CoreError 定义 none、numerical_failure、tracking_unreachable。
Candidate::error_ 为 CoreError::none 时，history_/observation_/status_ 才可采用；失败候选不得提交。
solver/contracts 的 input.hpp 保存 Ports 与 InitialState，period.hpp 保存 PeriodPolicy 与 PeriodAction，result.hpp 保存公开 Status 与 Result，snapshot.hpp 保存完整 Snapshot，checkpoint.hpp 保存只含运行状态的 Checkpoint，error.hpp 保存对外 Error；PID 将 CoreError 的两种失败分别映射为同名 Error，Core 不包含 solver 的契约头。
Core 处理 P/I/D、前馈、积分策略、限幅及紧邻运算的数值检查；PID 负责配置/输入检查、dt 策略、故障锁存与本拍结果的提交。
Candidate 使用 StepStatus，不含 dt_rejected_；PID 合并算法标志与本拍 dt 判断，保持既有 Status 字段及顺序。Core 不处理周期替换或粘滞故障。
单拍算法只有一份：函数模板 detail::step，由内部头 core/kernel.hpp 声明、core/kernel_impl.hpp 定义，不属于公开契约；Core::calc、Core::calc_with_diagnostics 与 PID 都调用它。模板参数是编译期功能集，关掉的功能连同它的分支和运算在编译期删除；被删掉的项以 +0.0f 参与原来的加法，所以带符号零与全功能实例相同。功能集只由库定义，目前只有全部开启的 detail::FullFeatures，在 core/pid.cpp 显式实例化一次，行为与模板化之前逐位相同。core/kernel_impl.hpp 只由库自己的实现文件包含，因此每个实例都按库的 [浮点收缩政策](README.md#浮点收缩政策) 编译。detail::step 把下一拍历史、观测和算法标志写入调用方给出的对象；只有全部检查通过后才写历史与观测，且此前已读完上一拍历史，所以 PID 直接传入自己的 history_ 与 state_，不再每拍构造候选再拷贝，失败拍二者保持不变。与 dt 相关的系数（ki·dt·0.5、-kd·(1/dt)、滤波系数 dt/(Tf+dt) 及其补 1-α、Tt>0 时的反算系数 dt/(Tt+dt)）由 detail::prepare 计算并按值返回，运算顺序与「每拍计算」「反算抗饱和」中的公式相同，所以缓存与现算逐位一致；它用 CTL_NOINLINE 保持为独立函数，使除法留在 dt 或配置变化时才走的路径上。PID 持有这组系数，只在本拍处理后的 dt 与缓存的 dt 不等时重算，稳态（dt 不变）路径没有除法；配置变化时清空，规则见「配置」。Core::calc 每次调用现算系数，内部构造 Candidate 交给 detail::step 填写，签名、函数取址兼容和无持久状态承诺不变。detail::step 的正常路径按固定顺序调用 core/terms 下 detail::calc_derivative、detail::calc_integral，再调用同在 core/kernel_impl.hpp 的 detail::calc_output；IntegralResult 与积分实现放在同一内部头，不属于公开契约。主流程形成 P+D+FF 基准、采用积分候选、合成请求并写出本拍结果；calc_output 只负责请求的幅值限制。跟踪路径在微分与非积分贡献之后调用 detail::calc_tracking_integral 配平；两条路径共用结果写出。数值检查的位置与论证见「完整数值异常保护」，失败不提交运行状态。

新增交付方式由 tests/pid_solver_test.cpp 验证错误分类、保持上一输出、拒绝拍轨迹不变、经 set_gains 或 restore 的配置修复、增益变化不掩盖周期策略错误和故障锁存；验证依据见 [oracle 说明](../../../oracle/README.md)。

## 配置（`Config`，构造后仅增益可变）

`Config` 按域分三组（`Gains` / `Limits` / `Tunings`）；1.0.0 将旧标量限幅替换为两个独立的 `LimitRange`，不保留旧字段或设置器。

构造推荐**具名链式设置器**（`Config{}.kp(2.0f).ki(50.0f).out_range(3.0f).i_range(3.0f)`，名字 = 字段名去掉尾下划线）；
C++17 下保持聚合；本次 Limits 布局变更使旧位置初始化必须迁移，迁移后字段与行为继续冻结。

| 字段 | 默认 | 语义 |
|---|---|---|
| `gains_.kp_` / `gains_.ki_` / `gains_.kd_` | 0 | 增益（`ki_` 的量纲 = 输出/误差/秒；`limits_.i_range_` 的端点直接是输出单位的 I 贡献边界） |
| `limits_.out_range_` | disabled，端点 0 | 总输出的独立带符号区间 |
| `limits_.i_range_` | disabled，端点 0 | 积分贡献的独立带符号区间 |
| `tunings_.thresh_i_sep_` | 0 | 冻结阈值；迟滞关闭时 `<= 0` 关闭分离；迟滞开启时见「积分分离迟滞」 |
| `tunings_.d_filter_Tf_` | 0 | D 项一阶 LPF 时间常数；`0` = 直通；负数拒绝 |
| `tunings_.conditional_integration_` | false | 启用按输出限制方向判断的条件积分；false 时忽略该策略及方向反馈，保留旧路径 |
| `tunings_.thresh_i_resume_` | 0 | 有限非负的恢复阈值；迟滞关闭时不参与运行判断 |
| `tunings_.i_sep_hysteresis_` | false | 启用积分分离迟滞，默认关闭 |
| `tunings_.back_calculation_Tt_` | 0 | 反算反馈时间常数（秒）；0 关闭，正值启用，负值拒绝 |

Config::thresh_i_resume 与 Config::i_sep_hysteresis 为对应具名设置器；Config::conditional_integration 设置条件积分开关。
Config::integral_separation 提供完整的单阈值/迟滞组合配置，写入规则见「积分分离迟滞」；原设置器仍各自只修改对应字段。

PID 的配置只在构造、set_gains 接受新增益、restore 成功时改变。这三处同时重新计算配置校验结果，并清空 dt 系数缓存；其他入口（求解、reset、initialize、set_integral、rollback）不改配置，也不触碰这两项缓存。今后新增任何修改配置的入口，都必须同样刷新二者。
Tunings 仅尾部追加字段，旧聚合初值可省略新增项；Config、History 和 PID 布局有变化，需重新编译，不承诺二进制兼容。

## 限幅区间与迁移

LimitRange 的 enabled_ 默认 false，lower_/upper_ 默认 0；运行层只处理带符号区间。
Config::out_range 与 Config::i_range 各有三个重载，返回 Config & 并支持链式配置：

- 单参数 magnitude 写入 [-magnitude,magnitude]；双参数 lower,upper 直接写入启用区间。
- LimitMode::unlimited 关闭区间并将两个端点置零；LimitMode::zero 写入启用的 [0,0]。
- 数字 0 与 zero 等价，均钳死到零；Config{} 默认仍不限幅。同一设置器最后一次调用生效。
- 启用区间必须包含零，即 lower<=0<=upper；支持单向与零宽区间。该约束使构造/reset 的零历史合法；暂不接受 [2,10] 或非零固定值区间。
- 所有端点必须有限，包含关闭区间中未使用的端点；负单参数、颠倒端点、不含零区间和非法枚举值都形成非法配置。
  不取绝对值、不交换端点、不使用默认配置修复；PID 构造即置粘滞故障，calc/initialize/set_integral 拒绝更新。
  非法 LimitMode 经设置器写成反向区间，交给同一配置校验报告。
- 输出与积分区间独立；单向输出加前馈时仍可能需要负积分修正。不自动复制输出边界到积分。
- zero 只钳位相应贡献，不停用 PID 或执行器。输出为零时 I/D 历史仍计算；积分增长是否阻止由条件积分决定。

1.0.0 迁移：旧 limit_out(m)/limit_i(m) 的正值调用改为 out_range(m)/i_range(m)；
旧零或负值关闭调用改为对应 range(LimitMode::unlimited)，不能机械替换为 range(0)。
直接字段与位置初始化须迁移到新的 LimitRange 或具名设置器；下游须重编译并检查布局依赖的序列化/传输。
calc、Ports、State、Status、InitialState 接口及原运算顺序保持；旧黄金配置明确迁移后轨迹和预算保持。

## 输出变化率整形迁移

1.0.0 移除 PID 内置的输出斜坡：删除 Tunings::max_rate_out_、Config::max_rate_out 与 Diagnostics::ramp_limited_，
最终输出即请求经 out_range_ 幅值限幅后的值。起步、回零与换向属于命令整形，PID 只按当前参考与测量计算。
内置斜坡对同一输出的加速、减速和反向一律限速，回零与快速换向因此被拖慢；这类整形应放在参考值一侧。

- 原先未启用斜坡（`max_rate_out_ <= 0`，含默认值）：删除对应设置器调用或字段赋值即可，正常、饱和、
  条件积分、反算与跟踪路径的逐拍结果不变，由既有黄金向量重生成后数据逐字节一致验证。
- 原先启用斜坡做起步平滑：在参考值上使用 [Ramp](ramp.md) 或 [SmoothPlanner](smooth_planner.md)，
  或按车体/轴的需求自行整形后再送入 PID。
- 执行器确需输出变化率限制时由调用方在 PID 之后实施；受限方向经 Ports::limit_pos_/limit_neg_ 送回条件积分。
  内部反算只看到 PID 自身的幅值限幅输出，看不到调用方在 PID 之后施加的整形。
- Config、Tunings、Diagnostics 与 Snapshot 布局变化，Snapshot::version_supported 升为 2，使用方须重新编译。
  ctlkit::pid 不再依赖 ctlkit::ramp；需要 Ramp 的下游自行链接该目标。

## 每拍计算（`calc(cmd, measure, dt)`）

以下是跟踪关闭的正常路径；开启时按「持续实际输出跟踪」配平后共同提交候选。

```
⓪ 配置/输入守卫：配置非法或 cmd / measure / dt 任一非有限 → 本拍**不更新任何状态**（含 D 滤波的内部状态），
                 直接返回上一拍输出（`history_.output_previous_`；有限性判断统一使用 `std::isfinite`）
     ⚠ 这一拍 `state()` / `status()` 也**保持上一拍内容不变**（含 `dt_rejected_`）——早退发生在写状态之前
① 周期策略：check::resolve_period 交付实际采用的 dt 或 invalid_dt，按下节配置替换/拒绝；
     替换标志仅在完整候选成功后交付，拒绝或后段运算失败均保持上一拍状态
② error = cmd - measure;  p_term = kp · error
③ D 项（微分先行 + LPF 候选副本）：微分来源二选一
     if ports 提供了 measure_dot:                          # A1 外部微分（观测器）
         d_raw = -kd · measure_dot                         # 直接替代环内差分；符号约定 = d(measure)/dt
     else:
         difference = measure - measure_prev
         factor = -kd · (1 / dt)
         d_raw = factor · difference                      # 保留原 float 运算顺序；设定值不进 D
     d_term = d_filter.calc(d_raw, dt)                     # Tf=0 → 直通（两条来源同样过滤波）
④ I 项（梯形/Tustin）：
     delta_i = ki · dt · 0.5 · (error + error_prev)
     i_raw   = integral + delta_i
     i_limit = clamp(i_raw, i_range)                      # disabled → 直通
     先判断积分分离；分离生效时采用旧积分
     否则判断下节的条件积分；被阻止时采用旧积分
     两者均允许时采用 i_limit
⑤ 合成输出：
     non_integral = p_term + d_term
     if feedforward != 0: non_integral += feedforward        # 零 FF 保留旧浮点路径
     output = clamp(non_integral + integral, out_range)      # disabled → 直通
⑥ 全部候选通过数值校验后一起写回：积分、滤波、error_prev、measure_prev、state/status
⑦ 记录输出：history.output_previous = output（供 ⓪ 的非法输入路径回退；与 ⑥ 同属“状态写回”）
```

## 周期策略

周期配置由 solver 独立持有；不进入 core 的 Config、History 或 StepStatus，不改变 calc/solve 的参数和既有公开字段。
新增构造重载保存 PeriodPolicy 副本；单参数构造委托默认策略，旧数值与故障路径保持。

| 字段 | 默认 | 契约 |
|---|---|---|
| dt_min_ | 1e-9 秒 | 项目允许的最小周期，含端点 |
| dt_max_ | 0.5 秒 | 项目允许的最大周期，含端点 |
| dt_fallback_ | 0.001 秒 | 原周期越界且选择替换时采用的周期 |
| action_ | PeriodAction::substitute | substitute 为替换，reject 为拒绝整拍 |

PeriodPolicy::dt_min_supported 与 dt_max_supported 固定基础范围为 [1e-9, 0.5] 秒。
项目范围必须包含于基础范围内且 dt_min_<=dt_max_；允许两个端点相等。
三个浮点字段必须有限，dt_fallback_ 必须落在项目范围内，action_ 必须是已定义枚举值。
拒绝模式也校验替代值，不忽略非法字段。非法策略报告 invalid_configuration，不交换端点、不钳位或改用默认策略；修复固定策略需要重建对象。
configuration_error 同时反映算法配置与周期策略的校验结果；构造、reset、initialize 和积分注入沿用现有配置拒绝与故障生命周期。

check::validate_period_policy 校验策略；check::resolve_period 要求策略已校验，交付内部 PeriodDecision：
成功才提供可采用的 dt_，失败默认 dt_=NaN、error_=invalid_dt。决策对象放在 check/period.hpp，不属于运行快照。

- 非有限原始 dt 始终拒绝；有限且在项目范围内时直接采用，substituted_=false。
- 有限越界 dt 在 substitute 模式采用 dt_fallback_，成功拍返回 none 并置 dt_rejected_；该替换本身不置 input_fault。
- reject 模式拒绝有限越界 dt，返回上一已接受输出与 invalid_dt，置粘滞故障；全部历史、观测与 Status 保持。
- 替换后若数学运算失败，返回 numerical_failure，并沿用整拍拒绝规则；不提前写入替换标志。
- 错误优先级保持：配置、command/measure、非有限 dt、端口输入、有限周期范围、数学计算。
  因此同时有非法端口与有限越界 dt 时，先返回 invalid_input；非有限 dt 在读取端口之前拒绝。

PID 不读取时钟，也不补算被拒绝的拍。使用内部测量差分时，后续 dt 须对应当前测量与上一已接受测量之间的时间；
恢复后无法满足该约定或项目范围时，由调用者通过已有 initialize/reset 建立新的历史起点。
替代周期是显式应急计算规则，不声称恢复真实经过的时间或遗漏的采样。

独立数值期望继续来自既有黄金 CSV；新增周期选择、拒绝与生命周期性质及变异验证见 [oracle 说明](../../../oracle/README.md#pid-周期策略验证)。

## 积分分离迟滞（默认关闭）

迟滞只控制是否采用本拍积分候选，不改变梯形公式、微分或输出限幅。
恢复阈值直接配置，不通过冻结阈值减宽度计算。所有阈值必须有限，恢复阈值必须非负；关闭时也校验。
开启时要求 `0 <= thresh_i_resume_ < thresh_i_sep_`，相等或反向区间报告 invalid_configuration，不修复配置。

Config::integral_separation 返回 Config &，按参数数量归一化为既有三个字段：

- 单参数 threshold 写入 thresh_i_sep_=threshold、thresh_i_resume_=0、i_sep_hysteresis_=false；有限非正 threshold 沿用关闭分离的语义。
- 双参数 threshold_freeze,threshold_resume 原样写入两个阈值并设置 i_sep_hysteresis_=true；不交换、不截断、不取绝对值，相等、反向或非有限值由同一配置检查拒绝。
- 每次组合调用完整替换分离配置，支持从双阈值切回单阈值，清除旧恢复阈值和迟滞开关；其他配置字段保持。
- 原 thresh_i_sep/thresh_i_resume/i_sep_hysteresis 设置器和直接字段仍有效，之后对相应字段的写入生效；不改变其既有含义。

组合入口不新增运行字段或配置转换层，校验、core 阈值选择及状态提交沿用同一链路。

| 上一已接受拍的状态 | 本拍误差绝对值 | 本拍分离状态 |
|---|---|---|
| 未冻结 | <= 冻结阈值 | 未冻结 |
| 未冻结 | > 冻结阈值 | 冻结 |
| 已冻结 | <= 恢复阈值 | 未冻结 |
| 已冻结 | > 恢复阈值 | 冻结 |

中间区域保留前一状态；恰好等于冻结阈值时保留前一状态，等于恢复阈值时解除冻结。
关闭时沿用单阈值规则：非正冻结阈值关闭分离，正阈值下仅绝对误差严格超过它时冻结。
History::integral_frozen_ 保存分离的跨拍记忆；正常控制的完整候选成功后与全部历史一起提交，失败拍不改变它，跟踪模式按下文保留。
分离优先于条件积分，条件阻止不是分离冻结；冻结时仍检查未采用的积分候选，不能掩盖溢出。
构造、reset、成功 initialize 从未冻结开始；set_integral、set_gains 和失败 initialize 保留分离记忆。
数值、生命周期及变异验收见 [迟滞验证](../../../oracle/README.md#pid-积分分离迟滞验证)。

```cpp
const auto configuration = ctl::pid::Config{}.ki(8.0f)
    .integral_separation(1.0f, 0.75f);
const auto single_threshold = ctl::pid::Config{}.ki(8.0f).integral_separation(1.0f);
```

## 条件积分（默认关闭）

开关关闭时，积分仍只受积分分离与 i_range_ 控制；包括方向反馈在内的新判断都不生效。
开启时，以本拍已滤波的 `P + D + FF + 旧积分` 判断不接受本拍增量时的请求：

- out_range_ 启用且该请求 >= upper_：正方向受限；请求 <= lower_：负方向受限。
- out_range_ 关闭：没有 PID 内部幅值限制；仍可使用端口反馈。
- 将内部限制方向与 Ports 的 limit_pos_ / limit_neg_ 分别取或。
- 正向受限且 delta_i > 0，或负向受限且 delta_i < 0：拒绝本拍增量，保留旧积分。
  两方向均受限时阻止非零增量；delta_i == 0 不算阻止。依据增量而非 error 的符号，覆盖负 ki 与梯形跨拍误差。
- 积分分离优先：生效时只报告 i_frozen_，不再报告条件阻止；候选未采用时 i_saturated_ 为 false。

恰好到边界也参与判断，不依赖是否真的发生钳位的 out_saturated_，更不读取上一拍状态标志。
从边界内首次跨界的一拍可以接受积分增量，实际输出仍限幅；下一拍若继续向外增长才阻止。
条件积分本身防止持续积累，不主动消除已保存的过量积分；可选反算策略见「反算抗饱和」。积分冻结不影响误差/测量历史和 D 滤波更新。

方向端口表示该轴输出增加/减少方向受限，不表示积分绝对值的增减。
下游应比较同一坐标系的请求与最终限幅输出，将限制方向送入下一拍；有一拍延迟，首次受限仍可能积分。
首次运行、重新使能清零反馈，无限制时及时清除；不要用整个 dq 矢量受限标志一律冻结两轴。

## 反算抗饱和（默认关闭）

Config::back_calculation_Tt 配置有限、非负的反馈时间常数 Tt。零值不执行反馈运算，保留旧结果。
正值启用后，先按既有误差积分、分离/条件策略、I 范围与总输出范围算出本拍输出。
令 I_used 为本拍采用的积分贡献，u_requested 为整形前的 P+D+FF+I_used，u 为最终输出：

```
alpha  = dt / (Tt + dt)
I_next = clamp(I_used + alpha * (u - u_requested), i_range)
```

这是本项目选择的后向欧拉反馈，alpha 处于 [0,1]；固定非积分贡献和受限输出下，
未钳位的修正是向可实现积分目标的凸组合，不需要额外约束 gain*dt 或通过试探缩小时间。
本拍输出不重算，History::integral_ 保存 I_next，State::integral_ 仍记录本拍实际用于输出的 I_used。
两者可能不同；状态观测不是精确运行历史，set_integral 的原有缓存语义保持。
相加结果必须有限，通过后才提交；差值与修正不单独检查，因为启用的输出区间都包含零，差值的绝对值不超过有限的 u_requested，且 0≤alpha≤1。失败拍保持本拍输出、历史与观测。
内部幅值限制参与反馈，反算后仍执行积分范围约束。
分离/条件积分只拒绝本拍误差增量；反算可以继续消除旧积分，i_frozen/i_blocked 仍报告误差积分策略，
i_saturated 仍只报告本拍采用的误差积分候选钳位，不报告反算后的历史钳位。
该策略使用 PID 自身最终输出；下游实际执行器限制仍可通过方向端口阻止积分。
默认增量仅新增配置字段及设置器，使用方须重新编译。

[反算反馈的工业参考](https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html)
给出限幅误差回灌积分的机制；上述离散时序与时间常数接口是本项目的选择。
独立数值和恢复性质见 [反算验证](../../../oracle/README.md#pid-反算抗饱和验证)。

## 观测出口（M1）

```cpp
struct State  { float error_, p_term_, d_term_, integral_, output_, ff_term_; }; // 最近合法拍的数值快照
struct Status { bool out_saturated_, i_saturated_, i_frozen_, dt_rejected_, i_blocked_, tracking_; };  // 本拍瞬态布尔量
// 粘滞的 input_fault 不在 Status 里（生命周期不同）—— 单独出口 bool input_fault()
```

| 出口 | 语义 | 生命周期 |
|---|---|---|
| `get_state()` | 最近一次合法 `calc` 的分量快照，或成功 `initialize` 写入的初始缓存；构造/reset 后归零 | 每拍或成功初始化覆盖；失败保持 |
| `status().out_saturated_` | 本拍输出**真被** `limits_.out_range_` 钳位（限幅前取未钳位量比较；区间关闭 → 恒 false） | 本拍瞬态 |
| `status().i_saturated_` | **被采纳的积分值真被** `limits_.i_range_` 削过（区间关闭 → 恒 false）。积分分离冻结时候选值虽被削但**不生效** → 不算饱和（与 D-3"只报生效的钳位"一致） | 本拍瞬态 |
| `status().i_frozen_` | 本拍因**积分分离**而冻结（包括迟滞区间内保持冻结）：本拍误差积分候选被丢弃，见反算与跟踪规则。与 `i_saturated_` 互斥（冻结那拍饱和恒 false）；分离关闭时恒 false | 本拍瞬态 |
| `status().dt_rejected_` | 最近成功拍的原始 dt 未采用，而使用配置的替代周期；拒绝拍通过 Result 上报错误，不覆盖此缓存 | 成功拍覆盖；失败保持 |
| `status().i_blocked_` | 本拍积分分离允许，但非零积分增量被条件积分拒绝；仅开关启用时可能为 true，与 i_frozen_ / i_saturated_ 互斥 | 本拍瞬态 |
| `status().tracking_` | 最近已接受拍处于实际输出跟踪模式；构造/reset/initialize 清除，失败保持 | 本拍瞬态 |
| `input_fault()` | 输入、配置、注入或运算异常时置位；见完整数值异常保护 | **粘滞**，`reset()` 按配置重设；`restore()` 采用快照锁存 |

- 报告限幅钳位（`out_saturated_` / `i_saturated_`）、分离冻结（`i_frozen_`）、dt 兜底（`dt_rejected_`）与条件积分拒绝（`i_blocked_`）。

## 按需运行诊断

PID::solve_with_diagnostics(command, measure, dt, diagnostics, ports) 与 solve 使用同一受检路径，
每次调用只推进一个控制拍；不要为取得诊断再调用一次 solve/calc。
Diagnostics 位于 core/contracts/step.hpp，保存本拍数学过程的观测，不是控制历史或错误记录。
选择独立函数名保留已有 solve 与 Core::calc 的函数取址兼容；Core::calc_with_diagnostics 提供同样的数学观测，调用前提与 Core::calc 相同。

| 字段 | 成功拍语义 |
|---|---|
| dt_used_ | 本拍实际采用的周期；是否替换仍由 Status::dt_rejected_ 报告 |
| output_requested_ | 正常控制时实际算出的 P+D+FF+I_used，总输出限幅之前 |
| output_limited_ | 正常控制时幅值限幅后的输出，即本拍最终输出 |
| integral_feedback_ | 本拍反算公式实际算出的修正量，反馈积分范围钳位之前；未执行反算时为零 |
| integral_next_ | 成功提交的下一拍积分历史；可与 State::integral_ 的本拍 I_used 不同 |
| feedback_saturated_ | 反算候选被积分范围钳位时为 true；独立于原有 i_saturated_ |

integral_feedback_ 不是钳位后的实际积分变化量；观察反馈最终效果时结合 integral_next_ 与 State::integral_。
诊断仅复制已计算的值及比较阶段结果，不为诊断执行额外差值、求和或除法，避免产生仅诊断路径才有的数值故障。
跟踪拍跳过正常请求、幅值限幅与反算：output_requested_/output_limited_ 为 NaN，feedback_saturated_ 为 false，
integral_feedback_ 为零，dt_used_/integral_next_ 有效；已执行输出仍从 State 或 Result 获取。

默认 Diagnostics 的全部浮点字段为 NaN、标志为 false。
每次调用先清空交付对象；成功后交付完整诊断，任何配置、输入、周期、不可接管或后段数学失败都保持这个空值，
不得把部分候选或上一拍诊断当成本拍结果。调用方先检查 Result::error_，再读诊断；故障锁存和拒绝拍历史保持规则不变。
诊断按调用方提供的对象交付，不在 PID 中缓存，不进入 State、Status、History 或 Snapshot；
reset/initialize/restore 不修改调用方已保存的诊断。接口不增加线程/ISR 原子性。
普通 solve/calc 不构造诊断交付对象；诊断入口没有堆分配、日志 IO 或迭代搜索。

```cpp
ctl::pid::Diagnostics diagnostics;
const auto result = controller.solve_with_diagnostics(command, measure, dt, diagnostics, &ports);
if (result.error_ == ctl::pid::Error::none) {
    // 同拍读取 controller.get_state()/status() 与 diagnostics，供调用方记录或显示。
}
```

独立黄金夹具、精确推导与变异验收见 [oracle 说明](../../../oracle/README.md#pid-按需运行诊断验证)。

## 状态与复位

- PID 持有私有 `history_`，集中保存积分、上一误差、上一测量、D 滤波输出、上一输出及分离冻结记忆；`state_` / `status_` 为观测缓存，`input_fault_` 为故障锁存。Core 不持有跨拍状态；D 滤波以历史中的滤波输出为状态，按 LPF 契约的同一公式计算，不构造 LPF 对象。
- `reset()`：运行历史与观测缓存清零，故障由配置有效性重设；等价于相同配置的新对象；**不触碰**配置。
- 注意：`reset()` 后测量历史为零，若首拍 measure 非 0，D 项会出现一拍脉冲
  （微分先行的正常语义；`set_integral` 只注入 I 项，不能消除该 D 脉冲；需要时初始化测量历史或使用外部微分端口）。

## 完整状态初始化

InitialState 提供五个有限初值：

| 字段 | 用途与单位 |
|---|---|
| error_prev_ | 下一拍梯形积分使用的误差历史，单位同 cmd/measure |
| measure_prev_ | 下一拍环内差分使用的测量历史，单位同 measure |
| integral_ | I 项贡献，已经包含积分增益，单位同输出 |
| d_filter_output_ | D 滤波器的输出历史，已经包含微分增益，单位同输出；不是测量导数 |
| output_ | 上一拍输出历史 last_output，拒绝拍按它返回，单位同输出 |

initialize 先校验全部字段、kp × error_prev 的有限性以及完整配置有效性；
I/output 初值不得超出对应启用区间，等于任一端点允许；区间关闭时不限幅。
拒绝时返回 false，置 input_fault；所有数值缓存、隐藏历史和瞬态 status 保持原值，不截断初值或部分写入。

成功时一次写入全部历史、I、D 滤波状态与 last_output；
观测缓存为 error=error_prev、P=kp × error_prev、I=integral、D=d_filter_output、output=output 初值。
status 全清，分离冻结记忆清除，已有 input_fault 保留；配置保持不变。
不要求 P+I+D 等于 output，因为限幅后的输出可以不同于当前请求。
初始化的 ff_term_ 缓存为零，下一次合法 calc 才记录本拍前馈；它不作为下一拍的输入或控制历史。
这是初始缓存，不代表执行过一次 calc，也不是跨实例精确恢复协议。

调用方在控制周期之间或互斥保护内调用；本接口不提供跨线程/ISR 原子性。
接管时可设误差/测量历史为当前值，用 I=实际总输出−P−D−计划施加的FF 配平并检查可实现性；
实际输出必须属于该环的坐标系与单位，外部方向反馈仍由调用方清理或重新计算。
下一拍继续普通梯形积分、D 滤波、条件积分及输出限幅，不跳过首拍积分，也不保证输出绝对不变。
初始化同时要求完整配置有效；拒绝策略与下节数值异常保护一致。

初始化数值轨迹由 pid_initialized 黄金向量核对完整快照与瞬态标志；
拒绝保持历史、故障生命周期、默认初始化与 reset 的等价关系由 pid_state_test 的性质验证。
独立期望及精确预算见 [oracle 说明](../../../oracle/README.md)。

状态性质由 `tests/pid_state_test.cpp` 覆盖：非法输入拍保持完整快照与瞬态标志，恢复后隐藏的滤波历史
与省略故障拍的运行一致；reset 后与相同配置的新对象一致；积分分离冻结和外部微分期间仍更新历史；
瞬态标志逐拍刷新。固定输入不依赖 PID 输出；等价历史精确比较，无数值容差。
数值输出及 output_ 快照另由现有独立 oracle 黄金向量验证。
条件积分的 pid_conditional 黄金序列同时验证完整数值快照与全部瞬态标志；期望值的 Fraction 验证与零容差依据见 [oracle 说明](../../../oracle/README.md)。

## 完整运行快照

Snapshot 是 solver/contracts/snapshot.hpp 中的按值检查点，不是序列化字节布局。
version_ 默认 Snapshot::version_supported（当前为 2）；不支持的版本被拒绝。
包含完整 Config、PeriodPolicy、History、State、Status 与 input_fault_；snapshot() 只复制，不改状态、不分配堆内存。
History 包括用于下一拍的积分、误差/测量历史、D 滤波、实际/上一输出及分离冻结记忆。
State 仍是最近输出的观测缓存；反算或 set_integral 后可以不同于 History；set_gains 后 P 缓存也可以不同于当前增益乘误差。
这些差异必须原样保存，不通过重算观测或 initialize 代替完整恢复。

restore 要求版本支持、快照配置与周期策略合法、全部历史及观测数值有限且属于相应范围。
错误/微分/输出历史必须与相应观测缓存精确一致，冻结/条件阻止/饱和/跟踪与周期标志不得自相矛盾。
不通过验证追认任意来源的内存；不验证无法从缓存推知的整个过去轨迹，也不强制 P/I/D/FF 之和等于输出。

目标对象的 Limits、Tunings 与 PeriodPolicy 必须与快照完全相同；比较保留零的符号，不使用容差。
Gains 是已有可变配置，恢复时采用快照增益；因此可以修复目标对象的非法增益，但不能改变其固定限幅、滤波或周期策略。
成功一次复制配置、全部历史、观测和锁存，返回 true；不会重新计算、钳位或清除缓存。
失败返回 false，只置粘滞故障，旧配置、历史和观测全部保持。
成功恢复的 input_fault_ 可以为 true 或 false；这是显式历史恢复，与 initialize 保留当前锁存不同。

浮点精度/编译模式和后续输入相同的前提下，可在同配置对象中恢复并继续相同逐拍轨迹；
不包含外部采样时钟、端口指针、执行器状态或线程调度，也不提供跨线程/ISR 原子性。
调用方在拍间或互斥区使用；重启/暂停后须自行建立符合周期策略的 dt 与测量时序。
结构体填充、ABI、字节序不属于该检查点的传输契约；持久化须自行定义带版本的字段编码。
Snapshot 声明字段保持本版本布局，未来语义/模式扩展须更新检查点版本与验证。
独立恢复轨迹、注入缓存与拒绝规则见 [快照验证](../../../oracle/README.md#pid-完整运行快照验证)。
只需在同一实例内回滚运行状态时，用下节的状态检查点，不必复制和校验整份配置。

## 状态检查点

Checkpoint 是 solver/contracts/checkpoint.hpp 中的按值检查点，只含 PID 各入口可能改变的运行状态：History、State、Status 与 input_fault_，不含 Config、PeriodPolicy 和配置校验结果，也不是序列化格式。用途是每拍事务：拍前取 checkpoint()，本拍放弃时 rollback()。
checkpoint() 只复制，不改状态；rollback 原样写回这四部分，不校验、不重算、不置故障，配置与配置校验结果保持当前值。两者都不分配内存、不抛异常。

检查点只能回滚到产生它的那个实例，库不检测这一前提。固定配置（Limits、Tunings、PeriodPolicy）在实例生存期内不变，所以检查点里的历史始终满足本实例的范围要求；换到别的实例上，范围前提可能不成立，属于调用方错误。
其间被 set_gains 接受的增益或 restore 采用的增益属于配置，回滚后保留；被拒绝的 set_gains、restore 与各类拒绝拍只改故障锁存，回滚一并撤销。
回滚后的实例与另一个同配置、从未执行其间各次调用的实例逐位一致，并在相同后续输入下保持一致；这包括 solve、calc、solve_with_diagnostics、reset、set_integral、initialize，以及其间的拒绝和故障。
调用方已保存的诊断不属于检查点，回滚不修改它们；接口不提供跨线程/ISR 原子性。

双胞胎实例性质由 `tests/pid_checkpoint_test.cpp` 验证，变异见 `tests/test_pid_checkpoint_mutations.py`。

## 每拍端口（`Ports`）

```cpp
struct Ports {
    const float *meas_dot_ = nullptr;   // 外部微分（观测器提供）；nullptr → 用环内差分
    bool limit_pos_ = false;           // 增加输出的方向受限
    bool limit_neg_ = false;           // 减少输出的方向受限
    float feedforward_ = 0.0f;         // 本拍前馈，单位与坐标系同输出
    bool tracking_ = false;           // 本拍按实际输出配平积分
    float tracking_output_ = 0.0f;    // 已实际施加的总输出；仅跟踪开启时读取
};
```

| 情况 | 行为 |
|---|---|
| `ports == nullptr` | D 项用环内差分，无外部方向反馈；内部条件积分仍由配置开关控制 |
| `ports != nullptr` 但 `meas_dot_ == nullptr` | D 项用环内差分；方向字段仍可独立使用 |
| `meas_dot_` 指向有限值 | D 项**直接替代**环内差分：`d_raw = -kd·(*meas_dot_)`；**量纲/符号 = d(measure)/dt**（与环内差分同号） |
| `meas_dot_` 指向 NaN/Inf | 按**非法输入**处理（D5-1）：本拍不更新任何状态、返回上一拍输出、置 `input_fault_` |
| `limit_pos_` / `limit_neg_` | 条件积分开关启用时与内部方向限制取或；false 或端口缺省不附加下游限制 |
| `feedforward_` | 有限补偿量，在总输出限幅前加入；缺省为零；非有限值拒绝整拍 |

**为什么要有它（解决的问题）**：D 项本质是对测量的**差分**，差分在高噪声/低采样率下放大噪声；
若系统已有观测器/状态估计器提供高质量导数（如 FOC 的速度估计），环内再差分一次是**重复劳动 + 额外噪声 + 额外相位滞后**。
注入外部导数 = 让 D 项直接用"更干净的同一信息"，同时保留 D 滤波与微分先行的无冲击特性。

## 持续实际输出跟踪

每拍 Ports::tracking_ 为 true 时进入跟踪模式，tracking_output_ 表示已经执行的实际总输出，
单位与坐标系同 PID 输出，并包含前馈贡献。P/D/FF 按本拍命令、测量、端口和已解析 dt 正常计算。
采用 `I = tracking_output - (P + D + FF)`；积分和实际输出必须属于各自范围，否则返回 tracking_unreachable。
配平中间量非有限返回 numerical_failure；跟踪值非有限返回 invalid_input。
不截断实际输出或配平积分，不通过钳位掩盖无法接管的状态。

成功时输出精确采用传入值，保存配平积分、当前误差/测量、D 滤波和实际输出历史；
暂态 tracking_ 为 true，out_saturated/i_saturated/i_frozen/i_blocked 为 false，dt_rejected 仍按周期策略交付。
跟踪时跳过误差积分、分离/条件积分与反算反馈。
分离冻结记忆保留，跟踪拍不参与分离状态转移；恢复正常模式后继续按其历史判断。

tracking_ 关闭或端口为空时沿用普通控制；关闭时不读取或校验 dormant tracking_output_。
构造/reset/成功 initialize 清除 tracking 标志，任何拒绝保持上一已接受拍的标志与全部历史。
本接口用于 PID 暂未掌控执行器时持续同步状态；不能在同一采样拍同时调用两次以计算和回灌，
每次成功调用都推进一次误差/测量与 D 历史。外部实际输出由调用方采样，保持时间、单位和坐标系一致。
返回普通模式的下一拍仍计算误差积分与 P/D 变化，不承诺总输出完全不变；配平受 float 表示精度限制。
此模式不替代普通控制中的执行器反馈协议；方向反馈和内部反算的规则保持。
Ports、StepInput、StepStatus、Status 仅尾部追加字段，calc/solve 参数和既有字段保持；消费方需重新编译。

[持续跟踪的参考场景](https://www.mathworks.com/help/simulink/slref/bumpless-control-transfer-between-manual-and-pid-control.html)
说明手动控制期间同步积分的用途；本项目采用上述每拍受检配平，未引入额外跟踪增益或时间常数。
数值与生命周期验收见 [跟踪验证](../../../oracle/README.md#pid-持续跟踪验证)。

## 前馈通道

下游按模型、目标轨迹或已知负载计算 feedforward_；PID 接收已经换算到本环输出单位和坐标系的补偿量。
本环输出为电压时传伏特，输出为电流时传安培；模型系数、标定、目标导数和零速摩擦方向由下游负责。
补偿可以恒定，也可以每拍变化；每次 calc 读取本次 Ports，空端口等同 FF=0，不记忆上次补偿。
复用 Ports 对象时调用方须刷新其字段；get_state().ff_term_ 只是最近合法拍的记录。

先校验 P+D，再在 FF 非零时求 (P+D)+FF 并检查有限性；零值不执行额外加法，保留既有运算顺序。
该非积分贡献同时用于条件积分基准和最终总请求，FF 不进入误差或梯形积分公式，不受 i_range_ 限制。
反馈修正与 FF 可相互抵消；求和后统一限幅，不先分别钳位各贡献。
out_saturated_ 仍表示内部幅值钳位，现有条件积分开关与外部方向反馈边界保持。

ff_term_ 与其余观测在合法拍一起写回，故障拍保持；构造/reset/成功 initialize 置零该缓存。
FF 非有限或合成运算溢出时整拍拒绝，返回上一拍总输出并置粘滞故障，滤波与其他历史均保持。
运行中突然启用或移除 FF 可以改变总请求；初始化配平见完整状态初始化，下游负责平滑切换和实际执行器边界。
Ports 与 State 仅尾部追加字段，calc 签名不变；下游须重编译并审阅依赖结构体布局的序列化或传输。

前馈固定轨迹由 pid_feedforward 黄金组件核对含 FF 的完整快照与全部瞬态标志；
独立 Fraction 自验与精度预算见 [oracle 说明](../../../oracle/README.md)。异常保持、缺省兼容和初始化/reset 生命周期由数值性质测试验证。

## 完整数值异常保护

本策略覆盖 PID，包括内部 LPF 候选；独立使用的信号/规划组件仍遵循各自契约。
保持公开签名及字段不变，`input_fault()` 统一表示输入、配置、注入或内部运算故障。

- 配置所有浮点字段必须有限，`d_filter_Tf_ >= 0`，`back_calculation_Tt_ >= 0`；负增益允许，迟滞关闭时非正分离阈值沿用关闭语义，恢复阈值及开启条件见「积分分离迟滞」；区间有效性见「限幅区间与迁移」。
  构造发现非法配置立即置故障；不会使用替代配置，`calc`、`initialize`、`set_integral` 在配置非法时拒绝更新。
- `set_gains` 先校验三个增益，非有限时整组拒绝，旧增益和运行历史保持；有效组可以修复构造期非法增益。
  不可在线更改的非法配置需要重建对象。有效注入不会清除已置位的故障。
- `set_integral` 先拒绝 NaN/Inf，再对有限值执行原有限幅；拒绝时连隐藏积分都保持。
  此入口仍仅注入积分，不刷新观测缓存；完整注入使用 `initialize`。
- `calc` 保证任何非有限中间量都使本拍以 numerical_failure 失败，并且在限幅、比较或选择可能掩盖它之前。
  中间量不逐个检查：输入与历史有限，非有限值只能来自溢出或 0·inf，并沿后续加法保持非有限，在以下检查点被拒绝——
  积分原始候选（覆盖误差、梯形误差和与积分增量，先于钳位、分离阈值比较和条件选择）、条件积分基准、
  输出原始请求（覆盖 P、D 的差分/系数/滤波结果、前馈及其合成）、反算相加结果和跟踪配平值。
  非有限候选即使本来会被限幅或丢弃，也拒绝整拍，不能靠钳位掩盖溢出。前馈输入仍在入口校验。
  每处省略的论证写在相应代码旁；错误码、失败不提交状态与诊断清空规则不因检查合并而改变。
- D 滤波只推进副本；任何拒绝均返回有限的上一拍输出，只置粘滞故障，全部数值、隐藏历史和瞬态状态不变。
  合法输入恢复后可继续；若既有合法历史仍导致溢出，可通过完整初始化或 reset 修复运行历史。
- `reset` 清运行历史与瞬态状态，然后按配置有效性设置故障：有效配置清故障，非法配置仍置位。
  构造配置非法时尚无成功拍，保持输出 0；该值由初始状态定义，故障同时可见。
- 有限越界 dt 按「周期策略」替换或拒绝；若替换后的运算失败，瞬态标志也不写回。
- 编译 PID 时禁止 `-ffast-math` / `-ffinite-math-only`，编译期报错；这些假设会删除非有限检查，不能承诺本契约。
  PID 内核还要求带符号零：`-fno-signed-zeros` 会删掉以 +0.0f 参与的加法，改变带符号零。GCC 把该模式暴露为宏，内核编译期报错；
  Clang 不暴露，源码无法识别，因此 CMake 目标为 PID 实现文件私有地加 `-fsigned-zeros`（排在下游选项之后，覆盖下游的 `-fno-signed-zeros`），
  手工用 Clang 编译时须自行保证不带 `-fno-signed-zeros`。验证见 `tests/test_pid_numeric_mutations.py`。

性质回归见 `tests/pid_numeric_test.cpp`：配置各字段、非法注入、限幅前溢出、冻结/阻止候选溢出、隐藏历史保持与恢复。
后段拒绝用例先形成饱和/分离/条件阻止及 dt 拒绝标志，再分别触发 P 或积分候选失败；
恢复时保留非零 I/D 增益，核对误差与测量历史、滤波、完整快照和原有非零瞬态标志未被改写。
固定输入由 IEEE binary32 上界与恒等性质构造；精确比较不使用容差。
oracle 按本节独立实现拒绝策略，正常数值轨迹继续由既有黄金向量与外借尺子验收。

### 非法输入（NaN / Inf）

- `cmd` / `measure` / `dt` 任一非有限 → **本拍不发散**：不更新任何状态（积分、误差、测量、D 滤波内部状态全部保持），
  返回上一拍输出；下一拍给合法输入即可继续，无需 `reset()`。
- 为什么这样：① 非法值进积分器会**永久锁死**（`constrainf(NaN)` 两个比较均假 → 原样返回 NaN）；
  ② 返回上一拍输出对 FOC 最安全（电压指令不跳变）；③ 不更新状态才能保证"污染零传播"。
- 静默回退的**区分手段**：`input_fault()`（粘滞）——M1 已补；上层据此决定是否切断/降级（数值本身不跳变）。
- 覆盖：`tests/smoke_test.cpp` 的 `test_pid_nan_recovery`（含积分状态不被污染、恢复后继续累积）；
  oracle（`oracle/refctl.py`）同步实现了该行为。

## 设计决策记录（为什么是这样）

| 决策 | 理由 |
|---|---|
| 微分先行（D 对测量微分） | 设定值阶跃不进 D 项 → 无微分冲击（derivative kick） |
| 梯形（Tustin）积分 | dt 抖动/变化时比矩形积分精度高、漂移小 |
| 积分分离 | 大误差起步阶段冻结积分，防超调；`<=0` 关闭以保持 0=disabled 语义 |
| 积分预限幅（而非只限输出） | 饱和期间限制积分增长（静态抗饱和） |
| PID 不整形输出变化率 | 起步、回零与换向是命令整形，放在参考值一侧；PID 只做幅值限制，见「输出变化率整形迁移」 |
| dt 逐次传入（非构造固定 Ts） | 多环共用、变周期现实；守卫防除零/垃圾 dt |
| 数值异常时返回**上一拍输出**（而非 0） | 对 FOC 安全：输出不跳变，不会把"非法输入"误传成"零电压"；上一输出保存在 History 中 |
| `set_integral` 注入值钳位到 `i_range_` | 防"注入即 windup"；与内部预限幅语义一致（AC_PID 同款） |
| 区间启用与端点分开表达 | 默认关闭，零端点是合法边界；显式 zero 与 unlimited 的含义分开，迁移见本契约 |

## 使用边界与扩展候选

数值保护已覆盖配置、注入及内部运算；下游仍负责故障后的执行器处置与物理边界验收。

Core 是前提由调用方保证的轻量层：配置已校验、历史有限且在范围内、输入有限、dt 已按周期策略处理。它供自行承担这些边界检查的使用者，每次调用现算 dt 系数、不缓存；它仍执行「完整数值异常保护」中的数值检查并报告失败，但不检查上述前提，违反前提时的结果不受本契约约束。需要配置、输入、周期检查和故障锁存时使用 PID。

维护与候选事项见 [开放问题](../../shared/OPEN_GAPS.md)；它们不改变本页已定义的能力。

| 编号 | 缺口 | 影响 |
|---|---|---|
| B1 | 已有条件积分与默认关闭的反算反馈 | 上游恢复算法已验收；下游最终限制反馈与物理恢复仍需实机验收 |
| — | 无目标滤波 | 信号整形可先外置组合，新增入口按真实工况评估 |

## 变更历史

| 版本 | 变更 |
|---|---|
| 1.0.0 | 单拍内核 detail::step 与 detail::prepare 改为按编译期功能集实例化的模板，目前只有全功能实例；PID 与 Core 的结果、错误码与诊断语义逐位不变 |
| 1.0.0 | PID 缓存与 dt 相关的系数，dt 不变时不做除法；非有限检查合并到不会被掩盖的检查点；D 滤波不再构造局部 LPF；以上结果、错误码与诊断语义均逐位不变 |
| 1.0.0 | 新增只含运行状态的 Checkpoint 与 checkpoint()/rollback()，供同一实例的每拍事务回滚，不复制、不校验配置；Snapshot 与 restore 不变 |
| 1.0.0 | 单拍算法收为内部 detail::step，PID 原地写历史与观测，不再每拍构造并拷贝 Candidate；Core::calc 签名与全部结果、错误、诊断语义不变 |
| 1.0.0 | 配置校验改为在构造、set_gains、restore 时计算并保存，求解不再逐次校验整份配置；错误分类、优先级和修复方式不变 |
| 1.0.0 | 移除内置输出斜坡及其配置、诊断与快照字段，Snapshot 版本升为 2，见「输出变化率整形迁移」 |
| 1.0.0 | Limits 替换为独立 LimitRange；配置提供单/双参数与 LimitMode 重载，零区间与关闭分开表达，迁移见本契约 |
| 0.1.1 | 新增 `Config` 具名链式设置器（8 个字段各一个；只增不改，结构仍为聚合，位置初始化不失效） |
| 0.1.1 | 新增 `status().i_frozen_`（分离冻结出口，与 `i_saturated_` 互补：一个答"顶住了吗"、一个答"这拍积分了吗"） |
| 0.1.1 | 审计修复：`dt` 守卫加下界（`dt < 1e-9`）+ `status().dt_rejected_`；`i_saturated_` 改为"只报被采纳的钳位"（TODO T2/T3） |
| 0.1.0 | M1 观测出口：`State` / `Status` + `get_state()` / `status()` / `input_fault()` / `set_gains`（纯新增，行为不变） |
| 0.1.0 | M2/A1：`Ports` 首次登场（`meas_dot_` 外部微分注入）+ `calc` 签名冻结（尾部默认参数端口） |
| 0.1.0 | 配置分组：`Config` → `Gains` / `Limits` / `Tunings`（字段名不变、无旧路径别名；行为逐字等价） |
| 0.1.0 | M0：「`0` 语义统一（D-1）——限幅类 `<= 0` = 不限幅；斜坡 0=关闭在构造期归一化；**行为变更点：`limit = 0` 的既有配置** |
| 0.1.0 | M0 部分：NaN/Inf 守卫（返回上一拍输出、零污染）、`set_integral`（clamp 注入）、`CTL_NODISCARD` |
| v0.0.1 | 库化（`foc::algo` → `ctl`），行为未变 |
