# 使用与接入指南

本页用于选择组件和接入下游。精确公式、配置域、状态与错误契约由 [组件契约](spec/README.md)维护；本页列能力和入口，数值细节沿链接查阅。当前版本与兼容政策见 [项目入口](../../README.md#当前版本)。

## 全部组件能力

| 需求 | 组件与现有能力 | 推荐受检入口 | 契约 |
|---|---|---|---|
| 根据目标与测量产生控制输出 | PID：P/I/D、测量微分、滤波、输出限幅、积分策略、前馈、接管与诊断；具体可选能力见下表 | `ctl::pid::PID` 的 `solve` / `solve_with_diagnostics` | [PID](spec/pid.md) |
| 平滑一个采样信号 | LPF：一阶低通、读取状态、受检状态注入与复位 | `ctl::signal::lpf::Solver` | [LPF](spec/lpf.md) |
| 限制信号逐拍变化率 | Ramp：追随目标、读取状态、受检状态注入与复位 | `ctl::signal::ramp::Solver` | [Ramp](spec/ramp.md) |
| 让目标变化更平滑 | SmoothPlanner：Ramp 加两级 LPF，支持统一注入或完整三层状态恢复 | `ctl::planning::smooth_planner::Solver` | [SmoothPlanner](spec/smooth_planner.md) |
| 抑制零附近的小误差 | Deadzone：抛物线软死区或硬死区，无运行历史 | `ctl::signal::deadzone::Solver` | [Deadzone](spec/deadzone.md) |
| 按变化率、加速度约束到达目标 | Trapezoid：离线构造/查询、在线逐拍推进、从当前 value/rate 重规划、完成状态及制动不足策略 | `ctl::planning::trapezoid::RateTrapezoidSolver` | [Trapezoid](spec/trapezoid.md) |

SmoothPlanner 用于信号整形；完整的速度、加速度、jerk 约束不能直接用它表达。Trapezoid 规划结束时 rate 为零，允许阶段间 accel 跳变，不提供 jerk 限制。库不包含陷波器、观测器、自动调参或硬件驱动。

### PID 可选能力

积分限幅、积分分离、条件积分、方向端口与反算的组合选择见 [抗饱和选用指引](anti_windup.md)。

| 能力 | 接入方式 | 适用问题与边界 |
|---|---|---|
| 测量微分、D 项滤波 | `kd`、`d_filter_Tf`；可通过 `Ports::meas_dot_` 注入测量导数 | 设定值变化不直接进入 D；外部导数的符号与单位须符合 [每拍端口](spec/pid.md#每拍端口ports) |
| 输出与积分独立限幅 | `out_range`、`i_range`，支持对称/非对称区间 | 限制总输出和积分贡献；零与关闭的区别见 [限幅迁移](spec/pid.md#限幅区间与迁移) |
| 积分分离及迟滞 | `integral_separation` | 大误差时冻结误差积分；迟滞减少阈值附近反复启停，见 [分离规则](spec/pid.md#积分分离迟滞默认关闭) |
| 条件积分与方向反馈 | `conditional_integration`、`Ports::limit_pos_` / `limit_neg_` | 阻止继续向受限方向积累；接入下游最终限幅方向，见 [条件积分](spec/pid.md#条件积分默认关闭) |
| 反算抗饱和 | `back_calculation_Tt` | 用内部最终输出修正下一拍积分；不是普通控制下的外部实际输出回灌，见 [反算反馈](spec/pid.md#反算抗饱和默认关闭) |
| 前馈 | `Ports::feedforward_` | 将外部模型补偿纳入总输出限幅，见 [前馈通道](spec/pid.md#前馈通道) |
| 周期范围与异常处理 | 构造时传入 `PeriodPolicy` | 按项目周期范围替换或拒绝异常 dt，并交付结果，见 [周期策略](spec/pid.md#周期策略) |
| 初始状态与持续实际输出跟踪 | `initialize`、`Ports::tracking_` / `tracking_output_` | 启停或手动控制期间同步历史；不承诺恢复自动控制后的首拍输出完全不变，见 [初始化](spec/pid.md#完整状态初始化)和 [持续跟踪](spec/pid.md#持续实际输出跟踪) |
| 完整运行检查点 | `snapshot` / `restore` | 同配置对象的运行恢复；不是原始结构体持久化协议，见 [完整快照](spec/pid.md#完整运行快照) |
| 在线增益及积分注入 | `set_gains`、`set_integral` | 修改允许在线变化的部分；限幅、滤波等固定配置需重建对象 |
| 观测、故障及按需诊断 | `get_state`、`status`、`input_fault`、`solve_with_diagnostics` | 查看分量、限制原因及实际采用的周期等；缓存与本拍诊断区别见 [观测出口](spec/pid.md#观测出口m1)和 [运行诊断](spec/pid.md#按需运行诊断) |

## 选择调用层

下游常规接入优先使用上表的受检入口：组件自行验证当前输入和实际运行状态，失败附错误，成功才推进状态。

直接包含 `core/` 算法入口适合已经有独立检查与状态管理的调用方；它不是受检入口的另一种名字。LPF/Ramp/SmoothPlanner/Deadzone 原语的 `calc` 不自动串联检查；PID `Core::calc` 接收显式历史并返回候选；梯形 Planner 构造轨迹后按指定时间查询，均须满足各自前提。两层真实头文件、命名空间与依赖的唯一映射见 [契约索引](spec/README.md#命名空间与模块布局)。

## 接入构建

### CMake

已有完整 ctlkit 副本时，在下游构建中导入仓库根并链接所需目标。以下 `controller` 是下游已有的应用目标：

```cmake
add_subdirectory(third_party/ctlkit)
target_link_libraries(controller PRIVATE ctlkit::pid ctlkit::trapezoid)
```

只需 LPF 等纯头组件时也链接相应 INTERFACE 目标，以获得 include 路径和 C++17 要求。独立导入组件、目标依赖及归档列表见 [按需构建](spec/README.md#按需构建)。构建指定下游目标可以避免编译无依赖的组件；裸构建默认可能构建所有已声明的非排除目标。

### 手工构建

将 ctlkit 仓库根加入 include 路径，并使用 C++17。LPF/Ramp/Deadzone/SmoothPlanner 无需编译自身 cpp；PID 与梯形需要以下实现文件，保留仓库相对路径；CMake 为这些文件加的浮点选项见 [浮点收缩政策](spec/README.md#浮点收缩政策)：

| 组件 | 实现文件 |
|---|---|
| PID | `pid/core/pid.cpp`、`pid/solver/pid_solver.cpp` |
| Trapezoid | `planning/trapezoid/core/trapezoid.cpp`、`planning/trapezoid/core/plan/profile_construction.cpp`、`planning/trapezoid/core/evaluate/phase_reference.cpp`、`planning/trapezoid/solver/trapezoid_solver.cpp`、`planning/trapezoid/solver/solve/plan.cpp` |

## 最小调用示例

下面的配置值只演示接口，不是具体设备的调参建议。示例用非零进程退出码表示失败；实际下游应上报错误并执行自己的故障处置。

### PID

```cpp
#include <pid/solver/pid_solver.hpp>

int main() {
    const auto config = ctl::pid::Config{}.kp(2.0f).ki(8.0f)
        .out_range(-3.0f, 10.0f).i_range(3.0f);
    ctl::pid::PeriodPolicy period;
    period.dt_min_ = 0.0005f;
    period.dt_max_ = 0.002f;
    period.dt_fallback_ = 0.001f;
    period.action_ = ctl::pid::PeriodAction::reject;
    ctl::pid::PID controller(config, period);
    if (controller.configuration_error() != ctl::pid::Error::none) { return 1; }

    ctl::pid::Diagnostics diagnostics;
    const auto result = controller.solve_with_diagnostics(1.0f, 0.0f, 0.001f, diagnostics);
    if (result.error_ != ctl::pid::Error::none) { return 2; }
    // result.value_ 是本拍有效输出；diagnostics 是本次调用的诊断。
    return 0;
}
```

不需要诊断时调用 `solve(command, measure, dt)`。每个成功调用推进一个控制拍，不为获取诊断再重复调用一次。启停历史、方向反馈与手动接管依实际场景按上表接入。

### LPF、Ramp、SmoothPlanner 与 Deadzone

```cpp
#include <signal/lpf/solver/lpf_solver.hpp>
#include <signal/ramp/solver/ramp_solver.hpp>
#include <signal/deadzone/solver/deadzone_solver.hpp>
#include <planning/smooth_planner/solver/smooth_planner_solver.hpp>

int main() {
    ctl::signal::lpf::Solver filter(0.02f);
    ctl::signal::ramp::Solver ramp(30.0f);
    ctl::planning::smooth_planner::Solver planner(30.0f, 0.02f);
    const ctl::signal::deadzone::Solver deadzone(0.1f, true);
    const auto error_none = ctl::signal::SignalError::none;
    if (filter.set_state(0.0f) != error_none
        || ramp.set_state(0.0f) != error_none
        || planner.set_state(0.0f) != error_none
        || deadzone.configuration_error() != error_none) { return 1; }

    const auto filtered = filter.solve(1.0f, 0.001f);
    const auto limited = ramp.solve(1.0f, 0.001f);
    const auto smoothed = planner.solve(1.0f, 0.001f);
    const auto shaped = deadzone.solve(0.05f);
    if (filtered.error_ != error_none || limited.error_ != error_none
        || smoothed.error_ != error_none || shaped.error_ != error_none) { return 2; }
    return 0;
}
```

这四次调用分别演示组件，未串成处理链。需要组合时，只把检查成功的 `value_` 交给下一层。复位、状态注入及零配置含义按各组件契约处理，不能将所有零值理解为关闭功能。

### Trapezoid 在线规划

```cpp
#include <planning/trapezoid/solver/trapezoid_solver.hpp>

int main() {
    namespace tp = ctl::planning::trapezoid;
    const tp::RateTrapezoidConstrains constraints{30.0f, 60.0f};
    tp::RateTrapezoidSolver planner(constraints);
    if (planner.initialize(0.0f, 0.0f) != tp::SolverError::none) { return 1; }

    const auto result = planner.solve(1.0f, 0.001f);
    if (result.error_ != tp::SolverError::none) { return 2; }
    // 每拍继续 solve；改目标时从上一已接受参考重规划。
    // result.state_ 交付 value/rate/accel；finished_ 只表示参考到达终点。
    return 0;
}
```

默认制动不足时越过目标后返回。选择旁路会改变参考连续性约定，须先阅读 [在线 Solver 与制动策略](spec/trapezoid.md#在线受检-solver)。`RateTrapezoidConstrains` 的历史拼写是实际类型名。

## 错误与运行状态

| 受检入口 | 失败结果 | 运行状态 |
|---|---|---|
| PID | 显式 Error，输出为上一已接受输出 | 保持历史与观测，置粘滞故障；之前的 Status 不代表失败拍的状态 |
| LPF/Ramp/SmoothPlanner | 显式 SignalError，输出 NaN | 保持全部运行历史 |
| Deadzone | 显式 SignalError，输出 NaN | 无运行历史 |
| Trapezoid | 显式 SolverError，交付上一已接受参考；未初始化时参考 NaN | 保持轨迹、目标与时钟 |

只在 `error_ == none` 时将本拍结果作为成功计算使用。PID 的兼容 `calc` 只返回标量，无法直接交付本拍 Error；新接入使用 `solve` 可以避免把保持的旧输出误认为新计算结果。错误分类和恢复前提见组件契约。

同一有状态对象由一个调用上下文推进；库不提供跨线程/ISR 的原子快照或调度同步。采样时间、状态接管与执行器动作由下游管理，不能用重复调用补充观测。

## 固定副本与升级

推荐保留完整仓库相对布局，或使用固定提交的子模块。vendor 同步必须来自指定 SHA 的干净导出，避免把工作区草稿和构建目录复制进下游。

从 ctlkit 仓库根执行以下命令。`CTLKIT_SHA` 填要采用的完整提交，`CTLKIT_VENDOR` 填下游已准备好的空目录或新的升级目录：

```bash
set -euo pipefail
CTLKIT_SHA=<已选择的提交>
CTLKIT_VENDOR=<下游空的third_party/ctlkit目录>
git archive "$CTLKIT_SHA" pid signal planning common version.hpp CMakeLists.txt | tar -x -C "$CTLKIT_VENDOR"
python3 scripts/downstream_diff.py <下游仓库路径> --lib <该提交的干净ctlkit检出目录>
```

在副本中记录来源 SHA、同步日期与校验方法；未发布时记录开发提交，不冒充发布标签。校验工具递归覆盖模块头/实现及版本头：上游只取 git 已跟踪的文件（干净导出则跳过构建目录），下游跳过构建目录和以 . 开头的目录；它不验证 CMake 或目标板浮点配置，这两部分另行核对。以源码目录、FetchContent 或子模块直接引用上游的下游没有副本可比，核对所固定的 SHA 即可。

旧下游名可通过带 `// ctlkit-forwarder` 标记的转发头维持；转发头只包含当前组件头和必要别名，不保留旧算法副本。类型别名不能修复旧 PID 配置字段或零值语义，按 [限幅迁移](spec/pid.md#限幅区间与迁移)逐处更新并重编译。升级时核对被删除/改名的旧文件，避免增量覆盖留下双活副本。

## 目标环境验收

先按 [按需构建](spec/README.md#按需构建)建立编译与链接，再核对项目单位、周期范围、启停历史和错误处理。PID 接入最终执行器限幅方向后验证饱和恢复及接管效果；参考轨迹完成不等于物理执行器到位。

受检判断依赖正常浮点语义，拒绝 fast-math/finite-math-only。梯形还要求特定的 binary32 舍入和下溢行为，具体 [浮点前提](spec/trapezoid.md#停止点残差与共同求解)须在目标工具链与运行环境中确认。目标板上的周期、栈和代码体积尚无本库统一测量结论；按实际调用频率和重规划频率测量预算。

## 贡献与验收依据

源码、测试和提交权限见 [仓库规则](../../AGENTS.md)。行为变更同步对应组件契约，数值依据与测试纪律见 [oracle 说明](../../oracle/README.md)。维护者的开放事项见 [现状与开放事项](../shared/OPEN_GAPS.md)，它们不构成已实现能力或已完成的实机验收。
