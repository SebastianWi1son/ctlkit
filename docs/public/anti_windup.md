---
class: fact
generated: false
---
# PID 抗饱和选用指引

执行器会饱和的环才需要本页。各策略的精确行为见 [PID 契约](spec/pid.md)；
推荐所依据的文献与仿真数据见 [抗饱和研究](../shared/research/anti_windup.md)。
仿真只覆盖无延迟的一阶对象，本页给出起点配置，最终仍须在实际工况验收饱和与恢复。

## 先回答三个问题

1. **参考值在进入 PID 前是否已经整形？** 起步、回零与换向应在命令侧完成（Ramp、SmoothPlanner 或车体指令整形）。
   整形后设定值很少把 PID 推到饱和，抗饱和主要用于扰动和不可达工况。
2. **饱和发生在哪里？** 如果只发生在 PID 自己的 out_range，PID 能看到；如果下游还有更严或会变化的限制
   （母线电压、SVPWM、矢量限幅、电调限流），PID 看不到，必须由调用方通过方向端口告知。
3. **更关心设定值响应还是负载扰动恢复？** 这决定是否加反算以及 Tt 取多大。

## 推荐组合

| 工况 | 推荐配置 | 原因 |
|---|---|---|
| 默认起点：PID 输出即实际执行量 | out_range 设为真实执行能力；开启 conditional_integration；i_range 作兜底 | 条件积分无需额外参数，仿真中设定值与扰动两类工况都无明显超调 |
| 下游另有更严或可变的限制 | 上一行配置，并每拍把“请求超过实际执行”的方向写入 Ports::limit_pos_ / limit_neg_ | 反算与不接端口的条件积分都看不到下游限制，仍会 windup；接入端口后基本消除 |
| 设定值不可达或需要更快退出饱和 | 在默认配置上加反算，Tt 从 Ti 起调 | Tt = Ti 时设定值响应最快；它只回灌 PID 自身的限幅，不替代方向端口 |
| 负载扰动为主 | 若加反算，Tt 取小于 Ti（如 Ti/4 到 Ti/2），不要过小 | Tt = Ti 在持续扰动饱和后释放时会明显超调；Tt 过小又会拖慢设定值响应 |
| 参考值无法在命令侧整形的大阶跃 | 可考虑积分分离（必要时加迟滞） | 它按误差大小而非是否饱和判断，阈值依赖误差单位，扰动工况表现较差，不作为主要抗饱和手段 |
| 手动与自动控制切换 | 使用 initialize 或跟踪模式 | 这是无扰接管，见 [持续跟踪](spec/pid.md#持续实际输出跟踪)，与抗饱和配合使用 |

ctlkit 中 Ti = kp / ki（秒）。积分限幅只设上下界，单独使用时仍会在持续饱和后超调；
它的范围必须覆盖稳态所需的积分贡献，否则会留下稳态误差。各策略的组合优先级见 [条件积分](spec/pid.md#条件积分默认关闭) 与 [反算抗饱和](spec/pid.md#反算抗饱和默认关闭)。

## 起点示例

速度环输出为归一化执行量、下游驱动另有限流时：

```cpp
#include <pid/solver/pid_solver.hpp>

ctl::pid::PID speed_pid(ctl::pid::Config{}
    .kp(kp).ki(ki)
    .out_range(effort_limit)      // 与驱动可执行的范围一致
    .i_range(effort_limit)        // 兜底，覆盖稳态所需积分
    .conditional_integration(true));

ctl::pid::Ports ports;
// 每拍：用上一拍的请求与驱动实际执行量比较，告知受限方向。
ports.limit_pos_ = requested_previous > applied_previous;
ports.limit_neg_ = requested_previous < applied_previous;
const auto result = speed_pid.solve(reference_shaped, speed_measured, dt, &ports);
```

方向反馈有一拍延迟；首次运行、重新使能或限制解除时应清零，规则见 [条件积分](spec/pid.md#条件积分默认关闭)。
