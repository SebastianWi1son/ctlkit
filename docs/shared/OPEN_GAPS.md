# 现状与开放事项

行为以 [契约索引](../public/spec/README.md) 为准；本页只记录版本状态、待决事项和尚未验收的内容，不授予源码修改权限。

## 版本状态

- v1.0.0 开发中、未发布；版本号唯一来源是 `version.hpp`。下游按已提交的 SHA 固定副本并记录来源。
- 2026-10-11 起 develop/1.0.x 冻结为内部下游试用基线：公开头路径、命名空间、配置字段、调用签名和既定行为不变；
  缺陷修复、回归测试和文档澄清仍可经 topic 验收后合入。重新开放功能开发须用户明确决定。
- 冻结期内经用户授权的改动：
  - 2026-11-24 移除 PID 内置输出斜坡（KND TransferRobot 反馈），迁移见 [PID 契约](../public/spec/pid.md#输出变化率整形迁移)，已合入并恢复冻结。
  - 2026-11-28/29 topic `refactor/1.0.x/pid-hot-path`：PID 去掉每拍候选拷贝、新增只含运行状态的检查点、缓存 dt 系数与配置校验；
    LPF 与 SmoothPlanner 受检入口每拍只算一次；PID 单拍内核按编译期功能集模板化（目前只有全功能实例）。
    结果逐位不变，代价见 [PID 目标平台代价画像](research/pid_target_cost.md)。2026-11-30 按用户指示合入 develop/1.0.x。
  - 2026-11-30 文档瘦身（topic `docs/1.0.x/slim-docs`）按用户指示合入 develop/1.0.x。

## 待用户决定

| 事项 | 现状 |
|---|---|
| pid-hot-path 改动的版本归属与是否恢复冻结 | 已合入 develop/1.0.x；合入前本地 CI（除未安装的 clang）与 ASan/UBSan 均通过 |
| PID 库内固定功能预设（如 PILimited、PLimitedFeedforward） | 2026-11-29 已定方向：只提供库内预设、使用者不能自定义；预设本身尚未实现 |

## 下游验收（上游已实现，主机结果不代替实机）

| 编号 | 内容 | 完成条件 |
|---|---|---|
| N6 | 条件积分与方向端口：接通母线、矢量或 SVPWM 等最终限幅反馈 | 真实工况下验收饱和后的恢复 |
| N7 | 完整初始化、持续跟踪、运行快照：下游确定保留/重置策略与调用时序 | 验收启停与手动/自动接管 |
| N9 | 下游迁移：KND、lunokhod、cyclotron 仍有 `max_rate_out` 调用或校验，头路径、命名空间、限幅配置均已变化 | 更新下游；vendor 副本重跑 `scripts/downstream_diff.py`，直接引用上游源码的确认所固定的 SHA 已推送、可拉取；下游构建与相关实机验收 |

## 下游接入前的目标环境核对

- 固定 SHA，用 [接入指南](../public/README.md#固定副本与升级) 的干净导出与副本比对。
- 不用 fast-math / finite-math-only（库在编译期拒绝）。
- 手工构建时为 PID 与梯形的实现文件加 `-ffp-contract=off`，PID 实现文件再加 `-fsigned-zeros`（Clang 下源码无法识别 `-fno-signed-zeros`），
  见 [浮点收缩政策](../public/spec/README.md#浮点收缩政策)；CMake 接入自动处理。
- 梯形不支持 FTZ/DAZ：目标板 FPU 须保持非规格化数（Cortex-M 的 FPSCR.FZ = 0），见 [梯形浮点前提](../public/spec/trapezoid.md#内部浮点数值机制)。
- 板上周期、栈和代码体积须在目标平台实测；本库只有静态画像。

## 已知未处理

- Ramp、Deadzone、梯形规划仍逐拍重复检查配置、先演算后重算（LPF、SmoothPlanner 已改）。
- PID 端口跨版本保护、缩放端口归属、目标滤波归属、不含零的通用限幅区间：均等真实需求触发后再设计。
- 有意保留的差异：Deadzone 无运行状态，不需要 dt/reset/set_state；梯形 core 是无状态轨迹构造与求值，不等同在线 Solver；
  LPF 零时间常数直通、Ramp 零速率冻结各有领域含义。
