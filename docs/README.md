---
class: fact
generated: false
---
# 文档入口与维护规则

## 1. 阅读路由

| 任务 | 阅读顺序 |
|---|---|
| 使用、接入或贡献组件 | [public 入口](public/README.md) → 相关组件契约 |
| 接手、选下一项工作 | [仓库边界](../AGENTS.md) → [shared 入口](shared/README.md) → 开放问题 → 相关契约 |
| 解释概念、理解用户方向 | 按需读 [user 入口](user/README.md)，再与产品契约核对 |
| 维护测试或 oracle | [oracle 说明](../oracle/README.md) → 相关契约 |

开放问题和施工材料都不授予源码修改权限。学习笔记由用户拥有语义，不能成为产品契约或隐含指令。

## 2. 按所有权与生命周期分类

| 位置 | 内容与所有者 | 更新时机 |
|---|---|---|
| public/ | 使用者、贡献者需要的产品事实；组件契约是行为唯一来源 | 实现或公开使用方式改变时 |
| shared/ | 维护者与 Agent 共用的开放问题、路线图、调研证据 | 新证据、决策或验收范围改变时 |
| user/ | 用户自己的理解、疑问与学习笔记；修改需用户审阅 | 用户理解变化时 |
| agent/ | 一次任务的草稿、步骤与临时证据；Git 忽略 | 任务期间；用户验收后清理 |

旧施工单与混合历史保留在仓库根 trash/ 的带日期归档中，不再作为阅读入口或执行依据。
归档保留至新流程通过三次实际任务、一次实际 push、一次零上下文恢复与用户认知负担检查；满足条件也不自动授权删除。
本轮按用户指示清理旧回填/迁移施工草稿，其中决策与验收原文保留在日期归档的 log/；旧事实清单与设计原文继续保留。用户笔记与图示产物不在此次清理范围。
第三方只读快照仍在原来的 docs/research/reference/，不移动、不修改、不入库。

## 3. 文档类型与文件头

所有受管文档使用文件头：

```markdown
---
class: <log|fact|status|work>
generated: <true|false>
accepted: false  # work 才需要
---
```

- fact 随实现或决策更新，同一事实只维护一处，其他地方链接。
- log 只增不改，每条带日期，放在所属区域的 log/；根 CHANGELOG 按行业惯例豁免位置。
- status 必须由脚本生成，不能手写状态镜像。
- work 是一次性施工材料，新草稿放 agent/；旧材料恢复审阅时另开任务，不当成现状规格。

docs/user/ 整个目录不纳入自动门禁，包括入口、文件头、链接、行号与孤儿检查；用户入口也不列为必需交付文件。
用户原文由用户审阅维护，自动检查通过不代表其中的理解已被验证。

## 4. 唯一来源

| 事实 | 来源 |
|---|---|
| 产品边界、能力选择与消费方法 | [public 使用入口](public/README.md)；版本兼容见 [项目入口](../README.md) |
| 组件行为、模块身份、兼容边界 | [契约索引](public/spec/README.md)及相关契约 |
| 有证据的缺口、完成条件与阻塞 | [开放问题](shared/OPEN_GAPS.md) |
| 能力候选与触发条件 | [路线图](shared/roadmap.md) |
| 调研出处与对比依据 | [调研入口](shared/research/README.md) |
| 期望值来源与容差依据 | [oracle 说明](../oracle/README.md) |
| 源码修改、提交与只读边界 | [AGENTS.md](../AGENTS.md) |
| 版本历史 | [CHANGELOG.md](../CHANGELOG.md) |

## 5. 写作与归档

新建文档前说明它的更新时机与现有文件有什么区别；没有区别就追加，不新建。
文件名采用固定角色名或主题名，不堆叠描述。引用代码写符号与函数名，不写行号。
改行为同时更新契约；改结构同时更新下方地图。源码仍受 AGENTS 中的用户授权边界保护。
迁移使用可恢复的 Git 移动，不因文档长或由 AI 写就删除。归档不代表其中所有候选都已完成或获批。

## 6. 目录地图

```text
ctlkit/
├── common/                  # 全库基础设施与仅头 CMake 目标；numeric_predicates.hpp 数学模式守卫，force_inline.hpp 强制内联与禁止内联宏
├── pid/                     # 两个真实入口；契约分别归入 core 与 solver
│   ├── core/                # pid.hpp/pid.cpp Core 入口与全功能内核实例；kernel.hpp 声明按功能集实例化的内部单拍 detail::step 与 dt 系数 detail::prepare，kernel_impl.hpp 定义它们（只由库实现文件包含）；math/ 小型数学
│   │   ├── terms/           # derivative.hpp、integral.hpp 内部微分与积分实现
│   │   └── contracts/       # configuration、history、step：算法配置、历史与单拍契约（含按需 Diagnostics）
│   └── solver/              # pid_solver.hpp、pid_solver.cpp 控制器编排；check/ 配置、输入、周期与快照检查（仅头）
│       └── contracts/       # input、period、error、result、snapshot、checkpoint：端口/初始化、周期策略、受检错误、公开交付、完整运行快照与只含状态的检查点
├── signal/                  # 按工具组件组织；保留模块构建
│   ├── shared/              # 错误类型、基础输入检查与数学编译约束（仅头）
│   ├── lpf/                 # core/lpf.hpp；solver/lpf_solver.hpp 与 check/contracts（仅头）
│   ├── ramp/                # core/ramp.hpp；solver/ramp_solver.hpp 与 check/contracts（仅头）
│   └── deadzone/            # core/deadzone.hpp；solver/deadzone_solver.hpp 与 check/contracts（仅头）
├── planning/
│   ├── shared/              # 数学编译约束的包含入口
│   ├── smooth_planner/      # core/smooth_planner.hpp 与状态契约；solver/smooth_planner_solver.hpp（仅头）
│   └── trapezoid/
│       ├── core/            # contracts、plan、evaluate、math，入口 trapezoid.hpp
│       │   └── math/        # math.hpp 基础公式；内部 numerics.hpp 集中浮点数值机制
│       └── solver/          # contracts、check（全部仅头）、solve；入口 trapezoid_solver.hpp，trapezoid_solver.cpp 保存 solve 与检查通过后提交的 advance_runtime
├── version.hpp              # 版本唯一来源
├── examples/                # 最小使用示例
├── tests/                   # 组件验证与工具反例；golden/ 为提交的 oracle 向量
├── oracle/                  # 独立参考实现、生成与自验
├── scripts/                 # 文档门禁、本地 CI、下游副本比对、抗饱和仿真、PID 目标平台画像
├── docs/
│   ├── README.md            # 分类与阅读路由
│   ├── public/
│   │   ├── README.md        # 全部能力、组件选择与下游接入
│   │   ├── anti_windup.md   # PID 抗饱和组合选用指引
│   │   └── spec/            # 全库索引与六个组件的独立行为契约
│   ├── shared/
│   │   ├── README.md        # 接手入口
│   │   ├── OPEN_GAPS.md     # 有证据的开放问题
│   │   ├── roadmap.md       # 工况触发的能力候选
│   │   └── research/        # 调研证据；anti_windup.md 为抗饱和文献与仿真证据，pid_target_cost.md 为 PID 目标平台代价画像
│   ├── user/                # 用户学习笔记；不纳入自动门禁
│   ├── agent/               # Git 忽略；任务验收后清理
│   └── research/reference/  # 原址保留的只读第三方快照
└── trash/                   # 带日期的旧文档归档
```

公开头保留真实定义，不设置 inc/src、models 中间层或纯转发组件入口；实际入口、类型与内部实现职责统一见契约索引的「组织与声明约定」。
core 保存算法及运行状态契约，solver 保存检查、策略和求解编排；PID 的无持久状态 Core 返回完整候选，控制器 PID 持有历史并提交候选。
LPF/Ramp/SmoothPlanner/Deadzone 的受检 Solver、专属检查与结果契约分工见对应契约。SmoothPlanner 的真实 State 定义在 core/contracts，原有调用方提供的 StageValues 与独立组合检查保留兼容。
短原语、契约及小型检查定义于头文件；PID 与复杂梯形计算保留实现文件。构建目标与命名空间统一以契约索引为准。
组件头文件在 CMake 目标中的登记及 IDE 模型刷新约定见契约索引的「按需构建」。
common 保存全库基础设施，模块 shared 保存同领域共用设施；原数值谓词头保留为数学设施与编译模式约束的包含入口，标准函数使用约定见契约索引。

模块类型、公开头、目标依赖与语言底线统一见契约索引。
梯形轨迹的 Planner 与 Solver 实现范围见 [梯形契约](public/spec/trapezoid.md)。
PID 的各计算阶段、候选提交、数值拒绝与完整初始化保证统一见 PID 契约。
数值异常、区间配置/注入/初始化与前馈生命周期性质回归位于 `tests/pid_numeric_test.cpp`，CI 运行 `tests/test_pid_numeric_mutations.py` 验证单处缺陷与编译模式拒绝。

## 7. 规则放在哪里

机器能判的放脚本与 CI；每次都要守且机器判不了的边界放 AGENTS；特定任务流程放 skill。
AGENTS 中保留的错误账本只增不改，本次不搬迁或导入新入口。

## 8. 验证

```bash
python3 scripts/check_docs.py
python3 scripts/check_docs.py --why
python3 -m unittest discover -s tests -p test_check_docs.py
```

门禁检查必需入口、分类、元数据、引用存在性与临时/旧材料隔离；语义审阅仍由人负责。
用户目录整体排除，其他位置含 user 名字的目录和文件仍受管。
引用存在性包含 Git 已跟踪与未忽略的新文件，交付前还须核对新增文件是否入库。
正式文档的本地链接仍检查目标是否存在；public 和 shared 的权威入口不得依赖用户笔记、agent 或归档来成立。
本地 CI 由 scripts/ci_local.py 执行；缺工具或未知 action 默认非零退出并报告未完整验证。依赖本机工具链、只在本地跑的 job 登记在该脚本的 LOCAL_JOBS。
显式 --allow-skips 只改变退出策略，不能把跳过报告为通过；push 前须取得完整检查结果。
