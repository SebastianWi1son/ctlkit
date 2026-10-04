---
class: fact
generated: false
---
# ctlkit

> 个人上游基础算法库：**嵌入式实时控制原语**（控制 + 滤波）。
> 诚实定位：一组小而确定的离散时间控制组件（见下表）。**不是**控制框架，也不提供调度、参数管理或通信。

下游项目（`cyclotron/foc`、`lunokhod/actuator/wheel`）的 PID / LPF / Ramp 等组件以本库为**唯一事实源**，
从本库同步代码；此前分散在多个仓库的改动、注释、决策在此统一沉淀。

---

## 为什么叫 ctlkit

- 这类组件的领域术语是「**控制算法 / 控制器原语**」——Arm CMSIS-DSP 把 PID 归在 *Controller Functions*
  分类下，MathWorks 称 *Control System Toolbox*；单说 "algorithm" 属于描述层级不对。
- **不用 `algorithm` 做名字**：范围太泛（排序/加密/寻路都叫 algorithm），且与 C++ 标准头 `<algorithm>`
  撞名——`algorithm/pid.hpp`、`namespace algorithm` 都会造成阅读与检索歧义。
- `ctl` 是 control 的通用缩写（Unix/嵌入式语境成熟），`kit` 表明是**组件集合**而非框架；
  代码命名空间以 `ctl` 为库根，模块作用域与包含路径见 [契约索引](docs/spec/README.md)。
- 排除项：`libctl`（已有同名 Scheme 科学计算库）、`ControlKit`（已有 JS GUI 库）。

## 组件

| 组件 | 头文件 | 说明 | 行为契约 |
|---|---|---|---|
| `PID` | `<pid/pid.hpp>`（类型：`<pid/pid_types.hpp>`） | 微分先行 + 梯形积分 + 积分分离 + D 项 LPF + 输出斜坡 + dt 守卫；观测出口 + 每拍端口 | [docs/spec/pid.md](docs/spec/pid.md) |
| `LPF` | `<signal/lpf.hpp>` | 一阶低通 `α = dt/(Tf+dt)`；Tf=0 直通 | [docs/spec/lpf.md](docs/spec/lpf.md) |
| `Ramp` | `<signal/ramp.hpp>` | 斜率限幅（每帧 clamp 到 `prev ± max_rate·dt`） | [docs/spec/ramp.md](docs/spec/ramp.md) |
| `SmoothPlanner` | `<planning/smooth_planner.hpp>` | 二阶轨迹规划 = Ramp + 两级 LPF | [docs/spec/smooth_planner.md](docs/spec/smooth_planner.md) |
| `Deadzone` | `<signal/deadzone.hpp>` | 抛物线软死区 / 硬死区；`range<=0` 直通 | [docs/spec/deadzone.md](docs/spec/deadzone.md) |

**待纳入候选**（尚未收编，见 [docs/roadmap.md](docs/roadmap.md)）：
Notch / 二阶滤波、观测器与状态估计（M4 预研）。

按职责分组的名字及兼容关系见 [命名空间与模块布局](docs/spec/README.md#命名空间与模块布局)；
最小示例直接使用模块类型；旧包含路径和根作用域类型须迁移。

## 目录结构

```
ctlkit/
├── pid/                  # inc/pid/ + src/ + 模块构建
├── signal/               # inc/signal/ + src/ + 模块构建
├── planning/             # inc/planning/ + src/ + 模块构建
├── version.hpp           # 版本唯一来源
├── examples/             # 最小示例（也可当文档看）
├── tests/                # 主机端单测 + golden/（oracle 生成的黄金向量）
├── oracle/               # 唯一可信 oracle（期望值来源，见 oracle/README.md）
├── scripts/              # 文档门禁与本 CI 脚本
├── CMakeLists.txt        # 主机端构建（静态库 + 测试 + 示例）
└── docs/
    ├── spec/             # 现状契约（唯一事实源，不许过期）
    ├── design/           # 设计稿（前瞻，允许过期）
    ├── research/         # 调研与归档（为什么这么设计；含第三方只读快照）
    └── roadmap.md        # 路线图 M0~M4 + 工时估算 + 决策点
```

## 测试与 oracle

**唯一可信 oracle** = [`oracle/refctl.py`](oracle/README.md)：按 `docs/spec/` 独立重写的参考实现
（不读不调 C++ 源码），已用**外借尺子**交叉验证：`scipy.signal.lfilter`（线性部分）、
`fractions.Fraction` 精确有理数（含钳位等非线性路径）、解析闭式解。规则见 [AGENTS.md](AGENTS.md) §2。

```
python3 oracle/validate_oracle.py    # 先验 oracle（全绿才可信）
python3 oracle/gen_golden.py         # 重新生成 tests/golden/*.csv（改 oracle 后必须重跑）
```

- `tests/` 的期望值**只**来自 `tests/golden/*.csv`（已提交，CI 无需 Python）；
  容差 `tol = 8·dev + 1e-6·scale` 逐用例记录在 CSV 头部，可审计。
- 判别力已实测：改坏实现一行 → 黄金回归变红（记录见 [oracle/README.md](oracle/README.md) §6）。

```bash
cmake -S . -B build && cmake --build build
ctest --test-dir build --output-on-failure
./build/examples/pid_basic
```

## 下游消费方式

**整目录 vendor + 转发头**（已在 cyclotron/foc 与 lunokhod/actuator/wheel 落地）：

```bash
mkdir -p <下游>/third_party/ctlkit && cp -r pid signal planning version.hpp CMakeLists.txt <下游>/third_party/ctlkit/   # 1 逐字拷
python3 scripts/downstream_diff.py <下游>                                        # 5 校验（含转发头合规）
```

2. 在 vendor 目录写 `VERSION`：版本 + 上游 sha + 拷贝日期 + 校验命令（未发布就记分支 + sha，别写成版本号）。
3. 下游旧位置的头文件改成**转发头**：带标记行 `// ctlkit-forwarder`，内容为包含新模块头 + `using` 别名（如 using ctl::pid::PID）。
   下游原有的类名与命名空间（含历史遗留的全局名）都保留 → **调用点零改动**。
4. 接构建：使用 CMake 时 add_subdirectory 后链接所需模块目标；手工构建时加入所需模块的 inc 路径及其 src 文件，依赖关系见契约索引。版本头另加入 ctlkit 根路径。

- 演练记录（上游 sha / 下游基线 sha / 三条验收结论）见 [docs/migration_WORK.md](docs/migration_WORK.md) §4。
- 纪律：下游**只改调用点**，库文件一律从上游拷；升级上游 = 重拷 vendor 目录，diff 脚本守门。
- 迁移必读的两条：① 配置字段由平铺变分组（`cfg.gains_.kp_` / `cfg.limits_.limit_out_`），
  推荐具名链式 `ctl::pid::Config{}.kp(1.0f).limit_out(1e6f)`；② `calc` 带 `nodiscard` ——
  下游若有只驱动不断言的裸调用，`-Werror` 下会直接报错，补断言或显式接住返回值。

## 约束与兼容

- C++17；纯 `float`；无 STL / 无堆 / 无异常；可作为 ISR 内调用（每组件 O(1)、无阻塞）。
- `v0.0.x` 阶段算法行为与 `cyclotron/foc` 快照**逐字一致**（只做了命名空间与目录的库化）；
  行为兼容承诺自 M0（黄金向量回归建立）起生效。

## 文档体系（三层，各司其职）

| 目录 | 回答的问题 | 是否允许过期 |
|---|---|---|
| `docs/spec/` | 现在**是什么行为**（契约） | ❌ 不许过期，改行为必须同步改 |
| `docs/design/` | 打算**怎么改**（设计稿） | ✅ 允许，实现后沉淀进 spec |
| `docs/research/` | **为什么**这么设计（调研/对比/归档） | ✅ 允许，作为历史记录 |
| `docs/roadmap.md` | 接下来做什么、多久 | ✅ 滚动更新 |
| `docs/TODO.md` | 有证据的开放问题、验收条件与阻塞 | ✅ 滚动更新 |

文档的类与位置、命名、机器门禁的规矩见 [docs/README.md](docs/README.md) 与 [AGENTS.md](AGENTS.md)；
改完任何文档跑 `python3 scripts/check_docs.py`。
接手先按 [阅读路由](docs/README.md) 阅读 [开放问题](docs/TODO.md) 与任务相关契约；旧施工单和历史调研按需查阅。

## 版本与许可

- 版本见 [CHANGELOG.md](CHANGELOG.md)；当前开发版本 **`v1.0.0`**（模块目录与实际命名空间迁移，尚未发布）。版本的**唯一事实源**是 `version.hpp`（`CMakeLists.txt` 从它解析；下游拷贝后靠它自证版本）。
- 许可：**MIT**（见 [LICENSE](LICENSE)）。
- 源码归档快照（第三方 `Liu-Curiousity/pid` 与历史 `cyclotron_foc` 副本）**不随仓库分发**：
  本地保留在 `docs/research/reference/`（已 gitignore）；第三方部分无 LICENSE，不可再分发。

## 兼容政策（v0.1.0 起）

```
patch（0.1.x）：只修 bug，行为修复也走 patch；不新增/不改 API
minor（0.x）  ：只增不改 —— 加字段（默认值 = 旧行为）、加组件、加重载、加端口字段
major（1.0 起）：才允许破坏 —— 改字段名/语义、改签名、删接口
```

- 1.0.0 经用户指定迁移目录和实际命名空间；新模块映射见契约索引。迁移后继续冻结 calc 签名、PID 配置/端口/状态的既有字段、五个组件公开接口与模块公开头布局。
- 行为兼容由 `tests/golden/` 的黄金向量看守（条数以该目录为准）：任何“默认关闭 = 旧行为”的改动必须证明黄金全绿。
