# AGENTS.md — AI 在这个仓库里的工作规则

> 每次对话自动加载，保持一屏。名字里的 S 不是笔误：pi / Claude Code 只自动加载 `AGENTS.md`（或 `CLAUDE.md`）。

## 1. 铁律

- **源码由人写，测试由 AI 写。** pid/ · signal/ · planning/ · common/ 下的 C++ 文件及 `version.hpp` 只有用户明确指示才能改；
  `tests/` · `oracle/` · `docs/` · `scripts/` · `.github/` · CMake 与 README 由 AI 维护；`docs/user/` 是用户笔记，改动需用户审阅。
- **不许猜。** 不确定就说不确定。
- **不许静默吞错。** 要么返回错误码，要么响亮失败（NaN / 断言 / 崩溃），不许悄悄回退成默认值。
- **改代码同一次改动里同步文档**：改行为 → 改 `docs/public/spec/` 对应契约。
- **已冻结的 API 只增不改**（见 README「版本与兼容」）；破坏性改动要用户明确点头并进 major。

## 2. oracle 规则（写测试时必须守）

期望值不许自己拍，按顺序外借：① 真值 ② 第三方库 ③ 论文例题 ④ 参考实现 → ⑤ 换性质（不变性 / 守恒 / 边界）→ ⑥ 上报。

- 期望值和测试输入都不得由被测对象产生；容差必须推导（实测累积误差 × 安全系数）。
- 每条测试都要过"**改坏一行 → 必须变红**"。
- 本项目 oracle 是 `oracle/refctl.py`（按契约独立重写，不读不调 C++ 源码），可信度靠 `scipy.signal.lfilter` 与
  `fractions.Fraction` 外借校验，见 `oracle/README.md`。测试只读已提交的 `tests/golden/*.csv`；改 oracle 后跑
  `python3 oracle/gen_golden.py` 与 `python3 oracle/validate_oracle.py`。
- 禁止在测试里手写期望数值（不可再分解的解析值除外，需注明推导）、用被测输出反推容差、拿同源实现当 oracle。

## 3. 文档

- 接手先读 `docs/shared/OPEN_GAPS.md`，再读任务相关的 `docs/public/spec/`；文档清单在 README「文档」一节。
- 文档要少：能追加到现有文件就不新建；同一事实只写一处，别处链接；不写行号，只写符号名与函数名。
- `docs/agent/` 是 Git 忽略的临时施工区，施工单不是执行授权。改完文档跑 `python3 scripts/check_docs.py`。

## 4. 命名与格式

- 类型 `PascalCase`；函数/变量 `snake_case`，新增算法变量按"角色 + 修饰词"（如 `span_initial_brake`）；类成员与 PID 配置字段尾下划线 `foo_`；既有兼容字段保持原名。
- 函数声明、定义和调用的 `(` 后不能立即换行；有参数时首行至少放一个完整参数，无参数写 `()`。
- `if` 分支只有一条短 `return` 时写成 `if (condition) { return value; }`；长条件可换行，`{ return value; }` 与闭合 `)` 同行。

## 5. 提交

- commit 由用户主导，AI 默认不 commit；消息用中文。任何 git 操作前先 `git status`；文件移动用 `git mv`。
- push 前跑 `python3 scripts/ci_local.py`（完整约 7 分钟；需本机有 g++、clang++ 与 arm-none-eabi-g++）。
- topic 分支用 `feature/`、`fix/`、`refactor/`、`docs/` 等前缀，不用 `codex/`；保留分支，只有用户明确要求才删。
- "收尾 topic"＝提交已验收改动并 merge 回对应 develop 分支，保留 topic 分支；push 仍需用户指示。

## 6. 错误账本（每行对应一次真实犯过的错，只增不改）

| 日期 | 犯的错 | 规则 |
|---|---|---|
| 2026-09-17 | 会话 cwd 已被改名，命令全部失败才发现仓库搬家 | 接手先 `cd <绝对路径> && git rev-parse --show-toplevel` |
| 2026-09-17 | 文档里写了不存在的路径 | 写路径前先 `ls` 确认，别凭记忆 |
| 2026-10-04 | 把"收尾 topic"理解为删除分支 | 删除分支必须用户明确要求 |
| 2026-10-09 | 回填草稿保留旧时间戳，增量构建跳过重编译 | 回填源码不保留旧 mtime；正式验收用干净构建 |
