---
class: fact
generated: false
---
# ctlkit

C++17 嵌入式控制组件库，提供 PID、滤波、信号整形与轨迹规划。算法使用 `float`，无堆分配与异常；调度、参数管理、通信和执行器驱动由下游负责。

**从 [使用与接入指南](docs/public/README.md) 开始**：查看全部组件能力、PID 可选能力、受检入口、CMake 接入及最小调用示例。精确行为、配置范围和错误语义见 [契约索引](docs/public/spec/README.md)。

## 当前版本

当前开发版本为 **v1.0.0，尚未正式发布**；版本数字的唯一来源是 [version.hpp](version.hpp)。维护阶段及内部冻结约定见 [开放问题](docs/shared/OPEN_GAPS.md)。下游试用固定已提交的 SHA，记录来源后再接入，不把开发版本号当成已发布标签。

## 本地构建与验证

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/examples/pid_basic
```

上述命令构建主机测试与示例。下游按组件裁剪、vendor 同步及目标环境验收见 [接入指南](docs/public/README.md#接入构建)。主机测试通过不代表某块 MCU 的周期、栈或代码体积已验收。

## 版本与兼容

自 v0.1.0 起冻结已发布 API；版本遵循以下兼容政策：

| 版本变化 | 范围 |
|---|---|
| patch | 兼容性修复，不新增或破坏公开接口 |
| minor | 兼容性新增，既有字段和行为保持 |
| major | 经用户批准的不兼容接口变更 |

未发布的 1.0.0 统一包含目录/命名空间迁移、C++17 语言底线及 PID 限幅配置迁移；旧调用方需更新头路径、类型、配置和构建输入，并重新编译。详细 [入口映射](docs/public/spec/README.md#命名空间与模块布局)及 [PID 迁移规则](docs/public/spec/pid.md#限幅区间与迁移)由契约维护。

下一 major 以最后正式发布版本为基准，每次只增加 1；同一未发布开发线不按 topic 数量重复增加 major。已发布版本和标签保持不变。项目不承诺私有对象布局或跨版本二进制兼容。

开发分支使用用途/版本线/主题，开发线为 develop/版本线，main 保留；topic 收尾后保留分支。历史版本记录见 [CHANGELOG.md](CHANGELOG.md)，其中未发布草稿及后续更正不构成正式发布。

## 贡献与维护

贡献前阅读 [仓库规则](AGENTS.md)。独立数值依据和变异验证见 [oracle 说明](oracle/README.md)，正式提交前的完整本地验收由 [本地 CI](scripts/ci_local.py) 执行：

```bash
python3 scripts/ci_local.py
```

文档按读者分区：[public](docs/public/README.md) 服务使用者，[shared](docs/shared/README.md) 服务维护与验收；目录和文档规则见 [文档路由](docs/README.md)。

## 许可

[MIT](LICENSE)。本地第三方源码归档不随项目分发，范围见文档目录地图。
