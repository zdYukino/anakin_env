# anakin_env

Anakin 的原生 C++ 执行控制模块，作为独立的 ROS 2 Humble 包构建。它通过 `anakin_sdk` 定义的接口与 `anakin_mc` 交换状态、控制目标和推理状态。

## 构建

先安装 [anakin_sdk.revision](anakin_sdk.revision) 中锁定的 SDK 版本，再指定其安装前缀进行构建：

```sh
ANAKIN_SDK_PREFIX=/path/to/sdk/install/anakin_sdk ./build.sh
```

使用原生 CMake，构建需要 ROS 2 Humble、Unitree SDK2、yaml-cpp、SDL2、X11；无需 colcon workspace。SDK 默认来自相邻 `../anakin_sdk/install/anakin_sdk`，并检查版本锁。产物只进入本仓 `build/anakin_env/`、`install/anakin_env/`、`log/`。`./build.sh --test` 会运行现有离线测试；`--jobs N` 指定并行数。

## 运行

```sh
./em_run.sh                         # 默认 real：只启动原生 Env
./em_run.sh --real --input remote   # 实机；先配置明确的机器人网卡
./em_run.sh --sim --input auto  # 显式仿真；MC、Anakin Sim 分别启动
./em_run.sh --sim --real-checks # 保留旧参数，与默认仿真规则相同
```

完整操作步骤、端点、配置覆盖、网页控制、状态/输出表和用户验收边界见[独立运行说明](docs/standalone-operation.md)。旧 `--loopback-sim` 已移除并明确拒绝。正常入口不启动 MC、模拟器或测试夹具，不自动 reset；MC/Env 持续等待所需的新数据。

启动脚本使用本仓库的独立安装目录。可通过 `ANAKIN_PREFIX` 指定安装目录，通过 `ANAKIN_SDK_PREFIX` 指定 SDK。启动前检查选定 ELF、本地包标记、安装 YAML 和 SDK 构建记录；配置与该 ELF 的前缀一致。默认 ROS 域为仿真 177、实机 87，仅在本机发现节点。仿真 SDK 使用 `lo` / domain 41，实机使用配置中的显式网卡 / domain 0。脚本直接运行 C++ 二进制文件；ROS 日志默认进入本仓 `log/ros/`。

仿真默认从安装的 `real.yaml` 加载状态机、守卫和时序，从 `sim.yaml` 加载传输。可用 `--real-checks --real-config PATH` 指定另一份 real 规则。独立仿真需为 Env 与 Anakin Sim 设置同一私有 `ANAKIN_SIM_AUTH_SOCKET` 路径。缺少模拟服务时仍可接收反馈，但不能接管。模拟模式不访问真机权限服务。

[AnakinC](https://github.com/zdYukino/AnakinC) 父仓默认运行 Sim、Env 和只读 UI，可在网页启动 MC 并查看日志。父仓的 `--full` 选项联启 MC，`--web-control` 显式开放仿真网页控制。本仓单独入口仍默认 real。可用 `ROS_PREFIX`、`UNITREE_SDK2_PREFIX` 指定依赖安装前缀。

## 架构

Env 使用一个 YAML 状态引擎、共用输入映射和共同 SDK PD 编码路径；sim/real 复用状态切换与守卫，通过后端区分权限服务和传输。MC 独立计算原模型/过渡的最终参考，Env 在当前事务、目标新鲜度、输出和权限检查后写入 SDK。SDK 发布成功不代表执行器已执行命令。

```mermaid
flowchart LR
    Launch[em_run.sh 默认 real / 显式 sim] --> Native[原生 Env]
    Inputs[网页 / SDL / Unitree 自动仲裁] --> Native
    Config[选定安装内 YAML] --> Native
    Native <-->|ROS 状态 / 事务 / 目标| MC[独立 MC]
    Native <-->|HG LowState / LowCmd| Backend[Anakin Sim 或 G1]
```

代码依据：[入口](em_run.sh)、[配置/状态机](src/state_machine.cpp)、[生产控制器](src/runtime.cpp)、[原生节点](src/native_node.cpp)、[传输](src/transport.cpp)、[异步实机权限](src/authority.cpp)、[安装规则](CMakeLists.txt)。显式无 SDK 的 ROS 夹具保留在 [integration_run.sh](scripts/integration_run.sh) 的测试路由中。

[原生检查点](docs/native-checkpoint.md)与[后续审查记录](docs/review-fixes-20261027.md)保留历史证据。当前软件检查不代替用户实际仿真或硬件验收，尚未声称策略稳定性、物理停止或设备接管已通过硬件测试。

离线 ROS 回归使用 `python3 tests/offline_regression.py <场景> --workspace <工作区>`。场景可选 `launcher`（子进程清理）、`protocol`（协议故障）或 `restart`（保留 MC 并重启环境）。工作区应包含 install 下的三个包，父目录包含 anakin_env 和 anakin_mc。
