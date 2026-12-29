# Unitree 平台接口

`robot_unitree` 是一个 ROS 工作区包，用于构建、安装和发现 Unitree 平台功能。
原生设备通信使用 SDK2 DDS/RPC；包内客户端不要求启动 ROS 节点。
它不依赖 WBC、策略或参考生成模块。

## 模块边界

每个型号目录包含本机型的 `CMakeLists.txt`、头文件、进程入口和测试。
机型只注册需要的协议和服务。相同关节数不能替代机型识别。

| 位置 | 职责 |
| --- | --- |
| [models/g1](models/g1/) | G1 29 关节 I/O 和既有 G1 IPC |
| [transport](transport/) | SDK 构建接入、HG 原生协议、CRC、代理和子进程运行循环 |
| [services](services/) | 运动模式释放，按机型声明的 TTS 驱动 |
| [vendor/unitree_sdk2](vendor/unitree_sdk2/) | 外部 SDK 的来源、二进制校验值和许可声明 |

运动模式释放使用 SDK 的 `b2::MotionSwitcherClient`。接入新型号时核对服务名、
API 版本和参数协议。只有已实现并通过硬件验证的设备才应连接真机。

`src/hardware/unitree_hg` 保持独立，继续提供原有 `unitree_hg/msg/*` ROS 类型。
它与 SDK 原生 `unitree_hg::msg::dds_` HG 协议类型属于不同接口，不更改类型名
或录制兼容性。相机 UVC 采集与 SV1 初始化仍由 `robot_camera` 管理。

## 客户端与进程

消费者使用 `find_package(robot_unitree REQUIRED)`，根据导出的 CMake 目标选择依赖。
`robot_unitree::models` 提供生成的 `<robot_unitree/models.hpp>`。`robot_unitree::models` 数组
列出本次构建的机型、IPC 协议和语音能力，`find_model(name)` 对未安装的机型返回空指针。

- `robot_unitree::voice` 提供 `<robot_unitree/services/voice.hpp>` 中的异步语音客户端。

- `robot_unitree::g1_proxy` 提供 `<robot_unitree/g1/io_proxy.hpp>` 中的隔离 I/O 客户端。
  状态与命令由平台包定义，WBC 的 RobotIO 只负责字段转换。

上述客户端不链接 Unitree SDK，SDK 的 DDS participant 留在各自子进程，避免
与宿主 ROS participant 冲突。不要把原生设备连接并入 ROS 控制器进程。

| 程序（均安装在 `lib/robot_unitree/`） | 用途 |
| --- | --- |
| `unitree_voice` | 按机型能力注册的 TTS 驱动，由语音服务以 `--stream --config FILE` 启动 |
| `g1_io_sidecar` | G1 LowState/LowCmd；父进程退出或命令流过期时停止发送 |
| `unitree_videohub` | 按需读取网络相机图像，通过 ament 资源索引向 [VideoHub 驱动](../camera/README.md#unitree-videohub-网络前摄)提供程序路径 |
| `unitree_release_motion` | `--interface` 指定网卡，释放高层运动模式；由真机 WBC 启动脚本调用 |

I/O 子进程保持 2 ms 命令发送、10 ms 状态传输、100 ms 命令流看门狗及写入确认。
它只在收到父进程命令后开始发 LowCmd。语音、温度、I/O 继续是独立进程，
温度模块负责告警判定与重复间隔，[统一语音服务](../voice/README.md)负责告警优先级和过期处理。
只有启用语音的 G1 安装额外保留 `g1_voice` 符号链接和 `<robot_unitree/g1/voice.hpp>` 兼容入口。
当前固定 SDK2 版本把音频 RPC 客户端放在 g1 命名空间。[音频传输适配](transport/audio.hpp)封装该接口。只有确认兼容此协议的机型才声明 `VOICE`。其他协议由独立驱动提供，按机型声明 `voice_provider`。

播报沿用机器人当前音量。[驱动参数](services/voice/voice-unitree_voice.yaml.example)保存在
`configs/local/<robot>/voice/voice-unitree_voice.yaml`。运行 `ros2 run robot_unitree unitree_voice --check --config "configs/local/$SIM2REAL_ROBOT/voice/voice-unitree_voice.yaml"`
离线检查配置。改用 `--probe` 可只读查询设备音量。
LowState 订阅在释放 SDK channel 前显式关闭原生 DDS reader，等待回调退出；
该清理也覆盖启动等待超时，避免最后一个引用在回调期间释放导致退出断言。
代理通过 `command_thread_id()` 暴露初始化完成后的 I/O 主线程 ID，供调用方
在第一条电机命令前设置调度；不要在创建 SDK 后台线程前提升整个进程的优先级。
真机 WBC 的实时调度使用发送线程优先级 3、控制线程 2、ROS 回调线程 1，
SDK 后台线程保持普通调度。设置或核验失败会阻止开始发送命令。

## 构建与检查

`./install.sh unitree` 构建平台包及所需公共依赖，`./install.sh full` 还会构建上层消费者。仿真组合使用 `SIM2REAL_WITH_UNITREE=0`
和 `-DSIM2REAL_WITH_UNITREE=OFF`，无需设备 SDK，保留独立的 `unitree_hg` 消息包。
只有构建 HG 温度插件时才需要在 PATH 或 `$CYCLONEDDS_HOME/bin` 中提供 Cyclone DDS 的 `idlc`。

| 选项 | 默认 | 说明 |
| --- | --- | --- |
| `SIM2REAL_UNITREE_MODELS` | `g1` | 选择一个或多个机型，多个用分号分隔 |
| `SIM2REAL_UNITREE_VOICE` | `ON` | 所选机型声明 VOICE 时构建普通语音提示 |
| `SIM2REAL_UNITREE_TEMPERATURE` | `ON` | 为已选机型构建 HG 温度插件，与语音独立 |

完整部署使用第二条命令启用默认服务，需要 `idlc`。第一条仅用于最小构建，关闭温度和语音，无需 `idlc`。切换构建方式时复查 CMake 缓存和实际安装的驱动。准备 SDK 的方法见下文。

```bash
SIM2REAL_UNITREE_MODELS=g1 SIM2REAL_UNITREE_VOICE=OFF SIM2REAL_UNITREE_TEMPERATURE=OFF ./install.sh unitree --tests
SIM2REAL_UNITREE_MODELS=g1 ./install.sh full --tests
```

直接使用 colcon 时，在 `--cmake-args` 后以 `-DSIM2REAL_UNITREE_MODELS=g1` 等方式传入上述选项。
重新安装会清除该包不再提供的机型程序和可选服务。切换机型组合后用相同选项重新构建
WBC、Retarget、Reference 和 Recorder，确保客户端使用匹配的接口。修改构建选项不会重启运行中的进程。

在新工作区可直接使用已核对[库文件清单](vendor/unitree_sdk2/SHA256SUMS)的[官方 SDK2 版本](https://github.com/unitreerobotics/unitree_sdk2/tree/66cc92816dd4af720e35b75f7dbd5be35381b68b)。在仓库根目录运行，保留动态库的符号链接。已有目录时跳过解压，只做校验。

```bash
export UNITREE_SDK_ROOT="$PWD/out/deps/unitree_sdk2"
(
  set -eo pipefail
  rev=66cc92816dd4af720e35b75f7dbd5be35381b68b
  mkdir -p out/deps
  if [[ ! -e "$UNITREE_SDK_ROOT" ]]; then
    stage=$(mktemp -d "$PWD/out/deps/sdk.XXXXXXXX")
    curl -fLsS "https://codeload.github.com/unitreerobotics/unitree_sdk2/tar.gz/$rev" -o "$stage/sdk.tar.gz"
    tar -xzf "$stage/sdk.tar.gz" -C "$stage"
    sums="$PWD/src/hardware/unitree/vendor/unitree_sdk2/SHA256SUMS"
    (cd "$stage/unitree_sdk2-$rev" && sha256sum -c "$sums")
    mv -T "$stage/unitree_sdk2-$rev" "$UNITREE_SDK_ROOT"
  fi
  grep "/$(uname -m)/" src/hardware/unitree/vendor/unitree_sdk2/SHA256SUMS | (cd "$UNITREE_SDK_ROOT" && sha256sum -c -)
)
```

也可从 [Unitree 开发者中心](https://support.unitree.com/home/zh/developer) 获取 Unitree SDK2
的 C++ 开发包，完整解压至工作区 `out/deps/unitree_sdk2/`。无需全局安装。
直接使用已有目录时，设置环境变量 `UNITREE_SDK_ROOT` 为该目录的绝对路径，
或在 colcon 的 `--cmake-args` 后追加 `-DUNITREE_SDK_ROOT=/absolute/path`。
环境变量优先。更换路径后可附加 `--cmake-clean-cache` 重新配置。

目录根应包含 `CMakeLists.txt`、`cmake/`、`include/unitree/`、
`lib/<arch>/libunitree_sdk2.a`、`thirdparty/CMakeLists.txt`、`thirdparty/include/`
和 `thirdparty/lib/<arch>/` 中的 `libddsc.so`、`libddscxx.so` 及各自的 `.so.0` 链接。
`<arch>` 为 `aarch64` 或 `x86_64`。在工作区根目录按[来源记录](vendor/unitree_sdk2/SOURCE.md)
核对本机架构的静态库及 DDS 运行库。

```bash
sdk="${UNITREE_SDK_ROOT:-$PWD/out/deps/unitree_sdk2}"
grep "/$(uname -m)/" src/hardware/unitree/vendor/unitree_sdk2/SHA256SUMS | (cd "$sdk" && sha256sum -c -)
```

在已初始化的工作区中可单独构建本包并启用测试。

```bash
source .env
.venv/bin/colcon build --base-paths src --packages-up-to robot_unitree --cmake-args -DBUILD_TESTING=ON
.venv/bin/colcon test --base-paths src --packages-select robot_unitree
.venv/bin/colcon test-result --verbose
```

本包仅为原生子进程安装本机 DDS 运行库及许可、来源和校验记录。
ROS 侧客户端无需链接 SDK。
语音驱动测试离线核对配置。温度测试使用独立 loopback DDS 域并校验固定 CRC。
`g1_io_lifecycle_test` 使用独立 loopback DDS 域，覆盖缺输入清理、状态过期及
持续收包时的 100 次订阅创建和销毁，不发送电机命令。
WBC 的 `wbc_g1_proxy` 测试覆盖转换、子进程隔离、发送节奏和过期拒绝。

[HG 温度插件](services/temperature/) 安装为 `lib/librobot_temperature_driver_unitree_hg.so`，由[统一温度服务](../temperature/README.md)加载。它只读订阅 LowState，校验 CRC、量程与 tick，按已选 机型 的 `motor_ids` 取两路温度。物理编号可跳号，测点 ID 为 `motor_<物理编号>`，分组 `joint_motor`。配置见[温度指南](../../../docs/skills/sim2real/references/temperature.md)。
构建不会替换已运行进程。真机启动和服务操作遵循[运行约定](../../../docs/operations.md)。

## 身体布局 sidecar

G1 使用 `g1_io_sidecar` 和配套 IPC。控制器、代理和子进程需配套构建。

## 增加机型

下列步骤适用于使用 Unitree SDK2 的机型。其他厂商可以单独提供[机型包和 RobotIO 驱动](../../core/description/README.md)。


1. 在 [robot_description 的内置描述](../../core/description/profiles/) 中定义身体关节、顺序、
   电机编号和装配能力。先用独立的硬件资料核对映射。
2. 在 `models/<id>/` 中实现对应的 I/O、布局和测试。兼容 HG 时可以复用 [transport](transport/) 下的协议实现。每台设备只允许一个命令发布者。
3. 在机型目录中用 `unitree_sidecar(<id> hg LIBRARIES robot_common::core robot_description::body)`
   注册程序。只有确认 TTS 兼容时才传 `VOICE`。将 ID 加入包入口的 `available_models`。
4. 单独启用该机型，先用本地 IPC 自检和 loopback DDS 验证身份、关节映射、未使用电机、
   超时和错误路径。再核对工作台装配、策略支持范围和脚本预检。构建 I/O 不包含该机型策略。
