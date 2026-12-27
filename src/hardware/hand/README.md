# 手部驱动与 ROS 桥接

每只手运行一个 `hand_node`，通过配置中的 `driver` 选择独立安装的驱动。桥接节点负责
ROS 话题、控制目标校验、超时保持和重连。驱动负责识别设备、读写实际硬件、声明关节布局、限位和写入频率。
内置驱动为 [BrainCo Revo2](drivers/revo2/revo2.cpp)，其他设备见[接入其他灵巧手](#接入其他灵巧手)。

## 安装

按[工作区开发约定](../../../docs/development.md#按需安装)准备 ROS 2 Humble、Python 3.10、
C++17 和 yaml-cpp。在仓库根目录执行。未设置 `BRAINCO_SDK_ROOT` 时，以下命令构建通用节点、
驱动开发接口和离线测试。新环境中驱动列表可以为空。

```bash
./install.sh hand --tests
source .env
ros2 run robot_hand hand_node --list-drivers
.venv/bin/colcon test --base-paths src --packages-select robot_hand --return-code-on-test-failure
```

Revo2 需另行获取 [Stark SDK 2.0.5](vendor/SOURCE.md)。下载位置与校验值见
[来源清单](vendor/manifest.yaml)。设置 `BRAINCO_SDK_ROOT` 到包含 `include/stark-sdk.h`
和当前架构 `linux-aarch64/` 或 `linux-x86_64/` 的外部目录。

```bash
BRAINCO_SDK_ROOT=/absolute/path/to/stark-sdk ./install.sh hand --tests
source .env
ros2 run robot_hand hand_node --config configs/local/g1/hand/hands.yaml --instance left_hand --check-driver
```

只有 Revo2 插件链接该 SDK。构建会检查头文件与 `libbc_stark_sdk.so` 的 SHA-256，
运行插件时仍需保留 SDK 目录。直接用 colcon 构建时，通过 `-DBUILD_REVO2=ON` 和
`-DBRAINCO_SDK_ROOT=/absolute/path/to/stark-sdk` 启用插件。`-DBUILD_REVO2=OFF` 保留桥接节点，
从当前安装前缀移除该插件。`--check-driver` 只加载驱动并验证配置，不打开设备。

## 配置与消息

`scripts/init_local_configs.sh` 将[服务模板](../../../configs/robots/g1/services/hands.yaml.example)和驱动模块下的
[左手](drivers/revo2/hand-revo2-left.yaml.example)、[右手](drivers/revo2/hand-revo2-right.yaml.example)
参数模板复制到 `configs/local/g1/hand/`，只补缺失文件。Revo2 的 `serial`、`slave_id`、`baudrate` 和 `device_glob`
分别填写在 `hand-revo2-left.yaml` 和 `hand-revo2-right.yaml`，由插件核对设备身份和物理侧别。

服务用 `--config configs/local/g1/hand/hands.yaml --instance <ID>` 选择同名条目，实例名即设备名。
独立调试也支持 `--config FILE` 读取带 `name` 的单个配置。两种入口均需显式指定 `driver`。
`driver_config` 可以是映射或相对当前 YAML 的文件路径。控制模式默认 `position`。

通用设备名 `name` 使用 ROS 标识符，默认发布到 `/hand/<name>/`。`left_hand` 和 `right_hand`
分别使用 `/hand/left/` 和 `/hand/right/`，对应的 `side` 必须为 `left` 和 `right`。
`left` 和 `right` 为保留名。可用 `namespace` 添加命名空间。
服务脚本通过 `SIM2REAL_HAND_INSTANCE` 核对设备名，配置不匹配时在加载驱动前退出。
例如 `scripts/services/hand.sh gripper --check-driver` 读取 `hands.yaml` 的 `gripper` 条目。

### 核对机器人和手部装配

配合 WBC 使用时，在手部 YAML 顶层写入 `hand_id` 或给 `hand_node` 传入 `--hand ID`。
两处都设置时必须一致。该 ID 指向 `robot` 对应的[装配描述](../../core/description/README.md)，
可以和驱动 ID 不同。例如左手使用 `name: left_hand`，装配只声明左手时右手进程会拒绝启动。
无手装配不启动手部进程。如果单独调试设备，可以省去两处装配选择，保留任意合法设备名。

- `--check-driver` 只校验配置、装配的驱动 ID 和侧别，加载插件后核对其声明的关节顺序。
  Revo2 和示例插件都支持离线关节检查。驱动在连接前无法获知关节时会提示在连接设备后检查。
- 每次连接及重连均核对设备报告的关节数量、名称、顺序与实际行程。
  实际行程须覆盖所选装配的范围，允许装配声明的舍入误差。检查失败时不会接收目标或写入动作，
  `status.last_error` 记录原因。
- 正常目标须满足装配限位。容差内的偏差会先被限制在装配范围内，最终写入值还受实测物理限位约束。
  断流时按当前有效反馈保持，不主动回到装配的默认位置。

本机行程较小时，可在实例中按关节名设置 `position_limits_rad`。例如双关节示例的装配中，
`position_limits_rad: {bend: [0.0, 0.75]}` 将 bend 的可用范围收窄到 0 至 0.75 rad。
区间必须位于装配范围内并包含静止姿态。未知关节、扩大行程或设备无法覆盖时拒绝启用。
`info` 保留设备原始限位，`capabilities` 给出本服务允许的范围。上层生成目标时也要遵守这个范围。

### 话题与运行

消息来自 [robot_interfaces/msg](../../core/interfaces/msg/)。表中的方向相对设备节点，QoS 数字为队列深度。

| 后缀 | 消息 | 方向与 QoS | 用途 |
| --- | --- | --- | --- |
| `command` | [HandCommand](../../core/interfaces/msg/HandCommand.msg) | 订阅，reliable 1 | 最新目标，`header.stamp` 为发送端 Unix 时间 |
| `state` | [HandState](../../core/interfaces/msg/HandState.msg) | 发布，reliable 8 | 实测位置和速度，时间戳为主机读取时间 |
| `action` | [HandAction](../../core/interfaces/msg/HandAction.msg) | 发布，reliable 8 | SDK 写入调用返回后的提交值，含超时保持动作，不能据此认定已到位 |
| `info` | [HandInfo](../../core/interfaces/msg/HandInfo.msg) | 发布，reliable transient_local 1 | 连接及重连时发布设备信息、限位和原始量单位 |
| `status` | [HandStatus](../../core/interfaces/msg/HandStatus.msg) | 发布，reliable transient_local 1 | 连接变化及周期心跳，含错误和反馈统计 |
| `capabilities` | [HandCapabilities](../../core/interfaces/msg/HandCapabilities.msg) | 发布，reliable transient_local 1 | 机器人、装配、实例、侧别、插件、模式和有效限位 |
| `telemetry` | [HandTelemetry](../../core/interfaces/msg/HandTelemetry.msg) | 发布，best effort 2 | 可选关节力矩、堵转、温度、故障与带格式标识的设备数据 |
| `tactile` | [HandTactile](../../core/interfaces/msg/HandTactile.msg) | 发布，best effort 2 | 按传感器发布压力网格（Pa）和可选三轴接触力（N） |
| `control` | [HandControl](../../core/interfaces/msg/HandControl.msg) | 订阅，reliable 1 | 显式选中的扩展模式 |
| `control_action` | [HandControlAction](../../core/interfaces/msg/HandControlAction.msg) | 发布，reliable 8 | 扩展指令提交值与停止事件 |

`capabilities` 在每次连接时更新。调用方应验证 `status.connected`、心跳新鲜度和相同的
`stream_id`，再核对 `robot`、`hand_id`、`driver`、`side` 与关节顺序。
遥测和触觉通过 `stream_id`、`sequence` 关联同次 `state`。可选通道缺失时保持空数组。
仅有硬件触觉能力不代表驱动正在发布触觉。Revo2 插件提供位置控制和电机反馈，当前不发布触觉。

`control_mode` 每次启动固定为一种模式。位置模式沿用 `command` 和 `action`。
扩展模式只订阅 `control`，要求消息的模式、流 ID、时间戳及关节名均有效。
`velocity` 只填 `joint_vel`，`effort` 只填 `effort_nm`，`impedance` 填 `joint_pos` 和两组增益。
驱动要声明相应的每关节限值并实现 `ExtendedControl`，超时、无效反馈或退出时执行设备专属停止。
设备还应独立限制行程、实现硬件看门狗和失联保护。只读模式不订阅任何控制话题。

`rate_hz` 控制反馈轮询，设为 0 时由设备读取速度决定。写入节奏由驱动报告，
Revo2 为 50 Hz。位置控制超时后，在有效反馈上发一次实测位置保持指令。重新连接时清空旧目标。
`hand_node --config FILE --read-only` 打开设备并轮询反馈，禁用命令订阅。每只手只运行一个进程。
常驻服务使用 `sim2real-hand@left_hand.service` 和 `sim2real-hand@right_hand.service`，
安装与启停见[服务说明](../../../scripts/services/README.md)。

## 接入其他灵巧手

### 无硬件验证

[双关节示例](examples/two_axis/driver.cpp)是独立的 ament 包。先安装本包，再将示例编译到独立目录。
示例生成固定反馈，只用于测试。以下命令不会启动设备或 ROS 发布者。

```bash
source .env
demo="$PWD/out/hand-example"
mkdir -p "$demo"
.venv/bin/colcon --log-base "$demo/log" build \
  --base-paths src/hardware/hand/examples/two_axis \
  --build-base "$demo/build" --install-base "$demo/install" \
  --cmake-args -DPython3_EXECUTABLE="$PWD/.venv/bin/python"
source "$demo/install/local_setup.bash"
cat > "$demo/hand.yaml" <<'YAML'
robot: demo
namespace: /test
name: gripper
driver: two_axis
driver_config: {label: bench}
rate_hz: 100
command_timeout_s: 0.3
YAML
ros2 run robot_hand hand_node --list-drivers
ros2 run robot_hand hand_node --config "$demo/hand.yaml" --check-driver
```

列表应包含 `two_axis`。以上命令只检查装载与配置。[离线集成测试](test/check_external_driver.py)
还会在隔离的 ROS 域验证独立夹爪和仅左手装配的两关节反馈、写入目标与超时保持，
并检查错侧、驱动不符和关节错序均被拒绝。

如果已安装[两关节示例机器人](../examples/demo_bot/)并加载其安装目录，
可以把上面的 `robot` 改为 `demo_bot`、`name` 改为 `left_hand`，再执行以下离线检查。

```bash
ros2 run robot_hand hand_node --config "$demo/hand.yaml" --hand two_axis --check-driver
```

### 编写驱动

1. 复制示例到独立工作区，修改包名和[构建文件](examples/two_axis/CMakeLists.txt)。
   使用 `find_package(robot_hand REQUIRED)`，为自己的 C++ 实现建立 `MODULE` 目标，
   调用 `robot_hand_register_driver(my_hand my_target)`。厂商库只链接到 `my_target`。
2. 按[公共头文件](include/hand/driver.hpp)实现 `hand::Driver`。`configure()` 只解析和验证选项。
   `open()` 在每次连接时检查设备身份、左右侧、工作模式和物理限位，返回独占设备的 `hand::Device`。
   构造、连接及只读模式禁止发送动作。析构时释放设备锁和连接。
3. 若配置完成后已知关节顺序，在 `Driver::joint_names()` 中返回有序关节名，
   供离线校验。无论是否支持离线检查，都要在设备的 `describe()` 中返回不重名的关节列表、每个关节的最小和最大角度，以及正数 `write_hz`。
   `read()` 按相同顺序填入实测位置（rad）和可选速度（rad/s）。声明 `speed` 时速度必须完整。缺失的原始反馈字段留空。
   `write()` 将位置目标转换为设备单位，返回实际提交的量化后角度和可选原始值。读写必须有超时。
   单帧异常抛出 `hand::InvalidFeedback`，连续三帧异常或其他 I/O 异常会触发重连。
4. 在单个源文件的全局作用域使用 `ROBOT_HAND_REGISTER_DRIVER("my_hand", MyDriver)`。
   驱动 ID 与 CMake 一致，匹配 `[a-z][a-z0-9_]*`。桥接程序按 ament 索引加载
   `robot_hand_drivers` 下的驱动，校验版本及 ID。手部插件 ABI 为 2，旧插件需按新头文件重新构建。请使用相同工具链和可信的安装前缀。
5. 加载驱动安装目录的 `local_setup.bash`，将 YAML 中的 `driver` 和 `driver_config` 改成新实现，
   先用 `--check-driver` 验证。服务进程也必须加载该前缀或在同一工作区安装驱动。

### 注册到机器人

在独立装配包的 CMake 中调用 `robot_description_register_hand(机器人ID 装配ID 文件名)`，
安装与身体资产匹配的 JSON。参考[单侧装配](../examples/demo_bot/two_axis.json)和
[注册示例](../examples/demo_bot/CMakeLists.txt)。其中 `driver` 填写本节安装的驱动 ID，
`left` 和 `right` 至少定义一侧。每侧的 `joints`、`lower`、`upper`、`rest` 必须采用驱动的
关节顺序，角度使用 rad。不同侧可以有不同数量的关节。

[WBC](../../control/wbc/README.md) 与[仿真器](../../simulation/simulator/)按同一个装配选择发布各侧话题。
仿真另需提供整机 `simulation_model`，手部每个 hinge 关节须有同名且直接驱动它的
`position` 执行器，`gear` 为 1，模型限位须覆盖装配范围。没有仿真模型也可独立验证硬件驱动。
如需手部重定向、模型推理或数据导出，请同步核对[参考映射](../../motion/reference/README.md)、
[录制配置](../../../configs/robots/g1/recorder.yaml)与[导出维度](../../../configs/robots/g1/export.yaml)。

### 复用现有六关节装配

先核对关节运动含义、方向、零点、行程和耦合关系。只有能可靠映射到现有装配时，
才可复用 `g1_29dof_revo2` 的命令与数据约定。更换硬件驱动时应另行注册对应的装配和驱动 ID。

1. 按设备身份绑定左右手。左手话题为 `/hand/left/*`，反馈消息的 `name` 为 `left_hand`，
   右手对应 `/hand/right/*` 和 `right_hand`。`HandCommand` 通过话题和关节名称区分左右手。
   改变命名空间时同步检查发布端和录制配置。
2. 严格按[关节定义](../../core/description/python/robot_description/hands.py)映射命令和反馈。
   左手顺序如下，右手将 `left_` 换成 `right_`。位置单位为 rad，速度为 rad/s。

   ```text
   left_thumb_proximal_joint
   left_thumb_metacarpal_joint
   left_index_proximal_joint
   left_middle_proximal_joint
   left_ring_proximal_joint
   left_pinky_proximal_joint
   ```

3. 桥接节点校验设备限位、反馈有效性、关节名、数值及命令时效，拒绝乱序、过期、
   未来时间异常或超限目标。按设备能力处理超时和掉线，重连后清除旧目标，更新 `stream_id`，
   重新发布 `info`，在同一流内递增 `sequence`。
4. 真机 `state` 使用 `source_kind=robot`，只在确有有效电机反馈时设置 `motor_feedback_valid=true`。
   不能用目标值填充实测值。缺少有效反馈时，现有[数据审计](../../data/dataset_tools/python/robot_dataset_tools/audit.py)
   和 [LeRobot 适配器](../../data/dataset_tools/python/robot_dataset_tools/lerobot_adapters.py)无法按现有真机手部格式使用该帧。

### 温度与状态

手桥按设备能力发布 `HandCapabilities`、`HandStatus` 和 `HandTelemetry`。支持温度的插件声明 `temperature` 并更新 `temperature_sensors` 与 `temperature_c`。由[通用温度服务](../temperature/README.md)订阅和判定阈值。设备不提供温度时省略该能力。

## 验收

- 先在独立 ROS 域用模拟设备测试左右手映射、异常反馈、超时和断线重连。
  可参考本包的[模拟 SDK](drivers/revo2/test/fake_hand_sdk.cpp)、[命令与重连测试](drivers/revo2/test/check_hand_ros.py)
  和[反馈测试](drivers/revo2/test/check_hand_feedback.py)。为新驱动补充各自的设备测试。
- 连接真实设备时先只读核对身份和反馈，确认每只手只有一个驱动进程，在确认映射和限位前禁用命令写入。
- 真机录制按装配订阅。每个已配置侧需要 `state`、`status` 心跳和 `info`，开始片段时还需在线 `capabilities`。设备提供的遥测、触觉和控制记录随片段保存。
- 可用 `install/robot_workbench/lib/robot_workbench/check_hands ROBOT HAND_ID wbc` 只读检查位置控制条件。将末尾参数换成 `collection` 可以检查只读设备。
  用短片段验证录制与导出，核对左右手顺序、时间戳和实测数值。
