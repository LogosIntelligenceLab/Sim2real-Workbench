# 接入新的机器人

机型包声明身体布局、模型、控制驱动和可选服务。ROS 2 的 ament 索引让工作台和命令行
从同一安装前缀发现它。一个包描述一个机型，包名、机型 ID 和驱动 ID 可以不同。
模型和映射放在机型包里，厂商传输与语音等程序可以由其他独立包提供。

## 先运行独立示例

在已准备好 [ROS 2、uv 和 Node.js](../../../docs/development.md#安装基础环境) 的干净工作区执行。
`platform` 不需要 Unitree SDK、`unitree_hg` 消息或 Revo2 SDK。

```bash
./install.sh platform
bash scripts/test/external_robot.sh
export SIM2REAL_ROBOT_INTERFACE=lo
source .env
source out/demo_bot/install/local_setup.bash
python3 scripts/robot.py list
python3 scripts/robot.py describe demo_bot
```

[Demo Bot](../../hardware/examples/demo_bot/) 是带浮动基座和两个转动关节的教学模型。
脚本将示例构建到单独的安装前缀，由 `onnx` 生成一个只提取参考目标的演示模型，
在本机回环接口验证驱动、状态、语音、机身与单手温度、有无相机时的仿真和工作台预检。
示例把同一段合成人体动作分别送给 GMR 和独立求解器，再单独启动 Planner 和视觉指令后端。
启用 Python 适配时还验证推理服务的机型、资产和关节顺序。生成器默认用 uv 的临时
Python 环境。已有含 `onnx` 的解释器时，设置 `DEMO_ONNX_PYTHON` 为其绝对路径。
生成的模型没有平衡能力，只用于内存设备。示例不访问实体机器人或扬声器。

加载上述环境后启动新的工作台进程，选择 **Demo Bot** 和仿真目标。每个进程启动时读取一次注册表。
安装或更换包后重新加载环境并重启相关进程。常驻服务也需要加载相同的安装前缀。
要让用户服务识别新包，请在 `configs/local/runtime.env` 中设置以下两个值。
`SIM2REAL_ROBOT_OVERLAY` 指向包含 `local_setup.bash` 的安装目录，使用绝对路径。
已有工作区保留自定义 `.env` 时，需要同步 [环境模板](../../../.env.example) 中加载外部包的几行设置。

```bash
SIM2REAL_ROBOT_OVERLAY=/absolute/path/to/robot_workspace/install
SIM2REAL_ROBOT=lab_robot
```

服务启动前可先运行 `source .env` 和 `python3 scripts/robot.py describe lab_robot` 核对实际路径。
同名的服务包按 ament 顺序使用首个注册包。该包缺少程序时，相应功能不可用。
运行中的模块必须先停止，才能切换机型。不同实例的 ROS 域、端口和网卡配置见
[运行实例](../../../configs/README.md#多机器人身体运行)。

## 仅接入机型或仿真

最小 ROS 包需要 `package.xml`、`CMakeLists.txt` 和 `robot.json`。
在 `package.xml` 中声明 `ament_cmake` 构建工具、`robot_description` 依赖和 `ament_cmake` 构建类型。
可从[示例包](../../hardware/examples/demo_bot/package.xml)起步，删除暂时不用的控制相关依赖。

```cmake
cmake_minimum_required(VERSION 3.16)
project(lab_robot_description)
find_package(ament_cmake REQUIRED)
find_package(robot_description REQUIRED)
robot_description_register_body(lab_robot robot.json)
install(FILES simulation.xml DESTINATION share/${PROJECT_NAME})
ament_package()
```

```json
{
  "schema_version": 1,
  "robot": "lab_robot",
  "vendor": "lab",
  "label": "Lab Robot",
  "asset": "lab_robot_v1",
  "joints": ["hip_joint", "knee_joint"],
  "root_body": "base",
  "root_joint": "floating_base_joint",
  "simulation_model": "simulation.xml"
}
```

将[示例 MJCF](../../hardware/examples/demo_bot/simulation.xml) 放在同目录就可以试运行。
没有仿真模型时同时删除 `simulation_model` 和对应的 `install(FILES ...)`。
在加载宿主环境后用 `colcon build --base-paths <机型包目录>` 在独立工作区构建，加载该工作区的
`install/local_setup.bash`。`python3 scripts/robot.py describe lab_robot` 应显示解析后的绝对路径。
注册资源为 `robot_bodies/<robot>`，内容为包名。加载器只从同一前缀的 `share/<包名>/robot.json`
读取描述。只加载可信安装前缀，重名的 ament 资源按环境顺序解析。

仿真器按 MJCF 中的相机名称发布 `/sim/camera/<名称>/image_raw` 和对应的
`image_raw/compressed` JPEG。名称须匹配 `[A-Za-z_][A-Za-z0-9_]*`，无名称或不匹配的相机会跳过。
没有相机也可以运行身体仿真。真机相机另见[硬件相机驱动](../../hardware/camera/README.md)。

### 字段和限制

| 字段 | 约定 |
| --- | --- |
| `robot`、`vendor`、`asset` | 必填，使用小写字母开头的小写字母、数字、下划线，最长 64 个字符。`robot` 必须匹配注册 ID。机型和参考资产共享命名空间 |
| `label` | 可选界面名称，默认使用机型 ID |
| `joints` | 必填，至少一个不重复的非空关节名。公共接口没有固定关节数上限。顺序定义控制、状态和参考帧的共同布局，变更布局时应更新 `asset` |
| `root_body`、`root_joint`、`support_body`、`support_height` | 根刚体必填，浮动关节默认 `floating_base_joint`，弹性支撑点默认根刚体，高度默认 3 米 |
| `motor_ids` | 可选，与关节一一对应的非负整数。设备端负责核对电机方向、偏置、传动比与物理限位 |
| `lower_body`、`feet`、`hands` | 可选的下肢关节名及足端、腕端刚体名 |
| `simulation_model` | 可选 MJCF。当前通用仿真需要浮动基座、受控转动关节和各自同名的执行器 |
| `ik_model`、`hand_model` | 可选的 IK 和手部模型路径。Reference 需要能提供各身体关节物理限位的 MJCF，优先使用仿真模型 |
| `reference_config`、`retarget_config`、`planner_config`、`vla_config`、`wbc_config` | 可选配置，分别启用对应入口。文件与模型都按包的 share 目录解析，须随包安装。显式实例配置可覆盖默认路径 |
| `driver` | 可选 RobotIO 驱动 ID。未提供时可以使用仿真，不会打开真机。内置宇树驱动只接受已编译机型 |
| `voice_provider` | 可选 `包名/可执行文件名`，驱动安装在该包的 `lib/<包名>/` |
| `temperature_provider` | 可选温度插件 ID，如 `demo_temperature`，供监控配置的 `driver: profile` 使用 |
| `require_velocity` | 控制器必须具备 velocity 状态时设置。需要匹配该机型的速度策略，默认为 false |
| `require_wbc`、`pico_guide` | 是否要求完整控制预检、是否展示内置 PICO 按键说明，默认均为 false。仅在操作映射一致时打开说明 |
| `smpl` | 可选布尔值，声明机型的 SMPL 支持 |

注册表按版本严格校验字段。无法解析的机型不会出现在列表中，
可用 `python3 scripts/robot.py describe <机型 ID>` 查看原因。外部机型之间出现资产名冲突时，两者都会被拒绝。
内置[机型描述](profiles/)额外声明已经实现的特定模型能力。
G1 的 Revo2 装配、Planner、VLA 和 LeRobot 布局需要各自匹配的映射。
单独安装相机或手部驱动不会为策略增加输入维度。外部机型可先单独验证模型和状态，
再逐项提供控制、重定向与其他适配。关节数相同的设备也要逐个核对名称、顺序和物理含义。

### 身体与手部装配

[G1 本体](profiles/g1.json)只定义一次 29 个身体关节、驱动和模型。
[Revo2 设备](profiles/devices/revo2.json) 定义左右手的关节、限位、驱动、模型和映射。
[G1 装配](profiles/hands/g1_revo2.json)引用这份设备定义。工作台先选机型，再选择该机型已注册的手部。
新机型可引用相同的 `device` 并提供整装场景，或通过 `mounts` 声明腕部和占位碰撞体，交给[装配脚本](prepare_assemblies.py)处理。第三方注册包使用下文的完整装配 JSON。
原有 `g1` 和 `g1_revo2` 装配 ID 及其保存状态继续有效，参考资产分别为 `g1_29dof` 和 `g1_29dof_revo2`。
旧命令省略手部参数时仍采用原默认值。明确选择时，使用 `--hand none`（兼容 `--body-only`）或 `--hand revo2`。
机型注册表的 `list` 只列本体，`describe` 的 `hand_options` 列出手部 ID 和名称。

```bash
source .env
source out/demo_bot/install/local_setup.bash
python3 scripts/robot.py describe g1 --hand none
python3 scripts/robot.py describe demo_bot --hand two_axis
scripts/simulator_wbc.sh --robot demo_bot --hand two_axis --check --json
```

**新增装配**可以放在第三方机型包或独立的 ament 包中。下面示例给已有 G1 注册单侧夹爪。
在 `package.xml` 依赖 `robot_description`，在 `ament_package()` 前调用注册函数。

```cmake
find_package(robot_description REQUIRED)
robot_description_register_hand(g1 pinch pinch.json)
```

```json
{
  "schema_version": 1,
  "robot": "g1",
  "body_asset": "g1_29dof",
  "id": "pinch",
  "label": "Pinch",
  "asset": "g1_with_pinch",
  "driver": "lab_pinch",
  "right": {
    "joints": ["right_grip"],
    "lower": [0.0],
    "upper": [0.8],
    "rest": [0.0]
  }
}
```

注册键为 `<robot>_<id>`，上例对应 `g1_pinch`。`body_asset` 必须与本体完全相同，装配 `asset` 必须独立。
`none` 保留给无手模式。装配可提供 `left`、`right` 或两者。每侧独立声明有序关节名、弧度上下限、
静止角和可选的非负 `tolerance`。每侧关节名不得重复或与身体冲突。`RobotReference.hands` 单独传递手部目标。
身体策略的关节数和消息顺序保持不变。上例只声明装配与驱动 ID，实际功能还需要对应资源。

| 功能 | 独立装配提供的内容 |
| --- | --- |
| 硬件 | `driver` 对应[手部插件](../../hardware/hand/README.md#核对机器人和手部装配)。在左右手节点配置 `robot`、`hand_id` 和 `driver`，服务按侧单独运行 |
| 仿真 | `simulation_model` 指向含手部的完整 MJCF。关节名在模型内唯一，各手部 hinge 关节使用同名直连 position 执行器，`gear=1`，关节与执行器范围覆盖声明限位。`scene_model` 可另指定场景 |
| 重定向 | `hand_mapping` 指向[手部映射](../../motion/retarget/README.md#更换手部)。可复用扳机插值，也可独立注册算法。需要 IK 时另提供 `hand_model` |
| 动作与控制 | 可覆盖 `reference_config`、`retarget_config`、`planner_config`、`wbc_config`。外部装配须显式提供匹配的 `vla_config` 才启用该装配的 VLA，真机策略需匹配装配资产 |
| 录制 | 按存在的侧生成录制话题。提供规范 RobotState 和 RobotReference 的平台可在 robot.json 中设置 `dataset_export: true`，手部装配继承该能力 |

文件路径相对注册包的 `share/<包名>` 目录。注册函数只安装装配 JSON，其他文件要由包自行安装。
[可运行示例](../../hardware/examples/demo_bot/CMakeLists.txt) 从一份 MJCF
[生成装配模型](../../hardware/examples/demo_bot/assemble.py)，并安装
[两轴左手](../../hardware/examples/demo_bot/two_axis.json)、[扳机映射](../../hardware/examples/demo_bot/grip.json)
和[视觉策略配置](../../hardware/examples/demo_bot/vla_two_axis.yaml)。装配和驱动可以独立发布。

### 独立选择动作来源

机型包只需提供所选功能的配置。外部后端可以与机型同包，也可以在独立 ament 前缀安装。
在 `robot.json` 指向各配置后，按 [Reference 说明](../../motion/reference/README.md)预检。

| 功能 | 选择字段 | 接口与示例 |
| --- | --- | --- |
| 人体重定向 | `retarget_config` 中的 `backend` | [Retarget](../../motion/retarget/README.md#接入独立-retarget-后端) · [双关节求解](../../hardware/examples/demo_bot/retarget.cpp) |
| 规划 | `planner_config` 中的 `backend` | [Planner](../../motion/planner/README.md#扩展-planner) · [速度指令](../../hardware/examples/demo_bot/planner.cpp) |
| 视觉指令 | `vla_config` 中的 `protocol` | [VLA](../../motion/reference/README.md#接入独立-vla-后端) · [图像和指令](../../hardware/examples/demo_bot/vla.cpp) |

单独运行规划或推理时可省略 Reference 配置中的 `retarget_config`，并选择对应的 `initial_mode`。
推理还需按关节名声明 `standing_pose`。先设 `allowed_targets: [simulator]`，验证仿真数据和控制链路。

## 接入实际控制

1. 实现 [RobotDriver](../../control/wbc/include/wbc/driver.hpp)，参考[内存设备](../../hardware/examples/demo_bot/driver.cpp)。
   通过 `robot_wbc_register_driver` 注册共享库。按[驱动接入说明](../../control/wbc/README.md#增加-robotio-驱动)
   验证只读探测、身份、独占接管、失联保护和退出。厂商 SDK 可留在独立进程内。
2. 当前 WBC 以 50 Hz 提交有序的目标角、目标角速度、前馈力矩和 PD 增益。驱动应验证全部字段的物理含义、
   频率和本机限制。仅支持底盘速度、高层动作或其他控制方式的设备需要对应的控制器。
   驱动必须能独立处理控制进程停顿、异常退出、反馈失效等情况。
3. 提供匹配本体和关节顺序的控制策略及配置。可参考[演示策略](../../hardware/examples/demo_bot/policy.yaml)
   和[状态机](../../hardware/examples/demo_bot/wbc.yaml)。外部跟踪策略默认用于仿真。
   如需真机，按[外部策略接入真机](../../control/wbc/README.md#外部策略接入真机)注册兼容装配，提供加载时检查并设置部署目标。
4. 若需人体跟踪，可参考 [GMR 映射](../../hardware/examples/demo_bot/retarget.json)
   和 [Reference 配置](../../hardware/examples/demo_bot/reference.yaml)。非 G1 的模型相对路径以
   Retarget 配置所在目录为准。`reference_joint_names` 须与 `joints` 完全一致，IK 模型包含自由根关节和
   对应的标量转动关节。`ros2 run robot_retarget retarget_node --robot lab_robot --check` 可单独验证。
5. 先验证离线配置、仿真与回环测试。实际设备需按厂商规范单独完成控制权、限位、急停、失联和恢复验证。
   `--check`、`--check-live` 都不会验证真实设备的执行能力。

## 可选设备服务与数据

- [语音客户端](../common/include/common/voice.hpp)发送机型和事件。
  [统一语音服务](../../hardware/voice/README.md)选择驱动和语言，服务不可用时控制、参考和录制仍可运行。
- [温度监控](#温度接口)按来源加载独立插件，采样和播报可在 WBC 未启动时工作。
- WBC 通过 `/robot/state` 发布实测状态，仿真通过 `/sim/robot/state` 发布。通用录制模板见
  [Demo Bot 的双目标配置](../../hardware/examples/demo_bot/configs/recorder.yaml)。
  设备原始消息可以另外选录。`/robot/action` 记录已提交的命令，无法据此判断电机实际执行情况。

### 温度接口

机型描述只声明默认插件 ID。由[统一温度服务](../../hardware/temperature/README.md)按来源加载驱动，公共层负责状态、阈值和播报。独立包的最小例子见 [Demo Bot](../../hardware/examples/demo_bot/temperature.cpp)。[配置与验证](../../../docs/skills/sim2real/references/temperature.md)包括机身、手桥和只读检查。
