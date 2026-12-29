# 项目结构

用于确定改动应该落在哪里。包列表和首次构建见[开发约定](development.md)，
本页只说明功能边界和追踪入口。

## 数据链路

```text
可选操作输入 ⇢ Reference（Retarget / Planner / VLA / Python / 混合）→ /robot/reference → WBC → RobotIO
相机、设备状态、参考、WBC 动作与状态 → Recorder → Episode / MCAP
Workbench → 管理模块进程、Viewer、采集与导出
```

人体输入经 Retarget 后端（GMR/IK、UMR 或 SMR）生成机器人参考。各后端的输入、标定和资产契约见 [Retarget 说明](../src/motion/retarget/README.md)。
WBC 通过 RobotIO 读写关节，Unitree 适配器将原生 SDK 隔离到独立子进程。
仿真使用 C++ MuJoCo 和 ZMQ I/O，状态与动作使用 `/sim` 下的话题。

## 模块接口与独立安装

- `robot_interfaces` 固定消息契约，`robot_description` 提供机型布局和模型。工作台与 Reference 通过 [robot_description::vla_layout](../src/core/description/include/robot_description/vla_layout.hpp) 共享推理字段、关节顺序与装配校验。网络协议、动作解码和播放仍归 Reference。
- `robot_human_input` 将[标准人体输入](../src/motion/human_input/README.md)、PICO 和离线文件转换为统一的 [HumanSample](../src/motion/human_input/include/human_input/sample.hpp)，负责坐标、关节转换和输入缓冲。
- `robot_hand_mapping` 为 Retarget 提供进程内手指映射，按装配选择插件。共用的 MuJoCo 模型加载和 DAQP 位于 `robot_ik_common`。
- `robot_retarget` 提供重定向管线、后端注册接口、GMR 和 UMR。`retarget_node` 可单独运行。
- [`robot_smr`](../src/motion/smr/) 通过 Retarget 接口注册 SMR，负责流式推理和模型校验。转换器和插件共用[模型契约](../src/motion/smr/tools/g1.json)。Reference 和 Retarget 宿主均不依赖此包。
- `robot_planner` 返回候选轨迹。[回放预设](../src/motion/planner/examples/g1/replay.yaml)与 [MotionPlanner](../src/motion/planner/README.md#motionplanner) 共享 Planner 接口。
- `robot_reference` 组合上述模块，选择、对齐动作，管理历史、会话并发布 `/robot/reference`。
  同一实例只允许一个最终参考发布者。`reference_node` 已集成 Retarget，运行时不要在同一域另启 `retarget_node`。独立规划模式无需加载人体资产。混合模式需要 G1 关节参考、支持 Hybrid 的人体输入和显式允许对应目标的 Planner。
- `robot_wbc` 将策略实例、角色、后端 ID 与 FSM 状态分开。核心保持 RobotIO 独占、保护与状态切换。
  [仿真扩展示例](../src/control/wbc/examples/demo_tracker/README.md) 通过独立 ament 前缀发现，动态库在初始化时加载。
  [外部跟踪策略的真机准入](../src/control/wbc/README.md#外部策略接入真机)同时检查机型、参考资产、
  身体关节顺序、插件授权和部署目标。旧插件默认只允许仿真。
- [独立动作后端](../src/core/description/README.md#独立选择动作来源)在各自包中注册。
  Retarget、Planner、VLA 分别通过 `robot_retarget_backends`、`robot_planner_backends`、
  `robot_reference_backends` 索引发现。加载时检查 ABI、入口和 ID，只使用可信的安装前缀。
- `robot_workbench` 从已安装程序和配置发现能力，预检通过同一启动参数调用原生检查。
  缺少控制、录制或硬件包时，独立预览仍然可用。Recorder 和 Workbench 共享头文件中的录制配置解析器。
  各安装组合及依赖见[开发约定](development.md#按需安装)。

## 硬件接入

`src/hardware/` 包含设备进程和厂商消息。选择[安装组合](development.md#按需安装)时，
`minimal` 不引入这些包，`preview` 引入 `robot_camera` 和它的驱动加载库 `robot_hardware`。
`simulation` 可以复用消息类型和相机预览，无需 Unitree SDK2、Revo2 SDK 或实体设备。

| 目录 | 职责 | 何时需要 |
| --- | --- | --- |
| [common](../src/hardware/common/) | 驱动注册、发现、接口版本检查、[温度采样与告警](../src/core/description/README.md#温度接口) | 供 RobotIO、相机、手部桥接和温度服务复用，无厂商 SDK 依赖 |
| [voice](../src/hardware/voice/README.md) | 本机语音事件、优先级、翻译和驱动管理 | 可独立安装，驱动在各自的提供方模块 |
| [temperature](../src/hardware/temperature/README.md) | 多源温度、过期判定、告警与快照 | 每个驱动独立进程。手部复用遥测，语音由统一服务播报 |
| [unitree](../src/hardware/unitree/README.md) | SDK2、原生 DDS、运动服务与机型适配 | 按机型编译 G1。按适配器声明启用语音，HG 温度插件按机型电机映射读取 |
| [unitree_hg](../src/hardware/unitree_hg/SOURCE.md) | 保持上游 ROS 消息名称和字段 | 读取 `/lowstate` 等数据，录制、回读与模型输入也会用到。无需连接设备 |
| [pico/xr_service](../src/hardware/pico/xr_service/README.md) | 从头显接收人体、头显和控制器数据 | PICO 输入，独立于 colcon 构建 |
| [pico/video_sender](../src/hardware/pico/video_sender/README.md) | 向头显发送 ROS 相机画面 | PICO 视频回传。仅采集或网页预览可省略 |
| [camera](../src/hardware/camera/README.md#接入其他相机) | 通用采集与预览，内置 UVC、SV1、VideoHub 驱动 | UVC 支持 MJPEG、YUYV 和毫米 Z16。预览也接受仿真和第三方 ROS 图像源 |
| [hand](../src/hardware/hand/README.md#接入其他灵巧手) | 手部命令与反馈桥接，关节布局和限位由设备驱动提供 | BrainCo Revo2 或第三方手部设备，只有 Revo2 插件依赖 Stark SDK |

### 机型扩展边界

内置机型、独立包和从旧工程迁入的适配遵循相同边界。用机型 ID 查注册项、校验兼容性。
共享算法和运行流程根据已声明的能力与模型契约选择行为。另一台机器人采用相同协议、模型和资产布局时，
应能通过新增描述、配置或注册项接入，无须修改共享算法。

| 差异 | 谁声明和处理 | 共享层的责任 |
| --- | --- | --- |
| 身体关节、装配、驱动与资源 | 机型描述、装配包和模块配置 | 校验身份、顺序和能力，拒绝不匹配的组合 |
| 电机槽位、独立执行器、额外传感器 | 设备适配器解码，使用方声明所需反馈及失效行为 | 保持身体布局和公开接口稳定。辅助观测随实例和采样关联，缺失或过期时执行保护 |
| 模型坐标约定、航向算法、观测与动作布局 | 模型契约和策略适配器。观测或时序不同可注册独立后端 | 统一执行状态切换、保护和控制权管理。禁止用机型名推断数学约定 |
| 重定向资产、默认清单和覆盖项 | 由机型或模块配置声明，所属模块提供解析和发现入口 | 独立节点、Reference、Workbench 对相同配置解析到同一资产。禁止回退到其他机型的权重 |

固定形状的模型可以在注册时限定支持的机型。把机型判断换成关节数量、路径片段或后端名猜测，
仍会把差异留在共享层。确需扩展公共接口时，先说明现有接口缺少的语义和兼容方案，再做[兼容性检查](development.md#机型扩展的兼容性检查)。

### 接入第三方机器人

[机型注册表](../src/core/description/README.md)通过 `robot_bodies` 发现独立 ROS 包。
[机型描述](../src/hardware/examples/demo_bot/robot.json)声明关节顺序、资产、仿真与模块配置路径。
[控制驱动](../src/control/wbc/include/wbc/driver.hpp)以 `robot_wbc_drivers` 注册，
由 [DriverSession](../src/control/wbc/include/wbc/driver_session.hpp) 检查身份、控制权和反馈有效期。
控制、模拟、语音与录制可以独立使用。`platform` 安装组合不依赖厂商 SDK 或 `unitree_hg`。
机身注册信息决定是否运行[宇树控制权交接](../src/hardware/unitree/prepare_control.sh)。
外部驱动自行完成只读探测、控制权获取和释放。更换手部不改变机身的接管流程。
WBC 的配置校验与能力查询共用[策略兼容规则](../src/control/wbc/src/policies/compatibility.hpp)，
策略支持某个机型后，真机运行仍需通过驱动、模型和关节布局校验。

上层订阅 `/robot/state` 的 `RobotState` 和 `/robot/action` 的 `RobotAction`。
默认外部机型录制只要求实测状态。部分控制命令字段仅在驱动接口内，
动作消息表示提交给驱动的目标。仿真使用 `/sim` 前缀。
语音通过[非阻塞客户端](../src/core/common/include/common/voice.hpp)汇入统一服务。业务模块发送语义事件，硬件提供方只处理选定语言的文本。

### 驱动如何替换

相机实现 [CameraSource](../src/hardware/camera/include/camera/driver.hpp)，在打开设备时声明各路图像的编码、尺寸、帧率、坐标系和可选标定。每帧携带流名和时间戳，公共层按流独立发布、统计和检测断流。
手部实现 [Driver 与 Device](../src/hardware/hand/include/hand/driver.hpp)，负责连接、限位、实测反馈和按弧度写入目标。
手部插件通过 [DeviceInfo](../src/hardware/hand/include/hand/capabilities.hpp) 声明模式和通道，
可选实现扩展控制和停机逻辑。服务按实例绑定装配，发布可与状态心跳对应的设备身份与有效限位。
桥接节点负责 ROS 消息、发布节奏及异常处理。已有 ROS 发布端也可直接遵守模块话题约定。

1. 仿照[多流测试相机](../src/hardware/camera/examples/pattern/)或[双关节手](../src/hardware/hand/examples/two_axis/)
   编写独立 ROS 包。厂商 SDK 仅链接到驱动。示例默认不参与工作区构建。
2. 用对应包的 `robot_camera_register_driver` 或 `robot_hand_register_driver` 注册驱动 ID 和 CMake 目标。
   ID 在各类驱动内唯一，使用小写字母开头，可含数字和下划线。
3. 在节点进程的 `AMENT_PREFIX_PATH` 中包含安装前缀。启动时按 ament 索引顺序解析
   `robot_camera_drivers` 或 `robot_hand_drivers`，从同一前缀加载动态库并检查版本、入口和 ID。
   只安装可信驱动。驱动和宿主需使用兼容的 C++ 工具链及头文件。换版本时重新构建插件并重启对应进程。
4. 在[本机配置](../configs/README.md#设备驱动)中选择 `driver`。先用 `--list-drivers` 枚举注册项，
   再用 `--check-driver` 检查加载。正常启动后再核对数据和下游模型。

机型包与[手部装配包](../src/core/description/README.md#身体与手部装配)分别通过 `robot_bodies` 和
`robot_hand_assemblies` 注册。关节顺序、限位和静止姿态按侧定义，身体数组保持不变。
手部映射使用 [robot_hand_mapping](../src/motion/hand_mapping/include/hand_mapping/mapper.hpp) 注册和加载。Reference、WBC、仿真和录制读取同一装配。
Workbench、WBC 与录制器共用[在线手部校验](../src/core/common/include/common/hand_binding.hpp)。
设备端报告每侧能力和有效限位。真机 WBC 绑定本次连接，录制器在每段开始前核对身份。
[录制布局](../src/core/common/include/common/recording_layout.hpp)保存手型、驱动和各侧关节顺序，
[离线转换器](../src/data/dataset_tools/python/robot_dataset_tools/lerobot_layout.py)按该记录生成训练字段。
[Revo2 关节定义](../src/core/description/include/robot_description/hands.hpp)只用于对应适配器。
手部桥接使用 `robot_interfaces/msg/HandState`，与 `unitree_hg/msg/HandState` 类型不同。
PICO 视频优先使用 `pico-video.yaml` 的通道映射，并按客户端请求发现同域压缩图像话题。头显按窗口选择 JPEG 画面，VLA 独立选择视角。增加采集实例时需同步核对使用该画面的下游。

## 功能归属

| 修改内容 | 从这里追踪 |
| --- | --- |
| ROS 字段、来源身份、时间戳 | [消息定义](../src/core/interfaces/msg/)、[公共核心](../src/core/common/) |
| 人体到机器人、SMPL 转换、参考发布 | [Retarget 接口](../src/motion/retarget/include/retarget/retargeter.hpp)、[人体管线](../src/motion/retarget/src/pipeline.cpp)、[SMPL](../src/motion/human_input/include/human_input/smpl.hpp) |
| 状态机、策略生命周期、机器人 I/O 接口 | [WBC Core](../src/control/wbc/include/wbc/core.hpp)、[节点与策略注册](../src/control/wbc/src/node.cpp) |
| 模型观测、历史、动作解码和参考时间轴 | [WBC 策略实现](../src/control/wbc/src/)、[参考缓存](../src/control/wbc/include/wbc/reference_buffer.hpp)；细节见 [WBC README](../src/control/wbc/README.md) |
| 通用配置、流校验、SHA256、ONNX 执行、Viewer 进程与渲染 | [Common](../src/core/common/README.md)，一个包内按 CMake target 选择所需能力 |
| 物理步进、Reset、弹力绳、仿真状态 | [Simulator](../src/simulation/simulator/)，共享资产在 [Description](../src/core/description/) |
| Unitree 通信和消息、PICO、相机、手部 | [硬件接入](#硬件接入) |
| 录制话题、Episode 保存与续采 | [Recorder](../src/data/recorder/README.md)、[录制配置](../configs/robots/g1/recorder.yaml) |
| 页面、API、模块命令、进程管理 | [Workbench 说明](../src/workbench/README.md)、[后端](../src/workbench/src/workbench.cpp)、[前端](../src/workbench/frontend/) |
| LeRobot 转换、校验与传输 | 数据格式、审计、查看归 [Dataset Tools](../src/data/dataset_tools/README.md)；项目传输入口归 [Collection 工具](../scripts/collection/)，参数见[导出配置](../configs/robots/g1/export.yaml) |

## 扩展时保持的边界

- 策略专属预处理和动作解码放在策略适配层；公共状态机和设备 I/O 不按检查点复制。
- WBC 策略显式提供本步期望根姿态，公共 Core 统一做姿态偏差保护与阻尼切换；急停后可手动重新进入 FixStand，其关节准备与保持阶段不做姿态偏差保护，进入速度或跟踪策略后恢复检查。跟踪策略必须复用实际采样帧，不能把当前实测姿态当作保护目标。接口与配置见 [WBC 说明](../src/control/wbc/README.md#shared-orientation-protection)。
- 仿真使用共享机器人资产的惯量和力矩限幅，公共 Simulator 对所有策略使用相同的隐式 PD 积分；策略配置不选择或覆盖机器人动力学。
- Workbench 负责选择配置和管理任务，不在网页后端实现模型计算或设备协议。
- 运行默认值、模板和本机参数按[配置说明](../configs/README.md)管理；不修改安装生成副本来代替源码修复。
- 共享模型资产归 `src/core/description`；模型导入与动作转换归 [WBC 工具](../src/control/wbc/scripts/README.md)，项目级脚本归 [scripts](../scripts/README.md)。
- `robot_common` 只收实际共用的基础代码（包括消息边界、旋转和文件校验）；录制归 `robot_recorder`，离线审计和导出归 `robot_dataset_tools`，G1/Revo2 模型契约归 `robot_description`；策略适配、仿真物理、消息定义、模型资产仍归各模块。Unitree 相关实现归 `robot_unitree`：通用传输、服务与具体型号适配分层；`unitree_hg` 保留独立包名与消息身份。
- 控制与物理计算走原生 C++ 路径；Viewer 和离线 Python 工具按现有入口运行。
- 修改消息或数据流时一起追踪发布者、消费者和录制配置；同名 topic 不代表 ROS 消息类型兼容。

## 机器人与运行实例

机器人身体契约由 `robot_description/body.hpp` 提供：关节顺序、电机编号、根节点、
模型资源标识、上下肢分组与可用能力。G1 身体有 29 个关节。Revo2 装配单独声明手部设备、映射和资产。

公共关节缓冲按机型布局确定长度。旧模型的 29 维默认值也是内联容量，更大布局使用可复用的动态存储。
仿真 ZMQ 按本地关节数分配收发缓冲，拒绝异常长度。现有报文没有关节名，两个端点须加载相同的布局。
策略张量顺序通过具名关节映射连接机器人顺序，
相同数量不能证明兼容。边界检查机器人身份、资产、数量与顺序；禁止静默截断动作。
G1 保留既有 I/O 协议。HG 辅助进程校验 [IPC 版本](../src/hardware/unitree/transport/include/robot_unitree/transport/hg_ipc.hpp)、机器人身份和布局数量，按厂商协议保留 35 个电机槽，
按选定型号映射电机，未配置的电机保持禁用。

`configs/robots/<robot>/robot.yaml` 组合机器人、Reference、Retarget、WBC 与实例端口。
`scripts/runtime.py` 在子进程环境选择实例，不修改全局机器人型号。
Workbench 从注册表读取已安装机型，一个机型对应零个或多个可选手部。环境中的型号及手部仅作首次默认值。
停止模块后可切换，配置与任务状态按装配和目标保存，子进程显式继承所选型号。
切换型号保留实例的 ROS 域、网卡与端口；需要同时运行多个机器人时使用独立实例。
并发实例分别配置 ROS 域、端口和状态目录；XR、相机等生产者也必须属于对应 ROS 域。
物理 DDS 的网卡与域按设备实际配置，ROS 域隔离不替代物理设备选择。
算法与策略仍通过各自的配置和工厂组合，能力不足时不提供对应入口。

## Reference Motion

[Reference](../src/motion/reference/README.md) 是工作台统一的参考生成入口，ROS 包名 `robot_reference`。
`src/motion/reference/src/core` 负责最终输出历史、模式/时间轴与过渡；
Retarget 和 Planner 后端由各自的模块或独立插件提供。
它们在同一 C++ 主进程内按需计算。Retarget 管理自身输入和求解状态，Planner 独立维护规划历史。
混合模式从 Retarget 的机器人参考读取腰臂关节和骨盆俯仰角。骨盆绕共轴双髋前倾，双髋俯仰反向补偿，
保持 Planner 的双腿世界位姿，其余腿关节不变。发布时将偏移应用于当前 Planner 帧，人体参考短暂缺失时保持上身和髋部偏移。
从 Retarget 进入 Planner 或 Hybrid 时，Planner 用自身初始姿态填充历史，只对齐水平位置和航向。
Planner 与 Hybrid 互切沿用同一段步态和预测队列。已采用的规划帧在过渡和上身融合前取出，单独写入规划历史。
最终输出历史记录实际发布姿态。未采用的未来预测另存。
WBC 的参考缓存仍服务消费者采样，不与生成端共用可变状态。

`src/motion/reference/python/robot_reference` 按需提供独立 Python 推理 worker 和观测缓存，
模型适配负责图像/实测状态/任务预处理及动作解码，C++ 统一采样、过渡与发布。
远端 VLA 使用独立服务。推理模式使用站姿初始化，启动不需要 Planner 模型。

正常模式切换保留 session、sequence 和时间连续性；Workbench 与 PICO 都只提交模式请求，
无需停止 WBC、相机或采集。更换资产/算法配置仍走停止后的配置生命周期。
人体参考仅在有真实人体输入时产生，录制/导出继续视为可选；模式状态随参考一起录制。
