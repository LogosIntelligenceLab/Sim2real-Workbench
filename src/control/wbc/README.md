# 全身控制器（WBC）

`robot_wbc` 在 C++ 节点中以 50 Hz 运行控制状态机和 ONNX 推理。
[Reference](../../motion/reference/README.md) 发布机器人或人体参考。WBC 读取实测状态，
输出 `RobotAction`、`ControlStatus`，并按所选手部装配发布 `HandCommand`。
`inline` 通过机型描述选用 Unitree I/O 子进程或独立安装的 RobotIO 驱动。WBC 发布实测
`/robot/state`、最终提交的 `/robot/action` 和 `/control/status`。仿真通过 ZMQ 连接
MuJoCo，由仿真器发布 `/sim/robot/state`，WBC 动作与状态话题同样使用 `/sim` 前缀。

## 关节布局与通信

控制器使用[机型包](../../core/description/README.md)中有序的 `joints`，不设统一关节数上限。
构造策略、驱动、参考和命令时，应按当前布局初始化每个数组，使用前核对机型、顺序和数量。
`JointValues(count)` 支持运行时尺寸。默认构造保留历史 G1 模型的 29 个元素，供原有固定张量代码使用。
`JointValues` 可以持有动态存储，禁止用 `memcpy` 或直接传输对象内存来序列化。

仿真器和控制器根据同一个[报文长度定义](../../core/common/include/common/joint_packets.hpp)
初始化 ZMQ 缓冲，输入数据的关节数和报文长度都必须精确匹配。
长度受传输协议、可用内存和运行时节拍约束。固定形状模型和设备提供方仍必须拒绝不兼容的机型。
[仿真测试](../../simulation/simulator/test/large_layout_test.py)使用 256 个关节，在 MuJoCo 中验证最后一个关节的力矩。

RobotIO 驱动与外部策略的 C++ ABI 均为第 2 版。升级时请重新编译插件并安装新版注册资源。
驱动沿用公开注册宏。外部策略改用 `sim2real_wbc_create_v2`，接收本次机型 ID 和完整关节名。
旧版动态库与新版关节对象布局不兼容，宿主会拒绝加载。

## 模型与配置安装

在仓库根目录执行 `./install.sh wbc` 可独立安装控制器、策略、仿真通信与 RobotIO 驱动接口。
独立厂商包在此基础上构建，无需 Unitree SDK。
在干净工作区运行 `./install.sh wbc --tests`，加载 `source .env` 后执行
`.venv/bin/python scripts/test/install_profile_test.py wbc`，可检查安装范围、控制保护、参考缓冲与 ZMQ 通信。
手指映射由动作生成模块处理，WBC 接收参考动作并发送手部指令。单独安装 WBC 无需手部映射或 IK 包。
需要本地 MuJoCo 和工作台时使用 `./install.sh simulation`，连接 Unitree 设备时使用
`./install.sh full`。各组合支持 `--tests`，详见[开发约定](../../../docs/development.md)。
按[Unitree 构建选项](../../hardware/unitree/README.md#构建与检查)可限制真机型号。`wbc_node --describe`
的 `unitree_models` 列出本次编译启用的宇树型号，`robot_drivers` 列出已注册的外部驱动，
`hardware_models` 列出可匹配到适配器的机型。列表只表示已注册，加载和通信需要分别验证。
缺少对应真机适配时，`--robot-io inline --check` 会报告
`missing_runtime`，该机型的仿真仍可用。构建不需要权重。运行前，按[模型导入与校验说明](scripts/README.md#g1-控制预设)准备
Velocity 和所选跟踪策略。Velocity 须从已有授权包导入。

| G1 预设 | 输入 | 说明 |
| --- | --- | --- |
| [MimicLite v1.1](../../../configs/robots/g1/wbc/mimiclite_v1_1.yaml) | `/robot/reference` | 默认预设 |
| [Humaniom-WBC v1.0](../../../configs/robots/g1/wbc/humaniom.yaml) | `/robot/reference` | [G1 v1.0 部署包](scripts/README.md#humaniom-wbc)，Dense + FK，Relocate |
| [SONIC v1.1](../../../configs/robots/g1/wbc/sonic_v1_1.yaml) | `/robot/reference` | G1 编码器，支持重定向跟踪，未声明 Planner 兼容性 |
| [Anchor 1](../../../configs/robots/g1/wbc/anchor_1.yaml) | `/robot/reference` | 五点目标 |
| [ScaleBFM XL](../../../configs/robots/g1/wbc/scalebfm.yaml) | `/robot/reference` | 全身模式 7 |

两个启动脚本优先使用 `--config`，其次读取当前装配或机型的 `wbc_config`。G1 未指定配置时使用 MimicLite v1.1。
显式指定的配置缺失或无效时会报错。
G1 默认带 Revo2。用 `--hand ID` 选择该机器人注册的手部，用 `--hand none` 或 `--body-only` 仅控制身体。
未提供控制预设的外部机型，需要用 `--robot ID` 或 `SIM2REAL_ROBOT` 选择机型并传入自备的 `--config FILE`。
机型、具名关节、张量形状和时间窗口都须符合该部署包的契约。参见[机型布局](../../core/description/include/robot_description/body.hpp)。

WBC、Reference 和仿真器应选择同一装配。WBC 核对参考的 `asset`，只为已安装的侧发布
`/hand/left/command` 或 `/hand/right/command`，仿真话题加 `/sim` 前缀。

`--check` 可以离线运行。选择带手的真机装配时，`--check-live` 和启动流程等待至多 3 秒，
检查已配置侧的 capabilities、status、state 发布者、设备身份、心跳、位置控制能力与关节顺序。
运行时 ROS 线程按服务公布的有效位置范围限制目标。任何已选侧失联、连接标识变化或校验失败，
本次 WBC 停止向所有手发送目标，身体控制继续独立运行。恢复连接后需重新启动 WBC。
离线联调使用 `scripts/test/external_robot.sh`，覆盖无手、左手双关节、限位与设备退出。
双手可有不同的关节数量、顺序和上下限。跟踪时，某侧参考缺失、顺序错误或超出允许范围，
该侧保持上次有效目标。进入被动模式后停止发送手部命令。仿真器连续 300 ms 未收到有效命令时，
以当前实测角度为保持目标。真机的失联保护由对应手部驱动实现。

配置内的 `policy_config` 相对于该 YAML 所在目录解析。模型、参数、来源和 SHA256
清单保存在 `checkpoints/`。使用新目录保存自定义模型，避免覆盖已发布的文件。
工作区安装将 WBC 配置目录链接到源码，按真实文件目录解析相对路径。[新增配置](../../../configs/README.md#新增策略配置)后即可在 Workbench 选择，无需重建。根节点的 `allowed_targets` 与每个策略允许的目标取交集。
只补充模型文件时无需重建。若要发现依赖这些权重的 CTest，请重新配置 CMake。
`WBC_BUNDLE_CHECKPOINTS` 默认关闭，打开后会复制整个本机模型目录，分发前须检查其内容和授权。

### 按需构建跟踪策略

Velocity 和 MimicLite 随控制器构建。Sparse、Humaniom-WBC、SONIC、Anchor 和 ScaleBFM 默认开启，各自支持单独关闭。
在已执行 `./install.sh wbc` 的工作区中，可以复用已安装的公共库，另建一个只含基础策略的
WBC 安装目录。切换策略组合时使用新安装目录，避免残留上次安装的文件。

```bash
source .env
SIM2REAL_WITH_UNITREE=0 .venv/bin/colcon build --base-paths src/control/wbc \
  --build-base out/wbc-min/build --install-base out/wbc-min/install \
  --cmake-args -DSIM2REAL_WITH_UNITREE=OFF -DCMAKE_BUILD_TYPE=Release \
    -DWBC_WITH_SPARSE=OFF -DWBC_WITH_HUMANIOM=OFF -DWBC_WITH_SONIC=OFF -DWBC_WITH_ANCHOR=OFF -DWBC_WITH_SCALEBFM=OFF \
    -DPython3_EXECUTABLE="$PWD/.venv/bin/python" -DBUILD_TESTING=ON
out/wbc-min/install/robot_wbc/lib/robot_wbc/wbc_node --describe
ctest --test-dir out/wbc-min/build/robot_wbc --output-on-failure
```

被关闭的内置策略不会出现在 `--describe` 中，Workbench 自动过滤使用这些后端的配置。
显式选择未编译的后端会返回配置错误，外部插件不得占用内置后端的名字。

## 策略接口与预检

```bash
export SIM2REAL_ROBOT_INTERFACE=lo
scripts/simulator_wbc.sh --describe
scripts/simulator_wbc.sh --config configs/robots/g1/wbc/mimiclite_v1_1.yaml --describe
scripts/simulator_wbc.sh --body-only --check --json
```

- `--describe` 列出后端，指定配置时还会报告所选策略、参考类型、状态与设备兼容性。
  后端条目的 `reference_kinds` 列出参考类型，`motion_override` 标记仿真动作文件支持。
  `planner_backends` 给出兼容的规划器 ID，`["*"]` 表示接受任意规划器，空列表表示不接入。
  指定配置后以顶层的 `reference_kind` 和 `planner_backends` 为准。
  查询不会加载模型或插件。使用 `--check --json` 校验模型、创建策略并执行离线推理。
  自动化调用同时检查退出码、`schema_version`、`ready`、`realtime` 和 `issues`。
- `scripts/wbc.sh` 默认执行真机配置的离线检查。`--check-live` 还检查网卡或驱动的本地接口条件，以及要求的实时调度权限。
  [I/O 注册表](src/io/registry.hpp)区分内置控制器与外部驱动。仅内置机型提供
  `startup_driver`，通过实时预检后才会调用对应模块的准备脚本。
  [宇树准备脚本](../../hardware/unitree/prepare_control.sh)先探测 LowState，再释放原有控制。
  外部 RobotIO 自行完成探测、接管和退出。更换手部不会改变本体的启动流程。
  **`--run` 会接管设备并发送低层控制命令**。真机仅允许一个命令发送者，
  请遵循[运行与排障](../../../docs/operations.md)中的预检与本机禁用标记。
- 策略配置中，`backend` 选择[后端](src/policies/registry.hpp)，`role` 取
  `velocity` 或 `tracking`。`flow.reference_policy` 选择唯一跟踪实例，
  `flow.states.<状态名>.policy` 将状态绑定到实例。跟踪策略使用 `motion_backend: ros`。
- 上游文件回放与实时输入均使用 Reference 消息。仿真也支持为 SONIC 或 Anchor
  传入 `--motion-file`。G1 运动文件由[转换脚本](scripts/convert/sonic_motion.py)
  生成，文件头为 `g1_motion_v1`，按 50 Hz 和 G1 硬件关节顺序读取。
  仍可读取同为 71 列的旧版动作文件，无需重新转换。
- 新的跟踪策略可按[独立 ament 包示例](examples/demo_tracker/README.md)编译和安装。
  [策略运行时](src/policies/policy_runtime.cpp)在初始化时加载插件。插件只读取参考并生成命令，
  [Core](src/core/core.cpp)统一管理准入、切换和保护。预检和运行都会执行本地共享库代码，请只安装可信包。

### 外部策略接入真机

外部跟踪策略默认仅用于仿真。接入真机前，插件作者要声明兼容范围并在代码中校验部署参数，
部署者也要在配置中显式启用真机。[demo_tracker](examples/demo_tracker/) 是仿真用的参考透传示例，
不提供平衡能力，也没有真机接口。

1. 插件包通过 `ament_index_register_resource(robot_wbc_policy CONTENT_FILE hardware.json)`
   发布兼容列表。每个条目指定机型、参考资产和完整有序身体关节名。更换手部导致参考资产改变时，
   要为验证过的组合分别声明。仅包含 `2` 的旧注册文件继续只允许仿真。
   下面是[双关节内存回环测试](test/inline_policy_test.py)使用的声明。

   ```json
   {
     "abi_version": 2,
     "hardware": [{
       "robot": "demo_bot",
       "asset": "demo_bot_2dof",
       "joint_names": ["hip_joint", "knee_joint"]
     }]
   }
   ```

2. 在 `sim2real_wbc_create_v2` 之外，导出符合 [AllowInlineV2](include/wbc/policy_extension.hpp)
   的函数。宿主在创建策略前传入已经过摘要校验的参数文件路径、机型及关节顺序、实际参考资产和
   RobotIO 驱动 ID。插件必须核对模型、依赖文件、参数与设备的兼容性，仅在匹配时返回真。
   这里禁止打开设备或下发命令。

   ```cpp
   extern "C" bool sim2real_wbc_allow_inline_v2(const char* policy_yaml, const wbc::PolicyLayout* layout,
                                            const char* reference_asset, const char* driver);
   ```

3. 在 WBC YAML 的 `policies.<实例名>` 下设置 `allowed_targets: [simulator, robot]`。
   若只允许真机，填写 `[robot]`。省略该项时外部策略只允许 `simulator`，内置策略保留原有目标。
   配置内所有策略都必须允许所选目标。外部真机策略须启用姿态保护，禁止仿真输入与动作文件覆盖。

`--describe` 的后端字段 `hardware_robots` 只列出本机装有驱动且有兼容装配的机型。
带配置查询时，`simulation_only` 与 `simulation_supported` 按实际装配和配置计算。
这些静态信息不能代替预检。真机 `--check`、`--check-live` 与实际启动都会检查插件授权，
用独立策略实例离线执行一次采样与推理，验证输出维度、有限值、非负增益与姿态。

外部策略在真机上跟踪时要求有连续参考，仿真可通过 `require_live_reference: true` 启用相同的检查。
切入前需要同一流的至少两帧。每次 `step` 须同步成功调用 `ReferenceReader::sample`，
并通过 `safety_orientation()` 返回本步使用的参考姿态。换流、100 ms 没有新帧、采样失败、
推理异常或无效命令会使宿主退回被动阻尼。离线检查不能验证平衡、关节限位或实时性能，
接入设备前仍须验证策略和驱动各自的保护措施。

## 增加 RobotIO 驱动

[两关节示例包](../../hardware/examples/demo_bot/)演示无硬件的独立驱动、语音程序和
由源码生成的 ONNX 测试策略。它只在内存中积分关节位移，不连接物理设备。
使用已经安装 `robot_wbc` 的工作区，在仓库根目录执行以下命令。
生成器默认通过 uv 运行。也可将 `DEMO_ONNX_PYTHON` 指向已安装 `onnx` 的解释器。

```bash
source .env
demo="$PWD/out/demo_bot"
.venv/bin/colcon --log-base "$demo/log" build --base-paths src/hardware/examples/demo_bot \
  --build-base "$demo/build" --install-base "$demo/install" \
  --cmake-args -DPython3_EXECUTABLE="$PWD/.venv/bin/python" \
  -DDEMO_ONNX_PYTHON="$DEMO_ONNX_PYTHON"
source "$demo/install/local_setup.bash"
export SIM2REAL_ROBOT=demo_bot SIM2REAL_ROBOT_INTERFACE=lo
ros2 run demo_bot demo_probe
scripts/wbc.sh --check-live --json
scripts/simulator_wbc.sh --check --json
.venv/bin/python src/control/wbc/test/driver_integration_test.py
.venv/bin/python src/control/wbc/test/inline_policy_test.py
```

[离线测试](test/driver_integration_test.py)在 ROS 域 192 的回环接口上检查被动状态、
站立、拒绝无参考的跟踪请求、二关节跟踪、退回被动状态和语音。示例先仅运行身体，
再通过 `--hand two_axis` 挂载[两轴左手](../../hardware/examples/demo_bot/two_axis.json)，
检查单侧输出、负角度目标与异常参考的保持行为。运行测试前请确认此域空闲。

1. 在独立 ROS 包里按[示例](../../hardware/examples/demo_bot/CMakeLists.txt)安装 `robot.json`，
   其中 `driver` 对应唯一驱动 ID，`wbc_config` 指向包内的 WBC 配置。
   使用 `find_package(robot_wbc REQUIRED)` 和 `add_library(my_adapter MODULE driver.cpp)`，
   调用 `robot_wbc_register_driver(my_driver my_adapter)` 安装模块，在单个 C++ 文件全局使用
   `ROBOT_WBC_REGISTER_DRIVER("my_driver", MyDriver)`。驱动需与宿主具有兼容的 C++17 ABI。
2. 实现 [RobotDriver](include/wbc/driver.hpp)。构造、`configure` 及 `check_interface` 只做本机检查。
   `--check` 会加载驱动、核对配置和离线推理，`--check-live` 额外调用 `check_interface`。
   设备身份、关节顺序、时序、限位及控制语义不符时须拒绝。硬件 SDK、协议与物理单位换算保留在驱动包内。
3. 实际运行时，`probe` 只读获取设备身份和有序关节名。独立 SDK 进程可报告受控的发送线程 ID。
   [会话层](include/wbc/driver_session.hpp)核对身份和顺序，要求的实时调度验证通过后调用
   `acquire`。驱动负责独占接管和启用设备端看门狗，`stop` 要能清理部分连接并幂等地释放控制权。
4. 每次读取仅返回新的实测关节角、角速度、基座姿态与角速度。角度使用 rad，姿态使用
   WXYZ 单位四元数。可用时提供单调递增的设备 tick，驱动负责处理计数器回绕。
   无新帧返回 `std::nullopt`。每份新反馈最多允许一次写入。主机拒绝非有限数、不匹配的关节数量以及
   过期或已用于写入的反馈。连续 100 ms 无新反馈时会话报错。驱动必须有独立的失联保护，即使宿主挂起或退出也能停止发送。
5. 目前控制器以 50 Hz 输出关节目标角、目标角速度、前馈力矩、`kp` 与 `kd`。
   设备只支持其他模式时，需要匹配的控制器与接口，禁止直接忽略命令字段。非 G1 机型可接入外部跟踪策略，
   也可使用符合自身布局的 MimicLite 模型。MimicLite 模型须声明 `deployment.robot` 和 `deployment.outputs`。
   跟踪状态要求收到实际参考。示例仅演示数据流，没有训练过的平衡能力。

## 增加策略实现

[策略接口](include/wbc/core.hpp)定义切入检查、推理、暂停与姿态保护目标。
[策略目录](src/policies/)中的每个内置后端独立维护模型实现与 `adapter.cpp`。
增加内置策略时，按[工厂接口](src/policies/factory.hpp)声明附加模型文件、参考缓冲和构造方法，
在[注册表](src/policies/registry.hpp)声明兼容性，并在 [CMake](CMakeLists.txt) 中接入源码和测试。
例如 [MimicLite](src/policies/mimiclite/adapter.cpp) 会读取模型约定的参考窗口，检查机型并运行离线推理。
统一运行时校验文件和摘要，在进入控制循环前创建策略，持有参考源直至策略销毁。

[控制核心](src/core/)、[姿态保护](src/safety/)、[机器人 I/O](src/io/) 和[参考缓存](src/reference/)
由所有策略共用。策略只负责生成关节目标和本步期望根姿态。设备通信、控制状态切换和保护由宿主执行。

## Shared orientation protection

G1 从 Passive 阻尼开始，经 X+Y 进入 FixStand，待关节准备完成后用 B+Y 切到
Velocity，再按 A+B 进入跟踪。B+Y 返回 Velocity，四个面键同时按下再释放可回到
Passive。右 Grip 组合键留给 Reference。Web 和手柄共用同一状态机。
FixStand 只进行关节位置准备和保持，需要物理支撑，无法自行保持平衡。

[姿态保护](src/safety/safety.cpp)对比实测和目标根坐标系中的重力方向，忽略世界航向。
Velocity 期望直立。跟踪策略提供本步实际使用的参考根姿态，暂停时保持最后有效目标。
默认误差超过 1.0 rad 并持续 0.1 秒会触发阻尼。缺失或无效的保护姿态会立即触发阻尼。
策略间切换保留确认计时。显式重新进入 FixStand 会复位锁存，关节准备和保持期间
暂停跟踪姿态保护，进入控制策略后恢复。

## 模型验证

从仓库根目录加载环境。以下脚本使用本机 ROS 域 207 与独立仿真端口，逐个执行。
MimicLite 在参考断流时沿用末帧并继续处理实测反馈。
Sparse 后端和 Humaniom-WBC 共用 [Relocate 实现](src/policies/relocate/relocate.cpp)。Sparse 后端使用五点位姿指令，Humaniom-WBC 使用稠密关节指令。两者都将最新样本对齐到 80 ms 前瞻窗口的末端。进入跟踪前必须有有效参考。参考过期时先保持上一个窗口，随后保持末帧并继续使用实测反馈。更换数据流时重置历史。
可选 `require_live_reference: true` 要求切入前已收到发布的参考。

```bash
source .env
.venv/bin/python src/control/wbc/test/native_sim_runtime.py --body-only --free-root --assert-upright --reference-dropout
```

要同时验证 Retarget 和 MCAP 录制，运行以下命令。测试使用合成的 PICO 输入，
按[仿真模板](../../../configs/robots/g1/recorder.yaml)校验话题和消息正文。
`--input-source` 只选择录制器话题，默认 `vr`。选择 `body` 还需在同一隔离域发布[标准人体数据](../../motion/human_input/README.md)。

```bash
.venv/bin/python src/control/wbc/test/native_sim_runtime.py --body-only --with-retarget --with-recorder
```

SONIC 的 G1 编码器每五个控制步采样一次，窗口为十帧。
[步行仿真](scripts/README.md#原生-g1-无辅助步行仿真)使用发布方的机器人参考。
[导入工具](scripts/import/sonic_models.py)会用原始编码器核对分支提取后的数值。

### Anchor 1 release v0

[Anchor](scripts/README.md#anchor-1) 的机器人参考模式用发布包的运动学模型计算骨盆、双腕和双踝五点目标。
参考延迟 100 ms，使用当前与未来三帧及上一帧锚点。默认 `error_source: reference`，
可选 `reconstructed`。缺少完整窗口时保持实测关节位置，恢复时重新填充历史并对齐朝向。
[导入工具](scripts/import/anchor.py)会用发布包中的原始数值夹具检查编码器和解码器。

### ScaleBFM XL

[ScaleBFM](scripts/README.md#scalebfm-xl) 从当前时刻前 160 ms 开始采样六帧，
以当前参考骨盆位置为原点，无需绝对根位置。完整窗口到达前拒绝切入，失流后保持实测位置。
恢复时按实测姿态回填历史并重新对齐朝向。[导出工具](scripts/import/scalebfm.py)在 CPU 上比较原始 PyTorch 模型和 ONNX 输出。
