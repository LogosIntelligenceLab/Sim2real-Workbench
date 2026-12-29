# Reference Motion

`robot_reference` 负责统一生成 `/robot/reference`。
一个 C++ 主进程负责 50 Hz 发布、最终输出历史、模式接管、过渡、暂停与 Viewer。
稳定 Retarget 模式仅在新人体结果到达时更新预览，避免把同一姿态重复渲染到 50 Hz。
预览 FPS 和新鲜度使用人体求解结果的频率与时间，ROS 参考仍保持 50 Hz。
Retarget 和 Planner 后端在进程内的工作线程计算。可选 Python worker 负责自定义
模型适配，通过本机 ZMQ 返回候选轨迹，不直接发布机器人参考。

## 按依赖选择运行方式

按需安装独立的[人体输入](../human_input/README.md)、[Retarget](../retarget/README.md)
或 [Planner](../planner/README.md)。需要统一发布，使用 `./install.sh reference` 构建这三个包和本包。
`reference` 组合支持 GMR 和机器人轨迹回放。加 `--with-onnx` 可构建 [SMR](../retarget/README.md#smr) 和已准备好权重的 MotionPlanner，使用 UMR 时加 `--with-umr`。
省略安装组合名时使用 `default`，已包含 Reference 和 SMR 插件。
独立 VLA 插件只依赖公共接口。`simulation` 与 `full` 还启用 Python worker 和内置 G1 远端协议。
直接用 colcon 构建精简版时，将环境变量 `SIM2REAL_WITH_VLA` 和 `SIM2REAL_WITH_PYTHON_BACKEND` 设为 0，
并传入同名 CMake 开关 `OFF`。硬件开关与依赖见[开发约定](../../../docs/development.md#按需安装)。

以下两个主 Reference 示例仍使用 MuJoCo 做模型或关节限位校验，都无需推理权重。

```bash
source .env
scripts/reference.sh --describe
scripts/reference.sh --body-only --initial-mode planner --planner-only \
  --planner-config "$PWD/src/motion/planner/examples/g1/replay.yaml" \
  --target simulator --no-viewer --no-voice-prompts --check
scripts/reference.sh --input-source file --human-file "$PWD/src/motion/reference/examples/g1/human_standing.json" \
  --retarget-config "$PWD/configs/robots/g1/retarget/gmr.json" --body-only \
  --target simulator --initial-mode retarget --no-viewer --no-voice-prompts --check
```

`--describe` 输出 JSON。字段 `planner`、`retarget`、`vla_backends` 列出内置和安装前缀中注册的后端 ID。
枚举不调用插件构造函数。`vla` 表示至少发现一个协议，`python` 表示编译了 Python 适配器。
输入话题、控制器能力、混合求解和资产位置由模块提供。
配置和资产能否加载由 `--check` 验证，这两个命令均不创建 ROS 发布者。
要验证实际发布，请先选定与真机隔离的域，例如
`export ROS_DOMAIN_ID=195 ROS_LOCALHOST_ONLY=1`。每次只运行一个示例，将
`--check` 改为 `--output-namespace /preview`，订阅 `/preview/robot/reference`。
未指定输出命名空间时，即使使用 `--target simulator`，主节点仍发布 `/robot/reference`。

- `--initial-mode planner --planner-only` 启用独立回放。该模式不创建人体管线、
  不读取 Retarget 配置、不发布 `/robot/body`、不支持运行中切到其他模式。
  Workbench 从 [Planner 预设](../planner/examples/g1/replay.yaml) 读取同名字段并传入该参数。
  示例用固定命令与合成站姿，轨迹结束后主节点保持最后有效参考。
- [human_standing.json](examples/g1/human_standing.json) 提供合成的人体站姿。
  文件输入用于仿真中的纯身体 Retarget，使用 50 Hz、标准骨架的 GMR 或兼容外部后端。
  每帧是按
  [human_input::names](../human_input/include/human_input/sample.hpp) 排列的 24 组
  `[x,y,z,qx,qy,qz,qw]`，位置单位为米，右手 Z 向上世界坐标，旋转是世界系绝对旋转。
  文件须使用 `human_body_z_up_v1`、50 Hz、完整关节名，包含 1 至 6000 帧，至多 16 MiB。
  `loop` 默认为 false，暂停时停止推进帧号，文件结束后停止供给新样本。
  最初约 0.5 秒用于自动估计身高，短片段可传 `--actual-human-height 1.8`。
  运行时还发布同一输出命名空间下的 `/robot/body`。

### 扩展接口

- 人体输入的公共结构是 [HumanSample](../human_input/include/human_input/sample.hpp)。
  `robot_human_input::input` 仅依赖 Eigen 和 JSON。PICO 适配器负责 Unity 坐标转换和缓冲。
  标准 ROS 人体输入直接提供右手 Z 向上的世界系骨架和可选手指姿态。
  两条路径共享流身份、序号、时效管理和后续标定。接入新设备见[人体输入](../human_input/README.md)。
  离线数据可直接按上述文件契约导入。
- Retarget 实现 [Retargeter](../retarget/include/retarget/retargeter.hpp) 的求解、
  高度标定、种子和元数据接口，在[独立包中注册](../retarget/README.md#接入独立-retarget-后端)。
  后端接收已对齐的 `InputFrame`，由公共管线处理时间、暂停、校准和发布。
- Planner 实现 [Planner](../planner/include/planner/planner.hpp)，在[独立包中注册](../planner/README.md#扩展-planner)。
  `step(advance=false)` 须提供合法初始姿态。带历史的后端使用 `predict`。
  预测帧先进入候选队列。Planner 单独维护已采用的规划帧，公共历史只记录实际发布帧。
- `reference_core` 只管理 [Frame 和 Record](../planner/include/planner/frame.hpp)、姿态计算、
  历史和会话。Planner 回放、VLA 输入输出各有独立 CMake 目标。
  外部插件无需修改宿主代码。只加载可信前缀，插件与宿主使用兼容的 C++ 工具链和接口头文件。
  新装插件后重新加载环境并重启 Reference。不要从后端另起参考发布者。

启用 `BUILD_TESTING` 后可用
`ctest --test-dir build/robot_reference -R '^reference_source_profiles$' --output-on-failure`
验证上述两条路径、发布者和订阅者数量、非法输入拒绝和运行时元数据。

## 构建与启动

[scripts/reference.sh](../../../scripts/reference.sh) 是统一启动入口。默认配置为
[configs/robots/g1/reference.yaml](../../../configs/robots/g1/reference.yaml)，选用 G1 GMR。
`--robot ID` 选择机型，`--hand ID` 选择已注册的手部装配。`--hand none` 与 `--body-only` 都选择本体。
未指定手部时沿用机型默认值，G1 默认 Revo2。`--retarget-hands` 保留旧行为，要求机型具备默认手部。
`--no-viewer` 和 `--no-voice-prompts` 分别关闭预览与语音。装配没有整装模型时使用 `--no-viewer`。
人体输入与手部算法的配对见 [Retarget 更换手部](../retarget/README.md#更换手部)。
`--retarget-config` 和 `--planner-config` 可分别覆盖[人体后端](../retarget/README.md)和
[规划器](../planner/README.md)。更新模型和资产后需重新启动 Reference。

```bash
source .env
scripts/reference.sh --target simulator --body-only --check
scripts/reference.sh --target simulator --body-only --no-voice-prompts --output-namespace /preview
```

[PICO SMPL 人体预览](../human_input/README.md#人体预览)由人体输入包提供，可独立于 Reference 使用。

### PICO 输入缓冲与断流保持

[G1 预设](../../../configs/robots/g1/reference.yaml)默认以 50 Hz 求解并发布。
`pico_buffer.enabled: true` 保留校验和断流保护，`latest_frame: true` 让求解线程每次取最新有效身体帧。
只保留一个候选，不重复求解。接收时间超过 100 ms 的帧不参与求解。
扳机使用同一来源、时间不晚于身体且相差不超过 100 ms 的最近手柄帧，缺失时保持原抓握。
状态中 `delay_ms` 为 0。按钮命令独立处理。

关闭或省略 `latest_frame` 时按设备时间插值，位置用线性插值，旋转用最短路径 SLERP。
`delay_ms` 可设 40–500 ms，G1 回退值为 40 ms。
插值时用最近一秒的最小接收时间差估计 SDK 时钟偏移，播放后每秒最多修正 50 ms。
`enabled: false` 会绕开整个缓冲和断流保护。标准人体和文件输入不使用 PICO 缓冲。

统一 Reference 的 VR 输入可在 Retarget 配置中指定 `pico_solve_lead_ms`，仅支持 50 Hz 和 (0, 20] ms。
[G1 UMR](../../../configs/robots/g1/retarget/umr.json) 设为 20，每次读取上一份结果和状态快照后立即通知后台求解。
设为 18 时，后台在发布节拍开始 2 ms 后取样。未完成时沿用已有结果，待处理请求只保留最新一次。
此参数不影响独立节点或 WBC 的策略窗口。

身体缺帧时保持最后成功的身体与抓握目标。G1 开启 `direct_resume`，同一来源的短暂缺帧可直接接续。
`/robot/body` 的 `configuration_json.pico_interpolation` 描述当前求解帧。
异步发布可能跳过恢复瞬间，`pico_last_resume` 单独保留同一输入流最近一次成功直接恢复的记录，
用 `source_stream_id` 与 `solve_tick_ns` 区分恢复事件。
关闭此选项时，插值模式先补足 20 ms 余量，默认用 300 ms 五次权重恢复，按速度限制延长过渡。
开启 `auto_resume_after_outage` 时，PICO 换流、SDK 时钟跳变、时钟来源切换或身体时间戳回退
都会清除旧输入，重建时间基准，自动对齐到最后成功的目标。最新帧模式在下一次求解直接使用最新有效帧。
上述重置、断流达 250 ms 或人体变化超过 0.25 m 或 45 度时，重新对齐会去掉中断期间的水平平移和转身。
若重新对齐后的姿态差仍超过阈值，或未启用直接接续，在目标坐标系用 500 ms 过渡。
`auto_resume_after_outage: false` 时，已有成功目标后发生换流、时钟重置或断流后姿态大幅变化需要人工恢复。
主动暂停或已有成功目标后求解失败时，重连不会解除暂停或人工恢复要求。按右摇杆或提交
`{"paused": false}` 可平滑恢复。

`/reference/status.pico_buffer`（仿真为 `/sim/reference/status`）报告 `phase`、
`manual_resume_required`、`underflow_ticks/events`、`inbox_dropped`、`queued_frames`
及使用的时钟。`outage_refills` 统计长断流重建时间段的次数，`reanchor_pending` 表示等待新输入重新对齐。
`sample_input_age_ms` 是最近有效采样所用数据从主机接收到求解采样的年龄，不代表保持姿态的年龄。
`clock_offset_error_ms` 是当前时钟偏移相对窗口估计的剩余误差。不能将它们当作机器人端到端延迟。
`manual_resume_required` 不等同于用户主动暂停，重复发送“恢复”仍有效。
默认语音仅在锁定为需要人工恢复时播报一次“已中断。”。按右摇杆或提交恢复命令时
播报“已恢复。”，重复恢复请求不重复播报。短暂缓冲不足及自动恢复保持静音，
主动暂停/恢复保留原有语音。`--no-voice-prompts` 同时关闭这些语音。
原始 `/pico/*` 和录制不改变。`HumanBodyReference.configuration_json.pico_interpolation`
保留插值两端原始序号、接收时间、目标时间、权重和恢复信息。其 `source_*` 指向下端真实帧，
不能把合成姿态当作单帧原始观测。SDK 包时间戳为零时明确降级到主机接收时间，
此模式不能恢复集中到包前的均匀采样时间。SDK 包时间也不等同于经验证的人体采样时间。

## 模式与历史

默认先启动 Retarget。`--initial-mode planner` 可直接启动 Planner。
支持模式切换的实时会话会在启动时尝试加载所选 Planner，完成初始化后才发布就绪状态。
`reference.yaml` 中的 `planner_startup_timeout_s` 限定后端加载、重置和首帧计算的总等待时间，默认 5 秒，可设为大于 0 且不超过 300 的秒数。
可选模型缺失、加载失败或超时时，Retarget 仍可运行，`planner_error` 记录原因。
此时 `supported_modes` 不包含 Planner 和混合模式，手柄和工作台都不能切入这些模式。
超时后不会接入迟到的结果。底层加载调用若仍在阻塞，相关线程和资源会保留到调用返回或进程退出。
修复配置后重启 Reference。运行期间切换复用已加载的模型。
以 Planner 或混合模式启动、指定 `--preload-planner` 或设置 `preload_planner: true`
时，Planner 是必需依赖，加载失败或超时会使启动和 `--check` 失败。普通 Retarget 的 `--check` 只检查必需依赖。
切换先等待候选后端准备好。输入不足、推理失败或暂停时保持最后有效参考。
保持期间继续发布，保留流身份、递增序号和单调样本时间。WBC 和录制会继续运行。
切回人体时保留人体校准，将人体目标的水平位置和朝向对齐到最后发布参考。

按住右 Grip、松开左 Grip，再按下并松开单个面键以切换模式。X 选择 Retarget，
Y 选择 Planner，A 选择 VLA，B 选择符合条件的混合模式。左摇杆按下暂停，右摇杆恢复。
双 Grip + X 请求人体重置和身高估计，双 Grip + Y 请求地面重标定。

状态话题为真机 `/reference/status`、仿真 `/sim/reference/status`，
类型 `std_msgs/String`，JSON 含实际和请求模式、支持的模式、epoch、流身份、历史长度、
暂停、过渡、保持及后端错误。命令使用相同前缀下的 `reference/command`。

```bash
ros2 topic pub --once /sim/reference/command std_msgs/msg/String \
  '{data: "{\"mode\":\"planner\"}"}'
```

公共 `History` 逐帧提交实际发布的参考姿态。Planner 从独立的
[规划历史](include/reference/planner_track.hpp) 读取上下文，预测中的未来帧另行排队。

- 从 Retarget 切入 Planner 或 Hybrid，使用 Planner 自带的初始姿态填充历史，只与上一帧发布参考对齐水平位置和航向。高度、倾角、关节和历史指令均从规划器自身的初始状态开始。
- Planner 与 Hybrid 互切时，规划器继续推理，保留在途预测、步态队列和航向控制状态。过渡只调整腰臂和绕双髋轴的补偿。人体尚未就绪时，最多沿用 150 ms 的 Planner 动作等待首帧，手动锁定立即生效。
- 如果从 Retarget 进入规划模式的全身过渡还未结束，连续切换 Planner 和 Hybrid 仍沿用原来的腿部过渡轨迹和结束时间。腰臂从新模式的首个有效目标开始过渡。
- 离开这两种模式后清空规划历史。暂停或持续断流会使在途结果失效，恢复时沿用暂停前的规划历史。融合、过渡及保持输出只进入公共历史。

状态中的 `epoch` 跟随模式变化。`planner.generation` 标识规划任务，`planner.nominal_sequence` 包括初始化帧和后续采用的规划帧。正常的 Planner 与 Hybrid 互切期间，前者不变，后者持续递增。单步 Planner 同时检查预测年龄和规划序号。
单步推理抛出异常、没有返回目标或结果过期时，保持上一帧。只要规划仍在运行，工作线程空闲且没有待取结果，就能以相同的规划历史和最新指令重试。保持帧不写入规划历史。
普通 Planner 候选帧和过渡帧中的有限关节角按机器人物理范围裁剪，非有限值整帧拒绝。

### retarget+planner 参考姿态融合

Hybrid 使用 G1 的 29 关节参考，支持 GMR 和 UMR。输入源须声明 `supports_hybrid`，并关闭独立规划模式。
在普通 Retarget 运行中切换时沿用已加载的后端，启动时通过 `--describe` 查询可选后端与机型。
Planner 配置的 `allowed_targets` 必须包含目标，同时设置 `allow_hybrid: true`。真机另需 `allow_hybrid_robot: true`。内置 [MotionPlanner 配置](../../../configs/robots/g1/planner/motionplanner.yaml) 已声明两种目标。
启用前需针对该后端的初始姿态、接管、暂停和输入中断验证融合结果。

Planner 提供根位置、朝向和双腿轨迹，Retarget 提供腰臂关节及骨盆俯仰角。
Reference 按两者的骨盆俯仰差绕双髋共轴旋转，双髋反向补偿，维持当前规划帧的双腿世界位姿。
`hybrid_ik` 下的 `joint_velocity_rad_s`、`hip_pitch_velocity_rad_s`、`hip_pitch_max_offset_rad`
分别限制腰臂关节速度、髋部补偿速度和幅度，默认值为 6 rad/s、1.5 rad/s、0.6 rad。
规划器使用独立的名义轨迹历史，
最终发布历史记录实际输出。首次启动须有有效行走指令。运行中摇杆丢失按回中处理。
短暂身体缺帧时保持腰臂、髋偏移与抓握，脚步继续。有效输入超过 150 ms 未更新时停止推进，
插值重建期间若原始帧仍在到达，最多延长至上次有效求解后 250 ms。人工锁定立即使在途结果失效。状态中的 `hybrid_ik.method` 为 `robot_reference`。
状态通过 `joystick_fresh`、`hybrid_upper_held`、`hybrid_upper_hold_ticks` 区分手柄、上身和整帧的保持。测试见 [hybrid_cadence_test.py](test/hybrid_cadence_test.py)。

## Python 模型接口

在本机提供可导入的模型适配类。将下列字段写入本机的 `configs/local/worker.yaml`，
其中 `endpoint` 应与 Reference 配置中的 `python.endpoint` 一致。

```yaml
backend: your_module:Backend
model: {}
endpoint: tcp://127.0.0.1:15620
```

```bash
scripts/reference.sh --initial-mode python --target simulator --body-only --no-voice-prompts \
  --output-namespace /preview --python-worker configs/local/worker.yaml
```

独立模型环境也可运行 `python -m robot_reference.worker --config WORKER.yaml`。
[worker](python/robot_reference/worker.py) 在本机通过 ZeroMQ 和 MessagePack 收发请求。
后端实现 `contract()` 与 `infer(request, observations)`，可选实现 `close()`。
协议示例见 [worker_test.py](test/worker_test.py)。接口要求如下。

- `history_frames` 在 1 至 4096 之间，`fps` 在 1 至 120 之间。
  `representation` 为 `xyz_wxyz_qN`，N 替换为身体关节数，例如 `xyz_wxyz_q2`。
  `joint_names` 按机型注册顺序，`robot` 和 `asset` 指明机型和身体资产。旧 G1 worker 可同时省略这两个身份字段。
- `request` 包含 `history[K,7+N]`、指令、会话、epoch 和截止时间等。
  额外传感器通过 [observations.topics](python/robot_reference/observation.py) 配置。
  后端返回 `[F,7+N]` 世界姿态，排列为 XYZ 米、WXYZ 四元数、N 个关节角弧度。
- 直接启动 Python 模式时先确认 worker 的身份、关节、表示和频率，再发布配置中的 `standing_pose`。
  G1 默认使用[内置站姿](../../../configs/robots/g1/reference.yaml)。待历史满足后端要求后发起推理。
  运行中切换沿用已有历史。两条路径均无需 Planner。

## 接入独立 VLA 后端

[DemoVision](../../hardware/examples/demo_bot/vla.cpp) 用合成 RGB 画面的亮度和 `follow`、`mirror` 指令控制两轴，
不依赖宇树消息或远端服务。使用 [CMake 示例](../../hardware/examples/demo_bot/CMakeLists.txt)
在单独工作区构建。类继承 [VlaBackend](include/reference/vla_backend.hpp)，在全局作用域调用
`ROBOT_REFERENCE_REGISTER_VLA("demo_vision", DemoVision)`，并在 `ament_package()` 之前注册共享库。

```cmake
find_package(robot_reference REQUIRED)
find_package(sensor_msgs REQUIRED)
add_library(demo_vision MODULE vla.cpp)
ament_target_dependencies(demo_vision PUBLIC sensor_msgs)
robot_reference_register_vla(demo_vision demo_vision)
```

1. 在[协议配置](../../hardware/examples/demo_bot/vla.yaml)中指定 `schema_version: 1`、`protocol`、
   `robot`、`joint_names` 和 `allowed_targets`。从机型包或 Reference 配置的 `vla_config` 引用，
   也可用 `--vla-config` 覆盖。内置协议保留 `sim2real_g1_vla_v1`，外部服务的地址及调度选项由插件自行解析。
2. 在 [Reference 配置](../../hardware/examples/demo_bot/reference.yaml) 中提供 `standing_pose.root_height`
   和按完整关节名填写的 `standing_pose.joint_pos`。初始模式设为 `vla`。
   若只用 VLA，可省略 `retarget_config`。此时不启动人体管线，运行期间只提供当前模式。
3. 构造函数从 `VlaBackendConfig` 读取配置路径、机型、资产、目标、手部、关节名和限位。
   `--check` 也会构造所选插件，构造时只检查本地配置和资源。`start(node)` 再创建订阅和推理线程，
   ROS 回调由宿主调度。通过 `observations_ready()` 表示观测是否齐全、新鲜。
4. `submit` 和 `take` 应当立即返回，预测原样携带请求的 `epoch`。`invalidate()` 清除待处理请求及旧结果。
   每次返回 1 至 4096 帧，频率为 1 至 50 Hz。每帧是绝对世界位置、WXYZ 四元数和按注册顺序排列的弧度角。
   宿主拒绝非有限值、无效四元数、关节数量不符或越限的轨迹，最终参考仍以 50 Hz 发布。
5. 纯身体插件返回空手部列表。带手时在协议 YAML 中显式写入 `hand_id`，可选写入 `asset` 核对整装资产。
   `measured_hands()` 提供初始实测值，随后每一帧的 `VlaTarget.hands` 都应包含装配中存在的各侧。
   每侧仅提供一个有效的 `EndEffectorReference`，名称为 `left_hand` 或 `right_hand`，
   `joint_names` 和 `joint_pos` 遵循装配声明顺序。支持单侧和两侧不同关节数。缺侧、重复、错序、
   非有限值或超限会使整段预测无效，容差内的数值偏差会被裁剪到关节范围。

[双轴左手装配](../../hardware/examples/demo_bot/two_axis.json) 通过 `vla_config` 选择
[带手协议配置](../../hardware/examples/demo_bot/vla_two_axis.yaml)。安装示例包后可以预检。

```bash
ros2 run robot_reference reference_node --robot demo_bot --hand two_axis --initial-mode vla --check
```

若 VLA 单独工作，Reference 配置中省略 `retarget_config` 即可，无需提供手部遥操映射。
若需要 VLA 和 Retarget 交接，为相同装配配好 [手部映射](../retarget/README.md#更换手部)。
内置 G1 客户端按模型配置构造输入输出。独立插件可以自行实现不同的通信协议。

在仓库根目录用 `bash scripts/test/external_robot.sh` 验证独立安装、预检、图像输入、指令切换与参考发布。

## 原生 G1 VLA 远程推理

**开发模型服务**请从 [Inference Server 接入指南](examples/inference_server/README.md) 开始。
其中提供[完整的握手数据](examples/inference_server/metadata.json)、[Python 服务](examples/inference_server/server.py)
和[无需 ROS 的自测](examples/inference_server/check.py)。本节说明客户端的配置、发布和接管行为。

内置协议在 `--initial-mode vla` 下使用 C++ WebSocket 客户端。按目标选择 `reference.yaml` 中的 `vla_configs`，或传入 `--vla-config FILE`。工作台支持在[推理目录](../../../configs/robots/g1/inference/)增加多份配置。显式配置优先，脚本会查找默认配置在 `configs/local/<robot>/inference/` 的同名覆盖。`--vla-host` 和 `--vla-port` 可覆盖地址和端口。
本体仿真使用 [simulator.yaml](../../../configs/robots/g1/inference/simulator.yaml) 描述的头部相机和
`/sim/robot/state`，按配置填充未安装的手部通道。带手时，首次发布需要已装侧的新鲜位置、身体与配置要求的图像。
远端离线时客户端会自动重试。无已发布参考时，站姿只作请求锚点，握手与模型参数校验通过后才允许发布，
以便需要参考历史的模型积累真实帧。身体从同一份 G1 站姿初始化，手指从实测位置初始化。
已有参考时，等待推理期间保持最后的身体与手部目标。

```bash
scripts/reference.sh --target simulator --body-only --initial-mode vla \
  --vla-config configs/robots/g1/inference/simulator.yaml --instruction 'stand still' \
  --output-namespace /preview --no-viewer --no-voice-prompts --check
```

`--check` 仅校验本机配置。数据到齐并发起请求时才校验远程模型。
控制命令支持 `paused`、`instruction` 和 `mode`。任务变化会取消旧请求并清空排队的动作。
等待或超时时继续发布最后参考，网络操作默认超时 30 秒，失败后 1 秒重试。

### 配置模型输入输出

[真机](../../../configs/robots/g1/inference/robot.yaml)和[仿真](../../../configs/robots/g1/inference/simulator.yaml)
使用同一个 WebSocket + MessagePack 客户端。复制与运行目标相符的 YAML，修改 `io`。
工作台预检和 Reference 共用 [robot_description 的布局解析器](../../core/description/src/vla_layout.cpp)。
旧本机配置省略整个 `io` 时，读取 `robot_description` 安装的同目标默认模型配置。显式提供 `io` 时完整定义模型格式。
例如仅使用身体状态、无图像、按世界坐标返回姿态的模型可用以下配置。

```yaml
io:
  representation: body_world_v1
  root_frame: world
  inputs: [body.joint_pos, body.joint_vel]
  outputs: [root.position, root.orientation, body.joint_pos]
  images: []
  instruction: false
  history: 0
```

- `inputs` 和 `outputs` 的顺序就是线上顺序。身体位置、速度对应 `body.joint_pos`、
  `body.joint_vel`，还可输入 `body.angular_velocity`、`body.projected_gravity`。
  输出必须包含完整身体关节、根位置和 WXYZ 四元数。根坐标可选 `world` 或默认 `heading_xy_absolute_z`。
  `body_joints` 可按模型顺序列出完整身体关节，省略时使用机型顺序。顶层 `joint_names` 仍用于校验硬件顺序。
- 模型需要手部时，`io.hands` 可填注册装配 ID、`attached` 或显式顺序，如
  `{left: [spread, bend], right: [grip]}`。在输入列表中按需加入 `left_hand.joint_pos`、
  `left_hand.joint_vel` 等，输出可含各侧 `joint_pos`。模型不使用手时省略 `hands` 和手部字段。
  已装侧按关节名重排，按硬件限位裁剪。模型未输出该侧动作时保持请求时采样的位置。
  维度不符、缺少关节、重复名称都会拒绝。协议中的 `hand_joint_names` 按左右两侧提供，缺侧用空数组。
- `missing_hands` 默认 `reject`。只有允许缺手输入的模型才配置 `zeros`。缺侧时填零且不发布该侧动作，
  已装侧失联不会自动补零。需要手部观测或手腕相机的模型应按实际要求配置。
- `images` 依次声明主相机和最多两路附加相机的模型键，对应 `image_topic` 和 `wrist_image_topics`。
  服务端 `image_keys` 须匹配配置的有序前缀。省略时仅发送主相机，配置为空则不发送图像。
  `history` 控制连续发布帧数，默认 0。可设置 `data_id`、`stat_key` 和 `instruction` 开关。
- 客户端用这些字段推导维度和布局，并与服务器 metadata 核对。状态中 `vla.state_dim` 和
  `vla.action_dim` 显示实际维度。[自定义协议布局测试](test/vla_io_test.py)包含一份不同顺序的握手示例。
  需要其他通信格式或末端位姿求解时，使用独立后端。

### VLA 发布和观测契约

以下为默认 G1 模型配置。

- `sim2real_g1_vla_v1` 的 88 维观测依次是身体 q29/dq29、机体系角速度和重力方向各 3 维、
  左手 q6/dq6、右手 q6/dq6。默认读取 `/lowstate`、`/hand/left/state`、`/hand/right/state`。
  无时间戳的 LowState 使用接收时间。观测默认最大年龄 300 ms，最大时间差 200 ms。
- `image_keys` 省略时使用头部 JPEG，也支持头、左腕、右腕三视角。
  默认话题为 `/camera/{head_rgb,left_wrist_rgb,right_wrist_rgb}/image_raw/compressed`。
  可通过 `image_topic`、`wrist_image_topics` 覆盖。三视角模型要求所有图像都在时效窗口内。
- 服务端返回 float32 `[1,F,48]`，依次为 q29、相对 XY、绝对离地 Z、相对朝向 WXYZ、左右手各 6 维。
  表示标识为 `g1_revo2_chunk_xyyaw_absolute_z_stereo_left_v2`，`root_z_mode=absolute`。
  客户端以请求时最后发布参考的 XY 和 yaw 还原世界坐标。身体和手指角度按物理限位裁剪，
  非有限值、零四元数、错误字段顺序或形状会导致整段拒收。
- 若服务端声明 `reference_history_len: 10`，客户端发送十个连续有效发布帧的
  `reference_history[1,10,48]` 和对应的 `reference_history_timestamps_ns`。
  [多视角测试](test/vla_integration_test.py) 和 [历史测试](test/vla_history_integration_test.py)
  各自使用隔离的本机服务验证数据格式。

### VLA RTC

关闭 RTC 时按服务端帧率完整播放动作，50 Hz 发布可重复当前帧。播放结束后才请求下一段。
支持 RTC 的模型可通过 `--vla-rtc 1` 启用，默认每执行 15 个目标保留 6 个未来目标。
`rtc_execution_steps` 和 `rtc_prefix_steps` 须满足服务端的 `future_len`、`max_delay`。
前缀使用请求时固定的 XY 和朝向，保留绝对 Z。服务端须原样返回前缀，
过晚的结果会被丢弃并以保持姿态重新规划。示例见 [RTC 测试](test/vla_rtc_integration_test.py)。

### 人工接管和重置

`handover` 命令包含 `request_id`、`stream_id`、`expected_mode`、`expected_epoch` 和 `expires_ns`。
VLA 与 Retarget 在未暂停时可交接。无手装配只检查身体。首帧前切换会立即更新来源和 epoch，交接仍需等有效目标发布才算完成。
接管先取消旧推理和 RTC 队列，人体和装配所需的各侧手部均有效后开始过渡。交还时等待新的有效 VLA 帧，再按 `transition_s` 混合身体和手部。过渡只影响发布，不改写模型 RTC 队列。

`reset_vla: true` 也要求请求 ID、当前流 ID 和最多两秒后的失效时间。重置会暂停并清除旧预测，
在两秒内保持当前 XY 和 yaw，将身体平滑恢复到站姿，各侧手部恢复到本次进程的首次 VLA 参考。
状态中的 `vla_reset_request_id` 标识已接受的请求，`vla_reset_source_sequence` 是该流实际开始重置时使用的参考帧号。
`vla_reset_in_progress` 结束后才可以恢复。重置期间 WBC 仍会跟踪发布的参考。
