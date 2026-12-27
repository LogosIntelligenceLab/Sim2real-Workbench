# 人体输入

在仓库根目录运行 `./install.sh human-input` 安装本模块，无需 MuJoCo 或控制策略。
用 `scripts/reference.sh --describe` 检查已安装的输入和后端能力。

## 新设备接入

设备发布节点负责 SDK、坐标转换和关节映射。将统一的 [HumanBodyInput](../../core/interfaces/msg/HumanBodyInput.msg)
发布到 `/human/body_input`，由 Reference 的 `body` 入口接收。同一话题只使用一个发布者。
摄像头人体估计、动捕服等设备都可以复用此入口，无需修改 Retarget、WBC、Workbench 或录制器。

- 使用 [human_input::names](include/human_input/sample.hpp) 的固定顺序，填写 24 个关节名称及世界系位姿。右手坐标，Z 轴向上，位置用米，旋转用 XYZW 四元数。`header.frame_id` 为 `human_z_up`。
- 每次建立数据流生成新 UUID，同一流内序号严格递增。`header.stamp` 记录采样时的系统时钟，跨机部署需同步时钟。`sample_timestamp_ns` 是源主机的单调时间，重复的姿态保留原采样时间。
- 手指为可选数据。每侧 15 个关节采用父坐标系下的 SMPL-H 局部旋转，按食指、中指、小指、无名指、拇指排列，每指由近至远三个关节。每个旋转取矩阵前两列，按列展开。缺失时将该侧有效位置为 false。
- 订阅端使用 best effort，队列深度 1。Retarget 丢弃乱序和失效帧。标准输入无需手柄，使用网页操作暂停、恢复、校准和重置。

## 在工作台启用外部设备

[G1](../../../configs/robots/g1/robot.yaml) 默认只启用 PICO。要同时使用外部动捕设备，在机型 `robot.yaml` 的现有 `workbench` 下合并以下设置。保留来源 ID `body`，将 `label` 改为实际设备名称。

```yaml
workbench:
  default_input: vr
  inputs:
    vr: {label: PICO, pico_guide: true}
    body: {label: 动捕服}
```

只用外部设备时移除 `vr`，将 `default_input` 设为 `body`。重启 Workbench 后检查 `GET /api/status` 中的 `input_sources` 和 `input_source`。Retarget 和 Hybrid 仅在有多个可用来源时显示选择栏。选择外部设备后，确认 `input_capabilities.topic` 为 `/human/body_input`。设备接入后再检查实际帧率和时间戳。

命令行可直接使用 `--input-source body`，无需修改 Workbench 配置。离线预检只验证配置。使用其他话题时可传 `--body-topic`，录制配置也要同步修改。

```bash
scripts/reference.sh --target simulator --body-only --input-source body \
  --retarget-config configs/robots/g1/retarget/gmr.json --check
```

构建启用了测试的 Reference 后，可执行下面的[隔离 ROS 测试](../reference/test/body_input_test.py)，验证身体、手指、换流和话题覆盖。

```bash
source .env
(cd build/robot_reference && ctest -R '^reference_body_input$' --output-on-failure)
```

文件输入及 PICO 断流缓冲见 [Reference](../reference/README.md)。

## 公共接口

用 `find_package(robot_human_input REQUIRED)` 加载以下 CMake 目标。

| 目标 | 职责 |
| --- | --- |
| `robot_human_input::input` | [来源声明](include/human_input/source.hpp)、[HumanSample](include/human_input/sample.hpp) 和人体文件读取 |
| `robot_human_input::live` | 将标准人体和 PICO 消息转换为统一样本，验证位姿与手指数据 |
| `robot_human_input::pico_buffer` | PICO 身体与手柄时钟对齐、重采样和中断恢复 |

只有需要新传输协议时才扩展 [来源注册表](src/human_input.cpp) 和订阅适配器，并在 [目录](../../../configs/robots/g1/robot.yaml)
与[录制配置](../../../configs/robots/g1/recorder.yaml)中声明对应来源和话题。控制端通过来源能力选择操作方式。

## 人体预览

启用 `viewer` 构建时，`robot_human_input` 提供可选预览。
独立的人体预览可运行 `ros2 run robot_human_input smpl_viewer --port 8083`。
它订阅 `/pico/body_raw`，复用原生 SMPL 转换器，显示 SMPL-H 网格。
预览使用网格清单中的 SMPL-H 骨架。预览网格需在构建前单独从有权使用的文件导出。

```bash
.venv/bin/python src/motion/human_input/tools/prepare_smpl_viewer.py --model /path/to/SMPLH_NEUTRAL.npz
```

网格和来源校验保存在 `checkpoints/smplh-viewer/`，构建时安装到包的 `data/smplh_viewer/`。
`--mesh-assets FILE` 可指定另一份导出清单。预览保留人体骨盆相对首帧的 XYZ 位移，不应用机器人地面校准。
