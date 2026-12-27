# 人体输入

用 `scripts/reference.sh --describe` 查 `input_sources` 与 `input_capabilities`，核对就绪话题、控制器和 Hybrid 能力。配套选择[重定向](retarget.md)与[录制](recorder.md)输入。下列选项追加到 [Reference 检查命令](reference.md)。

## 选择输入

- **PICO** 用 `--input-source vr`。按 [XR 接收器](../../../../src/hardware/pico/xr_service/README.md)准备固定版本的 `XR_TOOLKIT_ROOT`、Qt 和 gRPC，再运行 `bash src/hardware/pico/xr_service/build.sh`。上线后分别检查 `/pico/body_raw` 和 `/pico/controllers` 的来源、时间和按钮。
- **外部动捕设备** 使用 `--input-source body`，接入已有的 `/human/body_input` 发布者。消息、坐标和时间要求见[人体输入](../../../../src/motion/human_input/README.md)。
- **文件** 用 `--input-source file --human-file "$file"`，目标为本体仿真 Retarget。按[样本](../../../../src/motion/reference/examples/g1/human_standing.json)准备 `human_body_z_up_v1`、50 Hz、完整关节名和 1–6000 帧。短样本按实际身高传 `--actual-human-height`，检查首尾、循环与暂停。

## 工作台输入选择

1. 先查 `scripts/reference.sh --describe` 中已安装的输入 ID。G1 默认只启用 `vr`（PICO）。仅在需要接入外部设备时，按[配置示例](../../../../src/motion/human_input/README.md#在工作台启用外部设备)修改 `configs/robots/<robot>/robot.yaml` 中的 `workbench.inputs`。复用 `body` 时将 `label` 填为设备名。将 `workbench.default_input` 设为已启用的 ID。
2. 选项可用 `simulator: true` 限定仿真，或用 `assemblies` 列出允许的装配 ID。确认工作台空闲后重启对应实例，检查 `GET /api/status` 的 `input_sources`（当前可选来源）、`input_source`（实际选择）和 `input_capabilities.topic`（订阅话题）。
3. 在 Retarget 和 Hybrid 下分别确认。只有一个可选来源时自动使用它，多个时才显示「人体输入」。列表为空时检查已安装的 Reference、来源 ID 和目标限制。Planner 和 Inference 不显示此栏。外部设备还要核对发布者、数据时效及录制话题。

## PICO 接收与求解前缓存

`scripts/services/xr.sh --check` 检查本机产物完整性。`python3 src/hardware/pico/xr_service/runtime.py check --match-source` 另核对接收器源码及接口消息的构建摘要。摘要不符时按模块说明重新构建并复查，部署时再刷新 XR 进程。

在 `configs/robots/<robot>/reference.yaml` 的 `pico_buffer` 内设置 `enabled: true`。`latest_frame: true` 取最新有效身体帧，关闭最新帧时才按 `delay_ms` 插值。整体关闭缓存还会绕过断流保护。按[缓冲说明](../../../../src/motion/reference/README.md#pico-输入缓冲与断流保持)核对扳机与身体时间配对、超时保持、恢复速度及自动恢复条件。其他来源不经过此缓冲。

需要在 PICO 换流或时间戳重置后自动接续时，设置 `auto_resume_after_outage: true`。开启 `direct_resume: true` 后，重新对齐的姿态差在阈值内可直接接续，超过阈值会平滑过渡。主动暂停和求解失败导致的人工恢复要求不会被重连解除。用隔离测试 `(cd build/robot_reference && ctest -R reference_pico_buffer --output-on-failure)` 验证。运行时检查 Reference 状态的 `pico_buffer`，换流或重置后 `clock_resets` 应递增，正常自动恢复时 `manual_resume_required` 保持为 `false`。

## 增加来源

1. 优先把设备原始数据在独立发布节点中转换为 [HumanBodyInput](../../../../src/core/interfaces/msg/HumanBodyInput.msg)，复用标准人体入口。无需更改求解器、控制器和工作台。
2. 需要原生传输或独立缓冲时，在[人体输入](../../../../src/motion/human_input/README.md)模块实现适配器，声明能力并补齐输入目录及录制话题。
3. 用合成样本验证中立姿态、左右方向、重复帧、乱序、断流及换流恢复。重新核对能力报告和实际输出。
