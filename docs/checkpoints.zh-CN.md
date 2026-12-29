# G1 模型与权重

[English](checkpoints.md) · **简体中文** · [返回首页](../README.zh-CN.md)

源码包含[配置](../configs/robots/g1/)，权重需单独准备。工作台能列出配置时，模型可能还没安装。[仿真预览和参考动作回放](simulation.md)无需权重。

## 默认组合

[G1 默认配置](../configs/robots/g1/robot.yaml)使用 GMR 重定向和 MimicLite v1.1 跟踪。**全部 5 个 G1 控制预设还需要 Velocity。** 请使用同一份 [Velocity-G1-v1.0](https://huggingface.co/SuLvXiangXin/Velocity-G1-v1.0) 部署包中的 `policy.yaml` 和 `policy.onnx`。[导入器](../src/control/wbc/scripts/import/velocity.py)会校验文件配对，也兼容原部署包。

完成 simulation 或 full 构建后，从仓库根目录运行以下命令。将示例路径替换为存放两个 Velocity 文件的目录。第二条命令可单独下载 MimicLite。

```bash
python3 src/control/wbc/scripts/import/velocity.py /path/to/velocity
.venv/bin/python src/control/wbc/scripts/import/public_models.py mimiclite
SIM2REAL_ROBOT_INTERFACE=lo ./scripts/simulator_wbc.sh --body-only --config configs/robots/g1/wbc/mimiclite_v1_1.yaml --check --json
```

离线检查应返回 `"ready":true` 和 `"issues":[]`。以下路径均相对于仓库根目录下的 `checkpoints/`。使用模型前请核对上游授权条件。

## 跟踪策略

| 预设 | 权重来源与准备方法 | 安装目录 |
| --- | --- | --- |
| MimicLite v1.1（默认） | [G1 发布包](https://drive.google.com/drive/folders/1lrPyiiy7anyG3P4wHNIQQQlydboLPd9e) · 使用上方命令下载 | `mimic-lite/v1_1/` |
| Humaniom-WBC v1.0 | [Hugging Face](https://huggingface.co/SuLvXiangXin/Humaniom-WBC-G1-v1.0) · [下载、导入和校验](../src/control/wbc/scripts/README.md#humaniom-wbc) | `Humaniom-WBC-G1-v1.0/` |
| Anchor 1 | [Archon Robotics](https://huggingface.co/ArchonRobotics/anchor/tree/b63cbc26d96be4726896afafa8b116852252eca0) · [下载和导入](../src/control/wbc/scripts/README.md#anchor-1) | `anchor-1-release-v0/` |
| SONIC v1.1 | [NVIDIA GEAR-SONIC](https://huggingface.co/nvidia/GEAR-SONIC/tree/6733128a3d8a523b1418b06bca3cdf61c8b0987f/sonic_v1_1) · 用 `public_models.py sonic` 下载，再[转换](../src/control/wbc/scripts/README.md#sonic-v11) | `sonic-v1-1-g1/` |
| ScaleBFM XL | [XL 22200](https://huggingface.co/WeishuaiZeng/ScaleBFM/tree/233b72d29a42bd7e8ea809dfd7aaf22c4c96b57b/checkpoint/humanoid_transformer_xl) · [下载并导出 ONNX](../src/control/wbc/scripts/README.md#scalebfm-xl) | `scalebfm-xl-22200/` |

选择 **Humaniom-WBC v1.0** 时，运行以下命令自动下载、校验并生成部署文件。第二条命令需要已导入的 Velocity。

```bash
.venv/bin/python src/control/wbc/scripts/import/public_models.py humaniom
SIM2REAL_ROBOT_INTERFACE=lo ./scripts/simulator_wbc.sh --body-only --config configs/robots/g1/wbc/humaniom.yaml --check --json
```

## 动作参考

- **Retarget** 默认使用 GMR，无需神经网络权重。[UMR](../src/motion/retarget/README.md#umr) 需另行取得授权的 SMPL-H 模型。
- **SMR** 用于 G1 的 50 Hz 重定向。从 [SMR-G1-v1.0](https://huggingface.co/SuLvXiangXin/SMR-G1-v1.0) 下载 `window.onnx` 和 `SHA256SUMS`，按[校验、转换和预检步骤](../src/motion/retarget/README.md#smr)生成 `checkpoints/smr/g1/`，再选择 `smr.json`。跟踪策略单独配置。
- **Planner 和 Hybrid** 默认使用 [MotionPlanner](../src/motion/planner/README.md#motionplanner)，构建插件前把 [MotionPlanner-G1-v1.0](https://huggingface.co/SuLvXiangXin/MotionPlanner-G1-v1.0) 的 `planner.onnx` 放到 `planner/motionplanner/planner.onnx`。
- **Inference** 连接[远程策略服务](../src/motion/reference/examples/inference_server/README.md)，推理模型由服务端加载。本机控制器仍需配套权重。
