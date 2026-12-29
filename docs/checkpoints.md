# G1 checkpoints

**English** · [简体中文](checkpoints.zh-CN.md) · [Workbench](../README.md)

The source distribution includes [profiles](../configs/robots/g1/), not the weights. [Preview and reference replay](simulation.md) work without checkpoints. Workbench can list a profile before its weights are installed.

## Default setup

[The G1 defaults](../configs/robots/g1/robot.yaml) use GMR for retargeting and MimicLite v1.1 for tracking. **All five G1 controller profiles also need Velocity.** Use `policy.yaml` and `policy.onnx` from the same [Velocity-G1-v1.0](https://huggingface.co/SuLvXiangXin/Velocity-G1-v1.0) bundle. The [importer](../src/control/wbc/scripts/import/velocity.py) verifies the pair and also accepts the original deployment bundle.

After installing the simulation or full build, run from the repository root. Replace the example path with the directory containing the two Velocity files. The second command downloads MimicLite independently.

```bash
python3 src/control/wbc/scripts/import/velocity.py /path/to/velocity
.venv/bin/python src/control/wbc/scripts/import/public_models.py mimiclite
SIM2REAL_ROBOT_INTERFACE=lo ./scripts/simulator_wbc.sh --body-only --config configs/robots/g1/wbc/mimiclite_v1_1.yaml --check --json
```

Expect `"ready":true` and `"issues":[]` for this offline check. Keep models under `checkpoints/`. The paths below are relative to that directory. Follow each upstream provider’s terms.

## Tracking policies

| Profile | Where to get the tracking model | Installed directory |
| --- | --- | --- |
| MimicLite v1.1 (default) | [G1 release](https://drive.google.com/drive/folders/1lrPyiiy7anyG3P4wHNIQQQlydboLPd9e) · use the command above | `mimic-lite/v1_1/` |
| Humaniom-WBC v1.0 | [Hugging Face](https://huggingface.co/SuLvXiangXin/Humaniom-WBC-G1-v1.0) · [download, import and verify](../src/control/wbc/scripts/README.md#humaniom-wbc) | `Humaniom-WBC-G1-v1.0/` |
| Anchor 1 | [Archon Robotics](https://huggingface.co/ArchonRobotics/anchor/tree/b63cbc26d96be4726896afafa8b116852252eca0) · [download and import](../src/control/wbc/scripts/README.md#anchor-1) | `anchor-1-release-v0/` |
| SONIC v1.1 | [NVIDIA GEAR-SONIC](https://huggingface.co/nvidia/GEAR-SONIC/tree/6733128a3d8a523b1418b06bca3cdf61c8b0987f/sonic_v1_1) · fetch with `public_models.py sonic`, then [convert](../src/control/wbc/scripts/README.md#sonic-v11) | `sonic-v1-1-g1/` |
| ScaleBFM XL | [XL 22200](https://huggingface.co/WeishuaiZeng/ScaleBFM/tree/233b72d29a42bd7e8ea809dfd7aaf22c4c96b57b/checkpoint/humanoid_transformer_xl) · [download and export ONNX](../src/control/wbc/scripts/README.md#scalebfm-xl) | `scalebfm-xl-22200/` |

For **Humaniom-WBC v1.0**, the first command downloads and verifies the release and generates the deployment files. The second command also requires Velocity.

```bash
.venv/bin/python src/control/wbc/scripts/import/public_models.py humaniom
SIM2REAL_ROBOT_INTERFACE=lo ./scripts/simulator_wbc.sh --body-only --config configs/robots/g1/wbc/humaniom.yaml --check --json
```

## Motion sources

- **Retarget** uses GMR without a learned model. [UMR](../src/motion/retarget/README.md#umr) needs a licensed SMPL-H model.
- **SMR** retargets G1 motion at 50 Hz. Download `window.onnx` and `SHA256SUMS` from [SMR-G1-v1.0](https://huggingface.co/SuLvXiangXin/SMR-G1-v1.0). Follow the [checksum, conversion and preflight steps](../src/motion/retarget/README.md#smr) to create `checkpoints/smr/g1/`, then select `smr.json`. The tracking controller is configured separately.
- **Planner and Hybrid** use [MotionPlanner](../src/motion/planner/README.md#motionplanner) by default. Copy `planner.onnx` from [MotionPlanner-G1-v1.0](https://huggingface.co/SuLvXiangXin/MotionPlanner-G1-v1.0) to `planner/motionplanner/planner.onnx` before building the plugin.
- **Inference** connects to a [remote policy server](../src/motion/reference/examples/inference_server/README.md). The server hosts the inference model. The local controller still needs its own weights.
