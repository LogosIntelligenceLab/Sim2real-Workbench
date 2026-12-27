# WBC 工具

## G1 控制预设

以下五种预设都依赖 [Velocity](#g1-速度控制)。其他模块见[模型与权重](../../../../docs/checkpoints.zh-CN.md)。

| 模型 | 来源或所需资产 | 使用方式 |
| --- | --- | --- |
| Humaniom-WBC v1.0 | [Hugging Face](https://huggingface.co/SuLvXiangXin/Humaniom-WBC-G1-v1.0) | [G1 关节参考与运动学反馈](../../../../configs/robots/g1/wbc/humaniom.yaml) · [导入和验证](#humaniom-wbc) |
| ScaleBFM XL | [原始权重](https://huggingface.co/WeishuaiZeng/ScaleBFM/tree/main/checkpoint/humanoid_transformer_xl) · [官方代码](https://github.com/zengweishuai/ScaleBFM) | [G1 全身跟踪](../../../../configs/robots/g1/wbc/scalebfm.yaml) · [下载并导出 ONNX](#scalebfm-xl) |
| MimicLite v1.1 | [G1 发布包](https://drive.google.com/drive/folders/1lrPyiiy7anyG3P4wHNIQQQlydboLPd9e) · [官方说明](https://github.com/Roboparty/MimicLite) | [G1 ROA student](../../../../configs/robots/g1/wbc/mimiclite_v1_1.yaml) |
| SONIC | [NVIDIA GEAR-SONIC](https://huggingface.co/nvidia/GEAR-SONIC/tree/6733128a3d8a523b1418b06bca3cdf61c8b0987f/sonic_v1_1) · [官方代码](https://github.com/NVlabs/GR00T-WholeBodyControl) | [G1 关节参考](../../../../configs/robots/g1/wbc/sonic_v1_1.yaml)，需先导入 |
| Anchor 1 | [Archon Robotics 权重](https://huggingface.co/ArchonRobotics/anchor) · [官方代码](https://github.com/ArchonRobotics/anchor) | [G1 五点跟踪](../../../../configs/robots/g1/wbc/anchor_1.yaml) · [下载并导入](#anchor-1) |

所有示例都从仓库根目录执行，模型放在 Git 忽略的 `checkpoints/` 中。用户自行训练的权重使用新目录和新配置名，避免覆盖预设。

使用根环境的 Python 和 curl 下载需要的文件。可以只指定一个模型。ScaleBFM XL 的[导出工具](#scalebfm-xl)会自动下载所需文件。已存在的文件会重新校验，哈希不符时停止，不覆盖本机文件。

```bash
.venv/bin/python src/control/wbc/scripts/import/public_models.py humaniom mimiclite sonic anchor
```

### G1 速度控制

G1 预设通过 Velocity 进入跟踪。从 [Velocity-G1-v1.0](https://huggingface.co/SuLvXiangXin/Velocity-G1-v1.0) 下载配套文件后导入，也可使用原部署包。两个版本的 `policy.yaml` 和 `policy.onnx` 必须各自配套。导入器按[固定 SHA-256](import/velocity.py) 校验两份文件，并保留来源说明。已有完整包时可原地检查，内容不符时停止。

```bash
python3 src/control/wbc/scripts/import/velocity.py /path/to/velocity
```

没有这组文件时，仍可使用 [仿真预览、人体文件和参考回放](../../../../docs/simulation.md)。

### Humaniom-WBC

从 [Hugging Face](https://huggingface.co/SuLvXiangXin/Humaniom-WBC-G1-v1.0) 下载固定版本的 `policy.onnx` 和 `policy.yaml`，自动生成部署文件。最后一条预检命令还需 [Velocity](#g1-速度控制)。

```bash
.venv/bin/python src/control/wbc/scripts/import/public_models.py humaniom
(cd checkpoints/Humaniom-WBC-G1-v1.0 && sha256sum -c SHA256SUMS.txt)
SIM2REAL_ROBOT_INTERFACE=lo ./scripts/simulator_wbc.sh --config configs/robots/g1/wbc/humaniom.yaml --body-only --check --json
```

已有原始文件时，可用 `.venv/bin/python src/control/wbc/scripts/import/humaniom.py /path/to/Humaniom-WBC-G1-v1.0` 离线导入。

[导入器](import/humaniom.py) 校验发布包中的两个文件与仓库中的 [G1 模型](../../../core/description/models/g1/body/g1-mode_13_15.xml)，在 `checkpoints/Humaniom-WBC-G1-v1.0/` 保留原文件并生成 `kinematics.yaml` 和原生入口 `deploy.yaml`。不要单独修改生成文件。重新导入时遇到内容不符的文件会停止。Workbench 选择 **Humaniom-WBC v1.0**，在下次启动 WBC 时加载。

### MimicLite v1.1

选用 [MimicLite v1.1](https://drive.google.com/drive/folders/1lrPyiiy7anyG3P4wHNIQQQlydboLPd9e) 的 G1 ROA student 部署包。保留发布方的 `policy.yaml`、`policy.onnx` 及 `SHA256SUMS.txt`。原生控制器还会独立校验这组 YAML 和 ONNX 的固定哈希。

```bash
.venv/bin/python src/control/wbc/scripts/import/public_models.py mimiclite
export SIM2REAL_ROBOT_INTERFACE=lo
./scripts/simulator_wbc.sh --body-only --config configs/robots/g1/wbc/mimiclite_v1_1.yaml --check
```

### Anchor 1

选择工作台里的 **Anchor 1**，使用 [G1 五点跟踪配置](../../../../configs/robots/g1/wbc/anchor_1.yaml)。先准备上面的 Velocity。以下命令用 Git 获取[固定版本源码](https://github.com/ArchonRobotics/anchor/tree/6a0bb0baa58d48ae598df4993d323c11f5a8c5a1)，只下载[官方策略包](https://huggingface.co/ArchonRobotics/anchor/tree/b63cbc26d96be4726896afafa8b116852252eca0)，无需下载上游 Planner 或仿真资产。导入器会编译发布方的 C++ 参数头文件，用 ONNX Runtime CPU 校验数值，再写入 `checkpoints/anchor-1-release-v0/`。

```bash
.venv/bin/python src/control/wbc/scripts/import/public_models.py anchor
export SIM2REAL_ROBOT_INTERFACE=lo
./scripts/simulator_wbc.sh --body-only --config configs/robots/g1/wbc/anchor_1.yaml --check
```

若环境缺少 Python 版 ONNX Runtime，可用 `uv run --no-sync --with onnxruntime==1.23.2 python src/control/wbc/scripts/import/public_models.py anchor`。模型许可见[发布方说明](https://huggingface.co/ArchonRobotics/anchor)，离线导入、数值对照和仿真命令见 [WBC 文档](../README.md#anchor-1-release-v0)。

### SONIC v1.1

使用 [GEAR-SONIC](https://huggingface.co/nvidia/GEAR-SONIC/tree/6733128a3d8a523b1418b06bca3cdf61c8b0987f) 和 [NVIDIA 的部署源码](https://github.com/NVlabs/GR00T-WholeBodyControl)。导入器会编译参数头文件，请只用可信源码。已按下方版本检出源码时可直接复用。

```bash
.venv/bin/python src/control/wbc/scripts/import/public_models.py sonic
groot=checkpoints/GR00T-WholeBodyControl
GIT_LFS_SKIP_SMUDGE=1 git clone --filter=blob:none --no-checkout https://github.com/NVlabs/GR00T-WholeBodyControl.git "$groot"
GIT_LFS_SKIP_SMUDGE=1 git -C "$groot" checkout --detach 1e1ec4f5f27e6c3e03048f693bd7c60cce04afda
uv run --no-sync --with onnx==1.19.1 --with onnxruntime==1.23.2 python \
  src/control/wbc/scripts/import/sonic_models.py checkpoints/GEAR-SONIC "$groot"
export SIM2REAL_ROBOT_INTERFACE=lo
./scripts/simulator_wbc.sh --body-only --config configs/robots/g1/wbc/sonic_v1_1.yaml --check
```

导入器校验权重，并与原始编码器做数值对照。

### 原生 G1 无辅助步行仿真

先按[仿真指南](../../../../docs/simulation.md)构建，准备 Velocity 和要验证的预设。测试使用本机 ROS 域 207，端口 25590–25592、28080，逐个运行。示例使用 NVIDIA 的机器人步行数据，按发布方文件哈希验证后再反序列化。动作按 50 Hz 回放。切入 Velocity 后解除弹力绳，播放时保持姿态保护。

```bash
.venv/bin/python src/control/wbc/scripts/import/public_models.py walk
mkdir -p out/walk
uv run --no-sync --with scipy==1.15.3 --with joblib python \
  src/control/wbc/scripts/convert/sonic_robot_motion.py \
  checkpoints/GEAR-SONIC/sample_data/robot.pkl \
  checkpoints/sonic-v1-1-g1/policy.yaml out/walk/g1.robot.motion
export SIM2REAL_ROBOT_INTERFACE=lo
source .env
sim=(.venv/bin/python src/control/wbc/test/native_sim_runtime.py --body-only --free-root --assert-upright)
"${sim[@]}" --wbc-config configs/robots/g1/wbc/mimiclite_v1_1.yaml \
  --robot-motion out/walk/g1.robot.motion --trace-dir out/walk/mimiclite
"${sim[@]}" --wbc-config configs/robots/g1/wbc/sonic_v1_1.yaml \
  --robot-motion out/walk/g1.robot.motion --trace-dir out/walk/sonic
```

每次测试使用独立的 `--trace-dir`。诊断轨迹先写入系统临时目录，进程退出后复制到输出位置。共享存储环境建议将 `TMPDIR` 指向本地磁盘。检查 `messages.json` 中的策略状态、动作间隔和姿态，结合 `sim.csv` 中的弹力绳状态、位置及仿真时间排查。站立断言只检查姿态，不能单独证明动作精度。需要单独检查切换时，省略动作文件和播放参数，添加 `--sonic-hold-s 3` 以保持静态参考。

### ScaleBFM XL

在 [Sim2real workbench](../../../workbench/README.md) 选择 **ScaleBFM XL**，使用 [G1 配置](../../../../configs/robots/g1/wbc/scalebfm.yaml) 和上面的 Velocity。导出工具从[官方发布页](https://huggingface.co/WeishuaiZeng/ScaleBFM/tree/233b72d29a42bd7e8ea809dfd7aaf22c4c96b57b)获取 XL 版 22200 原始权重、模式表和元数据，从[固定版本的 ScaleTrack](https://github.com/zengweishuai/ScaleBFM/tree/abd6f17c02fe0baabc14709feb8d9ea4959aa621/ScaleTrack)获取模型定义与 G1 MJCF。校验 SHA256 后加载上游模型定义，导出前后在 CPU 上做数值对照。

以下命令只在准备模型时执行一次。导出环境与 ROS 环境分开。运行 WBC 只需 `checkpoints/scalebfm-xl-22200/` 完整目录和 Velocity 包。导出工具会保留已有包，比较不同导出时用 `--destination` 指定新目录。

```bash
uv venv --python 3.11 out/scalebfm-env
py=out/scalebfm-env/bin/python
uv pip install --python "$py" --torch-backend cpu torch==2.8.0 onnx==1.19.1 onnxruntime==1.23.2 pyyaml 'numpy<2.3'
"$py" src/control/wbc/scripts/import/scalebfm.py

export SIM2REAL_ROBOT_INTERFACE=lo
./scripts/simulator_wbc.sh --body-only --config configs/robots/g1/wbc/scalebfm.yaml --check
```

[参考时序与原生仿真](../README.md#scalebfm-xl)使用统一 WBC。原始文件保存在 `checkpoints/scalebfm/humanoid_transformer_xl/`。
