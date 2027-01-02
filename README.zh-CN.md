# Sim2real Workbench

[English](README.md) · **简体中文** · [Humaniom-WBC 技术博客](https://logosintelligence.ai/research/humaniom-wbc/zh/) · [模型与权重](docs/checkpoints.zh-CN.md) · [Workbench 操作指南](docs/workbench.zh-CN.md)

Sim2real Workbench 是面向人形机器人的全身遥操作与数据采集平台。你可以先在仿真中验证控制策略，再用同一套网页界面遥操作真机、录制示范。工作台将全身参考动作、机器人状态和相机画面按时间戳对齐，导出可用于策略训练的 LeRobot 数据集。

![G1 采集时的动作参考、双目相机预览和录制面板](docs/assets/workbench.png)

## 快速开始

在目标机器的仓库根目录打开 Codex 等 AI Agent，把这句话发给它即可。

> 帮我在这台机器上装好 Sim2real Workbench，根据现有设备完成配置，启动并验证工作台和相关服务，然后把访问地址发给我。

以后换策略、接相机、调整采集方案，也可以直接告诉 Agent。仓库里的 [AGENTS.md](AGENTS.md) 和 [Sim2Real Skill](docs/skills/sim2real/SKILL.md) 提供具体配置和验证方法。

### 在 PICO 头显上安装 XRoboToolkit Video（可选）

如需在 PICO 头显中预览相机画面，请[下载 XRoboToolkit Video 1.5.2-preview（APK）](https://github.com/SuLvXiangXin/XRoboToolkit-Unity-Client/releases/download/v1.5.2-preview/Sim2Real-PICO-1.5.2-9.apk)。此 ARM64 预发布版使用 Android Debug 签名，详见[发布说明与 SHA-256 校验值](https://github.com/SuLvXiangXin/XRoboToolkit-Unity-Client/releases/tag/v1.5.2-preview)。

用 USB 将头显连接到电脑，在头显中允许 USB 调试，然后在电脑的下载目录中运行以下命令。

```sh
adb install -r Sim2Real-PICO-1.5.2-9.apk
```

打开 **XRoboToolkit Video**，连接 **PC Service**。等状态变为 **WORKING** 后，选择 **GENERIC → Preview** 即可预览相机画面。

## 使用工作台

[操作指南](docs/workbench.zh-CN.md) 从 PICO 连接与校准讲起，带你进入参考跟踪、录制第一个片段并导出 LeRobot 数据集。点击工作台顶栏的 **?** 也能查看这些说明。

## BibTeX

如果你觉得 Sim2real Workbench 对你的研究有帮助，请引用 Humaniom-WBC 技术博客或相关论文。

[**技术博客**](https://logosintelligence.ai/research/humaniom-wbc/zh/)

```bibtex
@misc{gu2026humaniomwbcblog,
  title        = {{Humaniom-WBC}: A Unified System for High-Fidelity Humanoid Whole-Body Data Collection},
  author       = {Gu, Chun and Song, Nan and Zhang, Juntong and Li, Jingyu and Wei, Xiaofei and Zhang, Li},
  year         = {2026},
  howpublished = {Technical blog},
  url          = {https://logosintelligence.ai/research/humaniom-wbc/}
}
```

[**SMR 论文**](https://logosintelligencelab.github.io/SMR/)

```bibtex
@article{gu2026smr,
  title   = {{SMR}: Learning Streaming Motion Retargeting from Human Motion Semantics},
  author  = {Gu, Chun and Zhang, Juntong and Li, Jingyu and Zhang, Li},
  journal = {arXiv preprint},
  year    = {2026}
}
```

**Humaniom-WBC 论文（即将发布）**

```bibtex
@article{gu2027humaniomwbc,
  title   = {{Humaniom-WBC}: A Unified System for High-Fidelity Humanoid Whole-Body Data Collection},
  author  = {Gu, Chun and Song, Nan and Zhang, Juntong and Li, Jingyu and Wei, Xiaofei and Zhang, Li},
  journal = {arXiv preprint},
  year    = {2027}
}
```
