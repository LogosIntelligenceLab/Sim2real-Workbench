# Sim2real Workbench

**English** · [简体中文](README.zh-CN.md) · [Humaniom-WBC blog](https://logosintelligence.ai/research/humaniom-wbc/) · [Checkpoints](docs/checkpoints.md) · [Workbench operator guide](docs/workbench.md)

Sim2real Workbench is a web application for whole-body teleoperation and data collection on humanoid robots. You can test a control policy in simulation, then use the same interface to operate a physical robot and record demonstrations. Workbench aligns motion references, robot states, and camera frames by timestamp and exports them as LeRobot datasets for policy training.

![Sim2real Workbench showing G1 motion, stereo camera views, and recording controls](docs/assets/workbench.png)

## Quick start

Open Codex or another AI coding agent at the repository root on the target machine and send it this request.

> Install Sim2real Workbench on this machine and configure it for the available hardware. Start and verify Workbench and the relevant services, then send me the Workbench URL.

You can also ask the agent to change a policy, add a camera, or adjust what gets recorded. [AGENTS.md](AGENTS.md) and the [Sim2Real skill](docs/skills/sim2real/SKILL.md) cover configuration and verification.

### Install XRoboToolkit Video on PICO (optional)

For camera previews on a PICO headset, [download XRoboToolkit Video 1.5.2-preview (APK)](https://github.com/SuLvXiangXin/XRoboToolkit-Unity-Client/releases/download/v1.5.2-preview/Sim2Real-PICO-1.5.2-9.apk). This ARM64 build uses an Android Debug signing certificate. See the [release notes and SHA-256 checksum](https://github.com/SuLvXiangXin/XRoboToolkit-Unity-Client/releases/tag/v1.5.2-preview).

Connect the headset to your computer over USB and authorize USB debugging. Run this command from the download directory.

```sh
adb install -r Sim2Real-PICO-1.5.2-9.apk
```

Open **XRoboToolkit Video** and connect to **PC Service**. When the status reads **WORKING**, select **GENERIC → Preview** to view the camera feeds.

## Using Workbench

The [operator guide](docs/workbench.md) walks you through PICO setup, motion tracking, recording your first episode, and exporting a LeRobot dataset. Open **?** in the top bar for the same instructions in Workbench.

## BibTeX

If you find Sim2real Workbench useful in your research, please cite the Humaniom-WBC technical blog or the relevant papers.

[**Technical blog**](https://logosintelligence.ai/research/humaniom-wbc/)

```bibtex
@misc{gu2026humaniomwbcblog,
  title        = {{Humaniom-WBC}: A Unified System for High-Fidelity Humanoid Whole-Body Data Collection},
  author       = {Gu, Chun and Song, Nan and Zhang, Juntong and Li, Jingyu and Wei, Xiaofei and Zhang, Li},
  year         = {2026},
  howpublished = {Technical blog},
  url          = {https://logosintelligence.ai/research/humaniom-wbc/}
}
```

[**SMR paper**](https://logosintelligencelab.github.io/SMR/)

```bibtex
@article{gu2026smr,
  title   = {{SMR}: Learning Streaming Motion Retargeting from Human Motion Semantics},
  author  = {Gu, Chun and Zhang, Juntong and Li, Jingyu and Zhang, Li},
  journal = {arXiv preprint},
  year    = {2026}
}
```

**Humaniom-WBC paper (coming soon)**

```bibtex
@article{gu2027humaniomwbc,
  title   = {{Humaniom-WBC}: A Unified System for High-Fidelity Humanoid Whole-Body Data Collection},
  author  = {Gu, Chun and Song, Nan and Zhang, Juntong and Li, Jingyu and Wei, Xiaofei and Zhang, Li},
  journal = {arXiv preprint},
  year    = {2027}
}
```
