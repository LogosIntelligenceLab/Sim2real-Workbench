# Sim2real Workbench

**English** · [简体中文](README.zh-CN.md) · [Humaniom-WBC blog](https://logosintelligence.ai/research/humaniom-wbc/) · [Checkpoints](docs/checkpoints.md) · [Workbench operator guide](docs/workbench.md)

Sim2real Workbench is a web application for whole-body teleoperation and data collection on humanoid robots. You can test a control policy in simulation, then use the same interface to operate a physical robot and record demonstrations. Workbench aligns motion references, robot states, and camera frames by timestamp and exports them as LeRobot datasets for policy training.

![Sim2real Workbench showing G1 motion, stereo camera views, and recording controls](docs/assets/workbench.png)

## Quick start

Open Codex or another AI coding agent at the repository root on the target machine and send it this request.

> Install Sim2real Workbench on this machine and configure it for the available hardware. Start and verify Workbench and the relevant services, then send me the Workbench URL.

You can also ask the agent to change a policy, add a camera, or adjust what gets recorded. [AGENTS.md](AGENTS.md) and the [Sim2Real skill](docs/skills/sim2real/SKILL.md) cover configuration and verification.

## Using Workbench

The [operator guide](docs/workbench.md) walks you through PICO setup, motion tracking, recording your first episode, and exporting a LeRobot dataset. Open **?** in the top bar for the same instructions in Workbench.
