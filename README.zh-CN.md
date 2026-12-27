# Sim2real Workbench

[English](README.md) · **简体中文** · [Humaniom-WBC 技术博客](https://logosintelligence.ai/research/humaniom-wbc/zh/) · [模型与权重](docs/checkpoints.zh-CN.md) · [Workbench 操作指南](docs/workbench.zh-CN.md)

Sim2real Workbench 是面向人形机器人的全身遥操作与数据采集平台。你可以先在仿真中验证控制策略，再用同一套网页界面遥操作真机、录制示范。工作台将全身参考动作、机器人状态和相机画面按时间戳对齐，导出可用于策略训练的 LeRobot 数据集。

![G1 采集时的动作参考、双目相机预览和录制面板](docs/assets/workbench.png)

## 快速开始

在目标机器的仓库根目录打开 Codex 等 AI Agent，把这句话发给它即可。

> 帮我在这台机器上装好 Sim2real Workbench，根据现有设备完成配置，启动并验证工作台和相关服务，然后把访问地址发给我。

以后换策略、接相机、调整采集方案，也可以直接告诉 Agent。仓库里的 [AGENTS.md](AGENTS.md) 和 [Sim2Real Skill](docs/skills/sim2real/SKILL.md) 提供具体配置和验证方法。

## 使用工作台

[操作指南](docs/workbench.zh-CN.md) 从 PICO 连接与校准讲起，带你进入参考跟踪、录制第一个片段并导出 LeRobot 数据集。点击工作台顶栏的 **?** 也能查看这些说明。
