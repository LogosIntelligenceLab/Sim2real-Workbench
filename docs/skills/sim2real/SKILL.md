---
name: sim2real
description: 在 Sim2Real ROS 2 工作区配置机器人、灵巧手、相机、PICO、人体输入、语音、温度监控、DDS 网络和常驻服务，组合 Reference Motion、Retarget、Planner、Hybrid、Inference、WBC、仿真、Workbench、录制与导出。用于从零安装真机工作站、换机、启用全部适用的常驻服务、添加或调整模块配置、排查选项缺失、预检运行组合、接入策略、替换模型权重与部署验收。
---

# Sim2Real

从用户要改变的行为找到配置的读取方。只读相关模块的说明，跨模块时沿数据流核对相邻接口。以下命令从仓库根目录执行，按实际目标填写变量。

## 按任务选读

| 任务 | 配置和验证 |
| --- | --- |
| 从零安装、换机、真机服务上线 | [真机部署指南](../../deployment.md) |
| 新机型、迁移适配、配置清单与分项预检 | [机型扩展边界](../../architecture.md#机型扩展边界) · [接入与验收](references/bringup.md) · [只读检查工具](scripts/inspect_setup.py) |
| 机型、关节、装配、硬件接口 | [机器人](references/robot.md) · [灵巧手](references/hand.md) |
| 多实例、网卡、域、端口、systemd | [运行与网络](references/runtime.md) · [常驻服务](references/services.md) · [温度](references/temperature.md) · [语音](references/voice.md) |
| 采集图像、网页多视角、头显回传 | [相机](references/camera.md) · [相机预览](references/camera-viewer.md) · [PICO 视频](references/video.md) |
| XR、外部动捕设备、人体输入选择栏和文件输入 | [人体输入](references/input.md) · [Retarget](references/retarget.md) |
| 参考来源、异步混合、上层策略 | [Reference 与 Hybrid](references/reference.md) · [Planner](references/planner.md) · [Inference](references/inference.md) |
| 控制、替换权重、验证任务效果 | [WBC](references/wbc.md) · [策略部署](references/policy.md) · [仿真](references/simulator.md) |
| 工作台选项、预设、Viewer、组合预检 | [Workbench](references/workbench.md) |
| 采集方案、Episode、数据集转换 | [录制](references/recorder.md) · [导出](references/export.md) |

## 新机部署

先读[真机部署指南](../../deployment.md)。按目标机准备 ROS、驱动、模型和调度权限。用同一份设备清单完成预检、启用和验收。确认 user systemd 从当前工作区启动，分别核对工作台远程访问、每个实例的实时数据和控制配置。缺少设备、授权或输入时记录影响，继续验证独立部分。交付时分开报告离线通过、在线通过、等待外部条件和失败项。保持控制和录制空闲。

## 共用流程

1. **定位生效值。** 确认实例、真机或仿真、机型和手部装配。沿启动参数、已保存选择、环境和配置加载代码核对实际路径。已有工作台可读 `GET /api/status`。记录改前值和在用进程，保留无关改动。
2. **选对修改位置。** 遵循[配置约定](../../../configs/README.md)。机型方案放 `configs/robots/<robot>/`。用 `robot.yaml` 定义实例、模块默认值和输入，`reference.yaml` 配置参考动作，`recorder.yaml` 定义真机、仿真话题和方案，`export.yaml` 负责转换。外部包可随包安装这套配置，使用 `python3 scripts/robot.py describe "$robot" --field config_dir` 查看实际目录。本机参数放 `configs/local/<robot>/`。缺文件时用 `bash scripts/init_local_configs.sh <服务名>` 按[服务](references/services.md)补齐，再填写设备参数。修改示例不会更新现有本机文件。模型及来源放 `checkpoints/`，临时证据放 `out/`。不手改安装副本或生成文件。
3. **按依赖检查。** 加载 `source .env`，用模块的发现和检查入口验证实际选项，再对同一组合做预检。新增能力按[项目结构](../../architecture.md)放到所属驱动或插件，按[开发约定](../../development.md)构建并核对安装结果。公共层按元数据发现能力，避免按机型、厂商或设备数量分支。
4. **说明和应用。** 区分离线检查、在线数据和闭环效果。仅配置或预检时不启停在用任务、不切换真机策略。需要部署时按[运行与排障](../../operations.md)只刷新相关进程。交付改动位置、生效方式、验证结果、未验证项和恢复方法。

## 已安装后端换策略

按[配置即注册流程](references/workbench.md#注册已有后端的新策略)在机型目录中新增文件，核对工作台列表、预检及启动参数。先区分配置变更、独立分发快照和需要编译的算法变更。

## 新增模块时

- 先区分替换参数、复用已安装后端和新增实现。缺少输入、设备标识或可信模型时说明缺项，先完成其余离线检查。不要把模板占位符当成本机值。
- 从模块示例复用最小配置，保留必填字段，按实际解析基准修正相对路径。下文 `robot` 是机型 ID，`hand` 是装配 ID 或 `none`，`target` 为 `robot` 或 `simulator`。独立脚本通常接收文件路径，Workbench 配置选项用发现列表中的文件名。
- 按[构建组合](../../development.md#按需安装)先用 `./install.sh "$group" --dry-run` 查看依赖。独立 ament 包与宿主保持相同工具链和接口版本，加载宿主环境后在单独工作区构建并加载 `install/local_setup.bash`。确认启动进程能发现安装资源。验证一个正常组合和一个应被拒绝的组合。

例如增加一路网页预览时，先查现有图像话题。能直接订阅就只调整 Viewer。新增物理设备才配置采集实例，用户要求录制或回传时再核对对应订阅。
