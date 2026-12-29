# 新机型接入与整机验收

部署已有机型时，从[真机部署指南](../../../deployment.md)开始。下文用于注册新机型和逐项测试能力。

从仓库根目录执行。先在回环网络跑独立示例，再换自己的机型包。按实际需要选择设备服务。仿真、工作台和单独的硬件服务都能独立安装。

若部署时需要移植代码，先按[机型扩展边界](../../../architecture.md#机型扩展边界)把旧工程中的差异分到机型描述、驱动、模型契约或策略后端。跨机器交接时写明共享接口、原有机型对照用例和应被拒绝的输入。完成后由集成方按[兼容性检查](../../../development.md#机型扩展的兼容性检查)验收完整改动，再继续部署。

## 为新机器人建立配置

1. 先注册本体和手，确认 `python3 scripts/robot.py describe "$robot"` 的机型 ID、关节、手和能力。主目录为 `configs/robots/$robot/`。只安装外部包时可直接使用包内的运动配置。
2. 在 `configs/robots/$robot/robot.yaml` 中填写注册 ID、实例名、域和端口，参考 [G1](../../../../configs/robots/g1/robot.yaml)。用 `workbench.inputs` 和 `default_input` 声明可选人体输入和默认值。按能力设置 `reference_config`、`wbc_config`、`planner_config`、`retarget_config`，文件路径相对于实例文件。没有实现的模块省略默认项。按模块配置模型和相对路径。
3. 按[录制](recorder.md)在 `recorder.yaml` 中声明两种目标和采集方案。核对相机、手、必录话题和 QoS，再按[导出](export.md)编写 `export.yaml`。外部包可像 [Demo Bot](../../../../src/hardware/examples/demo_bot/configs/) 那样将整套配置安装到 `share/<包名>/configs/`。工作区存在同 ID 目录时优先使用该目录，不跨目录拼接。
4. 参考[服务清单](services.md)声明设备。初始化默认使用[通用网卡模板](../../../../scripts/templates/robot.env.example)，需要专属环境项时提供 `scripts/templates/robots/<robot>.env.example`。执行 `bash scripts/init_local_configs.sh --robot "$robot"`，填写 `configs/local/$robot/` 中的参数。切换常驻服务前，在 `configs/local/runtime.env` 选择机型和 overlay。
5. 核对下方检查工具的 `config_dir`、`config_files`、`service_files`，选择已实现的模块预检。在独立域测试录制、保存和转换，比较归档机型、资产、关节顺序和输出维度。

### 新机型的相机与采集

对每个视角先确认图像来源和传输方式。检查已有 ROS 发布者、厂商网络服务及 USB 设备。只有预览和回传模板时，继续追查图像生产者。需要自管采集时在机型的 `services/cameras.yaml.example` 提供实例和驱动 ID，网卡或设备标识从本机参数解析。按[相机接入](camera.md)实测。

在干净配置和已有本机覆盖下，分别核对[有图像与无图像的采集、导出设置](../../../deployment.md#本机采集与导出)。验收时还要断开测试源或在隔离域模拟缺帧，确认必需视角缺失会阻止录制。工作台预检、采集器待机、实际收到图像和授权试录后读回文件要分项报告。

## 1. 先建立可运行的基线

按[基础环境](../../../development.md#安装基础环境)准备 ROS 2 Humble、uv、Node.js 和系统依赖。`platform` 包含控制、动作、仿真、工作台、手桥、相机、语音、温度和通用录制。它不需要宇树或 Revo2 SDK。独立数据转换、视频、XR 和厂商支持按[构建组合](../../../development.md#按需安装)补齐。对已有部署先核对已启用的编译选项，保留已有驱动和策略。

```bash
./install.sh platform --dry-run
./install.sh platform
bash scripts/test/external_robot.sh
```

[示例包](../../../../src/hardware/examples/demo_bot/)展示机身、单手、温度、语音、策略、规划、重定向和视觉推理。脚本在 `out/demo_bot` 构建独立前缀，以虚拟设备和回环网络测试。首次生成演示策略需要 ONNX，离线可设置 `DEMO_ONNX_PYTHON` 指向装有 ONNX 的 Python。用新终端核对结果。

```bash
export SIM2REAL_INSTANCE_INTERFACE=lo SIM2REAL_ROBOT=demo_bot
source .env
source out/demo_bot/install/local_setup.bash
inspect=docs/skills/sim2real/scripts/inspect_setup.py
.venv/bin/python "$inspect" --robot demo_bot --hand two_axis --preflight simulator
```

`body_joints` 应为 2，`hand_joints` 只有左侧两个关节，`checks.workbench.ready` 为真。再以 `--hand none` 验证无手装配。用不存在的手 ID 应返回非零。教学策略没有平衡能力，只供内存设备测试。完成后换一个新终端，避免沿用示例的前缀、网卡和机型。

## 2. 建立自己的机型包

- 从[注册机型](robot.md)开始，先给机身一个稳定的 ID 和独立资产 ID，按实际输出顺序列关节。核对物理电机编号、坐标系、方向、单位和限位。为仿真准备 MJCF。独立包通过 ament 注册，安装时保留各配置和资源的相对目录。
- [手部](hand.md)在身体之外注册，装配填写 `body_asset` 和新的 `asset`。先验证无手，再验证每种装配。侧别、手部关节顺序、驱动、可用命令模式、遥测、仿真和手指映射分别核对。
- 安装脚本只初始化所选模块。单独补齐配置可执行 `bash scripts/init_local_configs.sh camera hand`，服务列表按需替换。只补工作站环境用 `runtime`，不带参数会补齐全部服务。根据[运行环境](runtime.md)在 `configs/local/runtime.env` 中填写 `SIM2REAL_ROBOT_OVERLAY`、`SIM2REAL_ROBOT`，在 `configs/local/<robot>/runtime.env` 中填写 `SIM2REAL_ROBOT_INTERFACE` 或网卡 MAC 和 `ROS_DOMAIN_ID`。无手工作台显式设置 `SIM2REAL_HAND=none`。独立 `scripts/runtime.py` 使用自己的 YAML，省略 `hand_id` 时取机型默认值。无手实例需写 `hand_id: none`。前缀用绝对路径。用户服务由该环境选择实体设备。独立实例、网页预览、常驻设备的选择分别核对。
- 新终端执行 `source .env`，再执行以下命令。将 `hand` 改为实际装配 ID。机型包中的相对路径以安装后的 `share/<包名>` 为基准。检查结果中的空配置路径表示机型包没有声明该项，还应核对实例、模块目录和已保存的工作台选择。

```bash
robot="${SIM2REAL_ROBOT:?请设置 SIM2REAL_ROBOT}"
hand=none
inspect=docs/skills/sim2real/scripts/inspect_setup.py
python3 scripts/robot.py list
python3 scripts/robot.py describe "$robot" --hand "$hand"
.venv/bin/python "$inspect" --robot "$robot" --hand "$hand"
.venv/bin/python "$inspect" --fields scripts/templates/runtime.env.example
.venv/bin/python "$inspect" --fields configs/local/g1/temperature/temperature.yaml
```

`--fields` 只列当前文件的键路径，支持 YAML、JSON、runtime.env 和相应模板，列表项用 `[]` 表示。它列出文件里实际出现的字段。可选项、范围和单位按下表核对。修改示例文件不会更新原有的本机文件。

## 3. 按设备或功能选择配置

| 目标 | 从哪里改 | 怎么验证 |
| --- | --- | --- |
| 机器人、装配、能力 | [机型和装配](robot.md)中的 `robot.json`、`hands/*.json`、MJCF、模型与固件映射 | `describe` 分别核对裸机和每种装配 |
| 工作站、独立实例、DDS | [网络](runtime.md)中的 `runtime.env`、`configs/robots/<robot>/robot.yaml` | `scripts/runtime.py --config FILE --dry-run workbench`，核对端口、域和网卡 |
| 常驻设备与开机启动 | [服务](services.md)中的配置优先级、systemd 实例名、设备路径 | 查 `service_files` 和 `scripts/services/install.sh --dry-run` |
| 相机、深度、多流 | [相机](camera.md)中的 `cameras.yaml` 与驱动参数 | 每路检查设备、时间戳、编码和画面 |
| 预览与回传 | [相机 Viewer](camera-viewer.md)中的 `camera-viewer.yaml`、[PICO 视频](video.md)中的 `pico-video.yaml` | 分别核对 Viewer 和头显的订阅 |
| 手桥、夹爪、触觉 | [手部](hand.md)中的 `hands.yaml`、`driver_config`、手指映射 | 每只手先检查参数，再只读核对状态和能力 |
| 语音和中英文 | [语音](voice.md)中的 `voice.yaml`、驱动文件、事件表 | 查语言文件、程序、套接字和队列 |
| 温度、多个传感器 | [温度](temperature.md)中的 `temperature.yaml`、逐源驱动文件 | 先只观察，再核对阈值、过期、告警和解除 |
| 追踪与人体输入 | [输入](input.md)中的 PICO、标准人体、文件、缓存和最新帧 | 检查时间戳、输入坐标系和断流恢复 |
| 动作与上层策略 | [Reference](reference.md)、[Retarget](retarget.md)、[Planner](planner.md)、[Inference](inference.md) | 验证模式、站姿、模型、异步 Hybrid、回放或服务端协议 |
| WBC、权重、RobotIO | [控制](wbc.md)、[模型部署](policy.md)中的 `configs/robots/g1/wbc`、`checkpoints` 和后端声明 | 先离线核对布局、目标、单位和状态机，再检查实时权限 |
| 仿真、场景、工作台语言 | [仿真](simulator.md)、[Workbench](workbench.md)中的场景、端口、`robot.yaml` 和保存状态 | 用临时状态目录预检，再核对网页可用选项 |
| 采集、回放与转换 | 用 `inspect_setup.py` 的 `config_files` 核对[录制](recorder.md)与[导出](export.md)实际使用的本机文件或机型模板 | 录制短段，核对实际保存的关节顺序、测点、相机和输出列 |

## 4. 分项验证与上线

适配方交接机型声明、可复用的设备协议、没有验证的能力和构建开关。上线方对照 `service_coverage` 核对每项的选择与实际装配，说明未启用原因。对语音和温度，分别验证服务节点、机型提供方和驱动。安装后对同一组 `--service` 增加 `--check-units`，再按[部署指南](../../../deployment.md#8-独立验收)检查动态数据。

核对 `reference_rates` 中的求解和发布频率。切换重定向后端时按[参考动作验收](reference.md)用同一段输入分别检查新旧配置。迁移时不要沿用缺少运行依据的降频设置。

[检查工具](../scripts/inspect_setup.py)默认查询机型、配置路径、参考频率和已注册服务。根据机器上安装的设备重复传 `--service`，每项调用对应的只读检查。相机和手的实例名要与所选 YAML 顶层键一致。下面以一台装有头部相机、左手、温度和语音的设备为例。

```bash
.venv/bin/python "$inspect" --robot "$robot" --hand "$hand" \
  --service camera/head_rgb --service hand/left_hand --service temperature --service voice
.venv/bin/python "$inspect" --robot "$robot" --hand "$hand" --preflight simulator
```

用 `--service xr` 检查接收器，`--service video` 检查视频发送端，`--preflight robot` 将工作台纳入真机检查。每次工作台预检使用独立临时状态目录，不改网页已保存的选择。任一请求的检查失败返回非零，查看 `errors`。完整上线时传入 `--require-coverage`，对确认不适用的组逐个指定 `--exclude-service 组名` 并记录原因。未选且未排除的组列入 `unselected_services`。按实例启动的服务必须覆盖本机主配置的全部 ID。按[部署指南](../../../deployment.md#6-离线预检)复用通过检查的 `deployment` 清单。实体设备的通信、数据频率和运动效果需单独验收。

1. 先完成各能力的正常和错误配置测试。确认在用任务、硬件归属和其他工作区的进程，按[服务流程](services.md)只安装实际需要的单元。
2. 先启动只读监控与需要的传感器，检查数据源身份、频率、延迟和失联恢复。再按对应模块流程核对手桥、控制器和工作台。切换前留存原本机参数、启用状态与安装前缀。
3. 验收时读 `GET /api/status` 的实际装配、模块与配置，检查预览和采集。若检查失败，恢复原配置和安装前缀，只刷新受影响的服务，再复查进程、设备归属和数据新鲜度。
