# 运行配置

按注册 ID 进入 [robots/](robots/)。[G1](robots/g1/) 是内置机型。[Demo Bot](../src/hardware/examples/demo_bot/configs/) 只给独立示例包使用，普通构建不会将其注册到工作台。机型之间没有配置继承。

## 本机初始化

```bash
bash scripts/init_local_configs.sh --robot g1
bash scripts/init_local_configs.sh --robot g1 camera hand
```

第一条补齐机型清单内的所有服务，第二条只补指定模块。已有文件原样保留。
工作站用 [runtime.env.example](../scripts/templates/runtime.env.example) 初始化 `configs/local/runtime.env`，用于选择 `SIM2REAL_ROBOT`、安装环境、overlay 和 Workbench 状态目录。未指定机型时默认 G1。
`--robot` 只决定初始化哪台机器人的文件。要长期切换常驻服务，需同步修改工作站选择，预检后重启相应服务。
本机参数放在 Git 忽略的 `configs/local/<robot>/`。网卡、域和设备标识写入该目录内的 `runtime.env`。
已有本机配置需要按设备归属放到对应机型目录，保留驱动文件相对路径。没有其他机型的兜底配置。

## 人体输入

[G1 的 robot.yaml](robots/g1/robot.yaml) 默认只启用 PICO。用 `workbench.inputs` 声明可用来源，`workbench.default_input` 填其中一个 ID。Retarget 和 Hybrid 有两个或更多可选来源时才显示「人体输入」。接入动捕服等设备时，按[人体输入模块说明](../src/motion/human_input/README.md#在工作台启用外部设备)添加来源并重启工作台。

## 设备驱动

每台机器人在 `services/` 中定义所需服务的 `*.yaml.example` 和 [drivers.json](robots/g1/services/drivers.json)。
驱动清单是相对于 `src/hardware/` 的模板路径数组，参数定义由各驱动维护。初始化只复制所选机型声明的模板。

| 服务 | 相对 `configs/local/<robot>/` 的路径 |
| --- | --- |
| 相机与预览 | `camera/cameras.yaml`、`camera/camera-viewer.yaml` |
| 灵巧手 | `hand/hands.yaml` |
| 视频发送 | `video/pico-video.yaml` |
| 语音 | `voice/voice.yaml` |
| 温度 | `temperature/temperature.yaml` |

驱动文件与对应的服务配置同目录，设备参数按[服务说明](../scripts/services/README.md)检查。
`eth0`、`eth1` 可能随设备枚举顺序变化。需要固定机器人网口时，在 `runtime.env`
设置 `SIM2REAL_ROBOT_INTERFACE_MAC`，用 `ip -br link` 核对目标网口的 MAC；
该网口应保留硬件 MAC，不启用 MAC 随机化。公共加载脚本每次启动时按 MAC 查找
当前接口名，并导出 `SIM2REAL_ROBOT_INTERFACE`，供 ROS、WBC、XR 等启动入口使用。
配置 MAC 后优先于接口名；找不到或匹配多张网卡会明确报错并停止加载，不自动选择
其他网卡。已有稳定命名的机器仍可只配置 `SIM2REAL_ROBOT_INTERFACE=robot0`。
更换网卡时更新本机 MAC 配置；无需在线重命名接口或重启正在运行的任务。
NetworkManager 的机器人静态 IP 连接也应绑定同一 MAC，避免 IP 配置随接口编号
落到其他网口；`nmcli connection modify <连接名> 802-3-ethernet.mac-address <MAC>`
只保存配置，不执行 `connection down/up`。已初始化的 `.env` 需同步 `.env.example`
中加载公共脚本的 `source ... || return $?`，使查找失败能中止环境加载。

## ROS 网络

[统一入口](../scripts/ros_dds_env.sh)供工作区、独立 XR 接收器和指定网卡的实例使用。
Cyclone DDS 的 `AllowMulticast=spdp` 仅把组播用于发现，ROS 业务数据走单播。
`SIM2REAL_ROS_CYCLONEDDS_URI` 和 `SIM2REAL_HARDWARE_CYCLONEDDS_URI` 均绑定选中的网卡。
录制配置中实际订阅的话题可用 `hardware_multicast: true` 请求硬件组播。
仅录制进程在 ROS 初始化前切换配置，保留调用方自定义 URI 和 localhost 限制。
默认[真机配置](robots/g1/recorder.yaml)为 `/lowstate` 启用此项。
Workbench 在采集前默认要求必需话题只有一个发布者。仅对允许多个发布者的话题设置
`allow_multiple_publishers: true`，该设置与组播独立。可在话题下写入
`recording_warning`，将数据来源或用途限制记录到每段的 `session.json`。

## 采集方案

Workbench 和转换脚本分别查找 `configs/local/<robot>/recorder.yaml` 和 `configs/local/<robot>/export.yaml`。
每个本机文件完整覆盖同名模板，不合并字段。缺少某个文件时，该项沿用 `configs/robots/<robot>/` 下的模板，外部机型沿用其注册配置目录。
默认初始化不会复制这两个文件。只在需要自定义时指定 `recorder` 或 `export`，也可同时指定。已有文件会保留。

```bash
bash scripts/init_local_configs.sh --robot g1 recorder export
```

例如无腕部相机的 G1，可在本机 `recorder.yaml` 的 `targets.robot.topics` 中删掉
`/camera/left_wrist_rgb/` 和 `/camera/right_wrist_rgb/` 下的 `image_raw/compressed`、`frame_metadata` 共四项。
也可保留这些可选订阅，未收到消息的相机不会生成视频。调整话题后重启 Workbench 并新建采集任务。
独立启动 `episode_recorder` 时，`--config` 直接指定要使用的文件。恢复共享默认值时将对应本机文件移出该路径。

[recorder.yaml](robots/g1/recorder.yaml) 共用的录制话题在 `topics` 中声明，仿真别名使用 `simulator`。真机和仿真专有话题分别在 `targets.robot` 和 `targets.simulator` 下声明。左右手用 `{side}` 展开，无手时自动过滤。
Workbench 在启动时读取该文件的 `profiles`，用 `label` 显示采集方案名称。
`default` 保留原模板。增加方案时使用小写字母开头的 ID 和 `exclude_prefixes`，填写以斜线开头和结尾的 ROS 话题命名空间。
工作台根据目标、装配和人体输入展开录制模板，再排除所列命名空间，生成独立的运行配置。
变更列表后重启 Workbench。相机预览与录制范围独立。已保存任务的实际话题和要求见 `collection.json` 中的 `profile`。

手工录制可使用

```bash
source .env
CYCLONEDDS_URI="$SIM2REAL_HARDWARE_CYCLONEDDS_URI" ros2 bag record --qos-profile-overrides-path src/data/recorder/examples/g1/lowstate-qos.yaml /lowstate
```

## 选择模块

[robot.yaml](robots/g1/robot.yaml) 设置模块默认文件和 Workbench 的输入选项。每个文件名只在所属机型内解析。
[仿真示例](../src/workbench/examples/g1/presets.json)用 `--preset preview`、`--preset human-file` 或 `--preset replay` 显式开启。
普通启动只加载部署配置。

| 相对 `robots/<robot>/` 的路径 | 用途 |
| --- | --- |
| `robot.yaml` | 实例、域、端口、模块默认路径和输入 |
| `reference.yaml` | Reference 入口、初始状态与内联站姿 |
| `recorder.yaml` | 采集方案、话题、输入条件和两端差异 |
| `export.yaml` | 录制数据与训练特征的映射 |
| `services/` | 服务模板和本机所需的驱动清单 |
| `retarget/` | 每个求解器一份配置，G1 可选 GMR 和 UMR |
| `planner/` | G1 使用 MotionPlanner，支持 Planner 与 Hybrid |
| `inference/` | [对接模型服务和配置输入输出](../src/motion/reference/examples/inference_server/README.md)。可在 `configs/local/<robot>/inference/` 新增或覆盖同名配置 |
| `wbc/` | 每种策略和状态机组合一份配置 |

### 新增策略配置

同一机型的每份策略配置都能独立注册。把文件放在模块目录的第一层，用不同的文件名区分版本。复用已安装的后端时无需编译、更新安装目录或重启 Workbench。工作台会重新扫描并过滤不兼容的配置。运行中的模块继续使用启动时加载的模型，下次启动时读取修改。

| 目录 | 格式 | 保留的运行字段 |
| --- | --- | --- |
| [wbc](robots/g1/wbc/) | YAML | `robot`、`policies`、`flow`。每个策略单独声明 `backend`、`role`、`policy_config` |
| [planner](robots/g1/planner/) | YAML | `robot`、`backend`、`artifact`、`allowed_targets` 和命令来源 |
| [retarget](robots/g1/retarget/) | JSON | `schema`、`robot`、`backend` 和对应求解器参数。缺省后端为 IK |
| [inference](robots/g1/inference/) | YAML | `protocol`、`robot`、`allowed_targets` 和协议参数。外部协议还要提供关节顺序与装配信息 |

YAML 接受 `.yaml` 和 `.yml`。四类配置都可以在根节点填写以下字段。JSON 文件使用同名对象。显示字段可省略，默认显示文件名。相同标签会追加文件名。

```yaml
allowed_targets: [simulator]
workbench:
  label: 跟踪实验 A
  label_en: Tracking A
  description: 仅仿真，使用新权重
  description_en: Simulation with updated weights
  order: 20
```

`workbench.url` 可填写 HTTP 或 HTTPS 模型来源。工作台在控制器帮助中展示 WBC 模型链接。说明随选择框悬停显示。`order` 为整数，默认 1000，数值小的优先，同值按文件名排序。`allowed_targets` 支持 `simulator` 和 `robot`，只能进一步限制后端和策略原有的权限。展示信息不参与控制状态或硬件授权。

修改初始选择时再编辑机型入口。WBC、Planner、Retarget 默认项见 [robot.yaml](robots/g1/robot.yaml)，推理按目标在 [reference.yaml](robots/g1/reference.yaml) 的 `vla_configs` 中指定。已有选择按装配和目标保存。新增配置不需要改默认项。具体操作见[工作台 Skill](../docs/skills/sim2real/references/workbench.md)。

### G1 全身控制

| 配置 | 参考输入 |
| --- | --- |
| [MimicLite v1.1](robots/g1/wbc/mimiclite_v1_1.yaml) | G1 关节参考，默认跟踪 |
| [Humaniom-WBC v1.0](robots/g1/wbc/humaniom.yaml) | G1 关节参考与四个身体部位的运动学反馈 |
| [SONIC v1.1](robots/g1/wbc/sonic_v1_1.yaml) | G1 关节参考 |
| [Anchor 1](robots/g1/wbc/anchor_1.yaml) | 从 G1 参考提取五点目标 |
| [ScaleBFM XL](robots/g1/wbc/scalebfm.yaml) | G1 关节参考 |

这些配置共用 Velocity。策略的 `backend` 指定实现，`role` 区分速度控制与跟踪，`flow` 负责状态和切换。模型与校验文件按[模型准备说明](../src/control/wbc/scripts/README.md)放入 `checkpoints/`。

自定义配置使用独立文件名，保持 `robot` 与装配一致。工作台从模块目录发现配置，按机器人及输入类型筛选。加入默认发行版时同步更新模块显示信息和测试，归档会检查 WBC、Retarget 和 Planner 的文件清单。保存过的配置若已删除，请先重新选择再启动控制。

## 多机器人身体运行

[独立机型包](../src/core/description/README.md)通过 `robot.json` 声明配置。
加载工作区和外部包环境后，使用 `python3 scripts/robot.py list` 查看可选机型。
`python3 scripts/robot.py describe demo_bot` 显示资产、驱动、关节及配置路径。
实例 YAML 的 `robot` 填注册 ID。未填的 `reference_config`、`retarget_config`、`wbc_config`
从已安装机型中读取，显式路径相对于实例文件。仅使用仿真或工作台时可省略未接入的模块。
采集、转换均按机型独立配置。可参考 [Demo Bot](../src/hardware/examples/demo_bot/configs/recorder.yaml) 实现标准平台录制。
导出按任务 `collection.json` 中的 `profile.robot` 选取 `export.yaml`，与当前工作台选择无关。
旧版未保存身份的原生 G1 任务沿用 G1 配置。每份录制应只匹配 `sources.body_state.topics` 里的一个目标。

```bash
.venv/bin/python scripts/runtime.py --config configs/robots/g1/robot.yaml --dry-run workbench
.venv/bin/python docs/skills/sim2real/scripts/inspect_setup.py --robot g1 --hand revo2 --preflight simulator
```

多实例分别设置不同的实例名、ROS 域、端口和状态目录。详细接入步骤见 [Sim2Real Skill](../docs/skills/sim2real/SKILL.md)。

## 转换配置

[转换配置目录](conversion/)下每个 YAML 对应一个 Workbench 选项，文件名去掉扩展名就是配置 ID。
按录制时的机型加载[本机或默认](#采集方案) `export.yaml` 中的消息映射和输出字段，再应用所选转换方案。
默认使用 [lerobot_default](conversion/lerobot_default.yaml)。[lerobot_15hz](conversion/lerobot_15hz.yaml)
降低采样率并调整 H.264 编码参数。[lerobot_all_states](conversion/lerobot_all_states.yaml)
保留所有控制状态和暂停期间的有效帧，仍检查必需信号。

三种方案都在选段和筛帧后检查 `outputs` 中的相机。LeRobot 数据集共用一套字段，每个输出片段都至少有一帧可解码且符合时效要求的图像，才保留该可选视角。
缺失的可选相机不写视频、字段和统计量，`conversion_report.json` 的 `omitted_cameras` 按来源列出缺少有效图像的输出片段编号（从 0 开始）。相机组合不一致时可分批导出，保留各批次独有的视角。
保留视角中的零星缺帧或坏帧沿用黑帧占位，范围见 `episodes[].quality_frame_ranges`。
必需相机仍参与帧筛选。若采集方案完全不录相机，需在本机 `export.yaml` 同时删除相应的图像 `sources` 和 `outputs`，或将其设为可选，否则默认必需的头部 RGB 缺失会导致无可导出帧。

- `label` 包含 `zh-CN`、`en` 两种显示名称，`workers` 为 1 到 32 个并发转换线程。
- `settings` 只填写需要替换的字段。可配置 `fps`、`max_age_s`、`image_size` 和 `selection`。
  `selection: null` 关闭控制状态和暂停筛选。
- `settings.video` 同时指定 `crf`（0–51）和 `gop`（1–1000），默认分别为 18 和 2。
- `settings.outputs` 整体替换训练字段映射，可选择相机、状态和动作字段。字段名须匹配机型已声明的来源。
  各相机的必需性、ROS 话题、消息适配器仍由机型配置决定。

重新打开转换窗口即可发现新增配置。运行 `.venv/bin/python scripts/collection/convert.py --profiles` 查看选项。
