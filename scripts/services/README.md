# 部署与常驻服务

本目录集中维护常驻服务的安装、启动适配及 systemd 定义。运行参数放在
`configs/`，模块专用构建和检查放回对应源码包。

| 位置 | 职责 |
| --- | --- |
| `scripts/services/systemd/` | 可提交、可复用的用户服务定义 |
| `scripts/services/install.sh` | 统一安装服务定义和启动链接 |
| `scripts/services/install_camera_video.sh` | SV1 相机和视频的专用完整部署：构建、安装、启动、验收 |
| `src/hardware/camera/test/`、`src/hardware/pico/video_sender/test/` | 对应模块的真实相机帧和视频协议检查 |
| `scripts/test/` | 不连接硬件的安装与启动入口测试 |
| `scripts/` | 项目级环境初始化、工作台启动衔接和数据传输 |
| `configs/` | 每个机型在 `robots/<robot>/services/` 声明模板与驱动清单，本机值在 `local/<robot>/` |
| `docs/` | Agent 工作约定、运行排障与硬件部署说明；入口见 [AGENTS.md](../../AGENTS.md) |

`sim2real-camera@.service` 和 `sim2real-hand@.service` 根据实例名加载[本机配置](../../configs/README.md#设备驱动)。
每个独立采集节点只启动一个 `sim2real-camera@<ID>.service`，ID 对应 `cameras.yaml` 的键，设备内的多路图像共用该实例。
手部实例从 `configs/local/g1/hand/hands.yaml` 选择同名条目。驱动参数由 `driver_config` 引用。
切换手部驱动前停止使用该手的控制和录制任务，分别检查两侧配置，更新后按实例重启。
将 `/hand/left/capabilities` 和 `/hand/right/capabilities` 与对应的 `status` 核对，要求连接有效、流 ID 一致。
`sim2real-video.service` 可以单独订阅外部 ROS 图像，启动它不会连带启动相机。
在 `configs/local/g1/video/pico-video.yaml` 配置[各路视频与在线切换](../../src/hardware/pico/video_sender/README.md#在线切换话题)。
常驻服务启动均经过 `scripts/services/`，服务定义不写用户名、项目绝对路径或设备参数。
启动脚本按自身真实路径定位项目，因此项目可放在不同目录。

## 注册服务和只读检查

每个常驻服务有三份文件，名称使用同一个模块 ID。安装器和[整机检查工具](../../docs/skills/sim2real/scripts/inspect_setup.py)从 `systemd/sim2real-*.service` 发现服务，不需要再维护模块列表。

1. 在 `systemd/` 添加 `sim2real-<模块>.service` 或 `sim2real-<模块>@.service`。后者按实例启动，使用 `%i` 传入配置 ID。一个模块只选一种形式。
2. 提供可执行的 `<模块>.sh`，按真实路径加载环境。检查参数必须只检查配置和依赖，不能启动常驻进程、运动、试音或录制。
3. 在 [checks/](checks/) 添加 `<模块>.conf`。单行以空格分隔，第一个字段为只读参数 `--check` 或 `--check-driver`，第二个字段为本机主配置文件名，省略 `.yaml`。无主配置的单实例服务可省略第二个字段。`--preflight` 保留给工作台的临时状态目录与 JSON 预检协议。

例如 [camera.conf](checks/camera.conf) 声明 `--check cameras`。初始化器将 `cameras.yaml.example`、`cameras-*.yaml.example` 和 `camera-*.yaml.example` 放入所选机型的本机 camera 目录。名称前缀必须唯一。完整检查把主配置顶层的每个键作为实例 ID，按 `camera.sh ID --check` 检查。实际安装的设备由部署方盘点，未使用的模板占位项应在本机配置中删除。

新增服务后运行 `scripts/services/install.sh --dry-run` 和 `.venv/bin/python scripts/test/inspect_setup_test.py`。用[完整预检](../../docs/deployment.md#6-离线预检)确认缺少该服务时会明确报错，并在上线后核对每个单元和真实数据。

## 安装服务定义

先按[真机部署指南](../../docs/deployment.md)构建程序，运行 `./scripts/init_local_configs.sh` 补齐缺失的
本机文件，再按 [配置说明](../../configs/README.md) 填写 `.env` 和本机参数。在项目根目录执行：

```bash
# 预览全部链接，不写文件，也不调用 systemctl。
./scripts/services/install.sh --dry-run

# 安装全部服务定义；也可指定 camera video xr workbench hand temperature voice 中的模块。
./scripts/services/install.sh
./scripts/services/install.sh workbench temperature
```

安装器在 `~/.config/systemd/user/` 创建服务链接，在
`~/.local/libexec/sim2real/` 创建指向 `scripts/services/模块.sh` 的稳定启动链接，
然后执行 `systemctl --user daemon-reload`。它不编译程序、不启用服务，也不启动或
重启进程。仅准备文件、稍后再加载时可加 `--no-reload`。

所有单元使用 `sim2real-*` 前缀，安装器只处理本项目的单元和启动链接。
独立名称允许多个项目分别安装。共用设备或端口时，先确认 Workbench 没有运行中的任务，
停止并禁用原项目占用设备的服务，再启用目标项目的对应实例。
用 `readlink -f ~/.local/libexec/sim2real/temperature` 核对启动脚本，
用 `readlink /proc/$(systemctl --user show sim2real-temperature.service -p MainPID --value)/exe`
核对当前进程。其他服务可替换对应名称。

换机时先保存旧单元的 `FragmentPath`、`UnitFileState`、`ActiveState` 和启动链接。
切换前重新读旧工作台 `GET /api/status`，核对模块、录制状态、外部进程和话题。发现控制或录制仍在进行时保留相关服务。
检查用户单元之外的系统级辅助服务，区分设备占用和被动诊断。回退时先停止冲突的新单元，按记录恢复旧链接与启用状态。

用下列命令检查已安装驱动与本机配置。这些检查不会启动采集或向设备写入命令。
`--read-only` 仍会打开设备，检查配置时请用 `--check-driver`。

```bash
source .env
ros2 run robot_camera camera_node --list-drivers
ros2 run robot_hand hand_node --list-drivers
./scripts/services/camera.sh head_rgb --check
./scripts/services/video.sh --check
./scripts/services/hand.sh left_hand --check-driver
./scripts/services/hand.sh right_hand --check-driver
```

确认配置及现场条件就绪后，按需启用和启动。非默认相机和手部实例分别使用
`sim2real-camera@bench_rgb.service`、`sim2real-hand@gripper.service` 等名称。

```bash
systemctl --user enable --now sim2real-camera@head_rgb.service
systemctl --user enable --now sim2real-workbench.service
systemctl --user enable --now sim2real-voice.service
systemctl --user enable --now sim2real-temperature.service
systemctl --user enable --now sim2real-hand@left_hand.service sim2real-hand@right_hand.service
```

无人登录时的开机常驻还需用 `loginctl show-user "$USER" -p Linger` 确认用户管理器会随系统启动。
用 `systemctl --user is-enabled` 和 `is-active` 分别检查各实例，再核对实际数据。
需要 PICO 时先[独立构建 XR](../../src/hardware/pico/xr_service/README.md)，用 `scripts/services/xr.sh --check`
和 `scripts/services/video.sh --check` 预检，再按需启用 `sim2real-xr.service`、`sim2real-video.service`。
只需静默监控时先将本机温度配置的 `alarm.voice` 设为 `false`。语音服务可通过状态文件和只读音量查询验收。

默认腕部配置使用 `camera_node` 的 UVC 驱动，以 1280×720、30 FPS 发布图像和帧元数据。
在 `configs/local/g1/runtime.env` 填写 `SIM2REAL_LEFT_WRIST_CAMERA_DEVICE` 和
`SIM2REAL_RIGHT_WRIST_CAMERA_DEVICE`，使用各自稳定的 `/dev/v4l/by-id/*-video-index0`
路径；先按机器人自身左右核对画面，不按 `/dev/videoN` 的编号判断左右。然后执行：

```bash
./scripts/services/install.sh camera
systemctl --user enable --now sim2real-camera@left_wrist_rgb.service sim2real-camera@right_wrist_rgb.service
```

两路分别发布 `/camera/left_wrist_rgb/image_raw/compressed` 和
`/camera/right_wrist_rgb/image_raw/compressed`，同名相机下还提供 `image_raw` 与
`frame_metadata`。Workbench 相机预览会自动发现这些话题，在预览器内切换。
设备缺失、采集失败或十秒没有有效帧时，服务会退出并重试；设备重新连接后继续使用
配置的设备身份。三路相机需分配足够的 USB 带宽，见[相机运行说明](../../docs/operations.md#相机与视频部署)。

仅 SV1 头摄与视频的首次完整安装使用 `./scripts/services/install_camera_video.sh`；它会启动和
重启相机、视频服务。具体要求见[运行文档中的相机与视频部署](../../docs/operations.md#相机与视频部署)。
服务启动适配脚本集中在 `scripts/services/`；服务通过 systemd 启停。
Workbench 的 `KillMode=process` 保持原有设置，网页进程重启时其已分离任务继续运行。

用户服务从 `configs/local/runtime.env` 读取 `SIM2REAL_ROBOT` 和 `SIM2REAL_ROBOT_OVERLAY`，
写法见[机型安装](../../src/core/description/README.md#先运行独立示例)。只在终端临时导出的变量不会随 `systemctl --user start` 自动传递。
[语音服务](../../src/hardware/voice/README.md)统一播报各模块事件和温度告警。驱动离线时温度采样继续运行。
[温度服务](../../src/hardware/temperature/README.md)按来源隔离读取，使用 `scripts/services/temperature.sh --check` 预检，运行后用 `python3 scripts/robot.py temperature "$SIM2REAL_ROBOT"` 读取快照。日志写入 `data/temperature/<robot>`。

[服务配置选择](config.sh)只读 `configs/local/<robot>/<服务>/<名称>.yaml`。常驻服务由用户服务环境选定机型，切换 Workbench 装配不会切换正在运行的设备。

## 验证

```bash
.venv/bin/python scripts/test/install_services_test.py
./scripts/services/camera.sh head_rgb --check
source .env
.venv/bin/python src/hardware/camera/test/check_camera_stream.py
.venv/bin/python src/hardware/pico/video_sender/test/check_video_sender.py
```

验收探针需要对应硬件和服务运行；安装测试使用临时目录及假程序，不连接机器人。
