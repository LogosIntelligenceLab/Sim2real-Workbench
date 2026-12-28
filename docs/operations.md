# 运行与排障

用于启停模块、部署服务和排查实时问题。先确定目标是真机还是仿真、是否带手、
所选 WBC 配置，以及哪些任务正在运行。

## 入口与进程

| 用途 | 入口与说明 |
| --- | --- |
| 初始化本机配置 | `bash scripts/init_local_configs.sh`；只补缺失文件，填写方法见[配置说明](../configs/README.md) |
| Workbench | `scripts/services/workbench.sh`；任务归属和重启行为见 [Workbench README](../src/workbench/README.md) |
| Reference | `scripts/reference.sh`；通过 `--initial-mode` 指定 Retarget、Planner 或 VLA |
| 真机 WBC | `scripts/wbc.sh --check`、`--check-live`、`--run`；具体语义见 [WBC README](../src/control/wbc/README.md) |
| 仿真 WBC | `scripts/simulator_wbc.sh`，连接已启动的 C++ 模拟器，不连接真机 I/O |
| 语音播报 | [统一语音服务](../src/hardware/voice/README.md)，检查驱动状态、工作台语言和消息队列 |
| 常驻设备服务 | [服务说明](../scripts/services/README.md)，服务定义在 `scripts/services/systemd/` |
| SV1 相机与 PICO 视频 | 见本文[相机与视频部署](#相机与视频部署)，相机服务安装脚本会启动硬件服务 |

不要把启动真机 WBC 当作只读检查：`--run` 会释放高层运动服务并发送低层命令。
接入、编译、排障或仿真任务本身不包含启动真机运动或切换在用策略；已有明确授权按其范围执行。
如遇 `wbc-live-disabled` 阻断，先调查原因，不移除文件绕过。真机不能同时有两个命令发送者。
该文件属于用户本机状态，可能保留其他工作区版本留下的原因；以文件实际内容为准。
确认原因为已解决的适配缺失时，核对安装版型号、模型预检与只读 LowState 后，
将原文件和核对证据归档到任务 `out/`，再恢复用户手动启动入口。不要让启动脚本忽略
禁用文件；硬件异常、试机失败等原因仍需按对应问题调查。只读检查不释放运动服务，
归档标记也不自动启动 WBC。

Workbench 启动日志报 `eth0: does not match an available interface` 时，先用
`ip -br link`、`ip -br addr` 核对机器人网段是否落在另一接口。为避免 `eth0/eth1`
编号变化，在本机 `runtime.env` 中按 MAC 固定网口，方法见[配置说明](../configs/README.md#本机初始化)。
只需让后续启动入口重新加载环境；不要在 WBC 或采集运行时在线重命名网卡或重启网络。

## 核对机型与手部

在已加载机器人包的终端运行 `python3 scripts/robot.py describe g1 --hand none`。
`hand_options` 列出可选手部。将 `none` 换成手部 ID 后，核对 `hand_asset`、`hand_driver` 和各侧的 `hand_sides`。
同一实例的 Reference、WBC、仿真器与录制应使用一致的装配。配置方式见[机型与手部](../src/core/description/README.md#身体与手部装配)。

工作台切换装配不会切换独立运行的设备服务。换手前停止相关任务和原手部服务，按[手部桥接说明](../src/hardware/hand/README.md#核对机器人和手部装配)
设置新驱动，通过 `--check-driver` 核对侧别与关节顺序。启动设备后可在加载环境的终端执行
`install/robot_workbench/lib/robot_workbench/check_hands ROBOT HAND_ID wbc`，只读核对在线设备和位置控制能力。
只采集时用 `collection` 代替 `wbc`。若控制期间任一手失联或重新连接，排查后重新启动 WBC。
使用外部跟踪策略时，先按实际装配执行
`scripts/wbc.sh --robot ID --hand HAND_ID --config FILE --check --json`。如报告目标或装配不匹配，
检查[插件兼容清单、插件授权与部署目标](../src/control/wbc/README.md#外部策略接入真机)。
离线检查不会验证实际机械装配和设备状态。

## 温度与语音

用 `scripts/services/temperature.sh --check` 和 `scripts/services/voice.sh --check` 核对配置。运行后按[温度指南](skills/sim2real/references/temperature.md)核对所有来源，检查 `data/temperature/<robot>/temperature.log` 和[语音状态](skills/sim2real/references/voice.md)。仅更换插件时重启对应用户服务，工作台预览和设备控制可以继续运行。

## 真机实时调度预检

在实际运行 WBC 的账号、容器或服务环境中执行。以下示例使用 G1 身体版和已安装的 MimicLite v1.1，可替换成实际配置。

```bash
./scripts/wbc.sh --body-only --config configs/robots/g1/wbc/mimiclite_v1_1.yaml --check-live
```

`--check-live` 核对本机网卡、模型及配置。启用实时调度时，WBC 还会将一个临时子进程提升到指令线程所需的优先级 3，回读验证并回收子进程。检查不连接机器人，不释放运动服务。仅核对模型可用 `--check`，附加 `--realtime on` 可一并验证本机调度权限。仿真默认不申请实时调度。

收到 `realtime_failed` 或 `WBC realtime preflight failed` 时，先看原始错误。Workbench 在「查看 JSON」的 `issues[].detail` 中保留诊断。

| 现象 | 排查和处理 |
|---|---|
| 找不到 `/usr/bin/chrt` | 检查运行环境是否安装了提供 `chrt` 的 util-linux 工具 |
| `sudo` 要求密码或拒绝执行 | 普通账号通过 `sudo -n` 执行调度命令。用 `sudo -n -l` 核对启动账号的授权，由管理员按最小权限配置非交互执行。不要为整个工作台授予无限制的 sudo 权限 |
| `Operation not permitted` | 核对执行调度命令的进程是否有 `CAP_SYS_NICE` 或足够的实时优先级额度。用 `ulimit -r` 和 `grep '^Cap' /proc/self/status` 查看当前环境。容器中的 root 也可能受宿主机限制 |
| 实时带宽为零或无法写入 CPU 组 | 检查部署服务的 CPU cgroup 和宿主机实时带宽。在部分 Jetson 的 cgroup v1 环境，WBC 会尝试将目标线程移至有实时带宽的根 CPU 组，需由管理员核对相应权限 |

如果普通账号已有管理员部署的受限调度助手，可在 `configs/local/<robot>/runtime.env` 中设置
`SIM2REAL_WBC_REALTIME_HELPER` 为其绝对路径。文件应由 root 持有，组和其他用户不可写，使用实际文件路径。
WBC 通过 `sudo -n` 调用 `助手路径 promote TID 角色`，角色 `ros`、`control`、`io` 分别要求优先级 1、2、3。
助手需自行验证调用者及线程归属，并在需要时处理 CPU 组带宽。只选用已授权且满足该协议的助手。
WBC 会回读策略和优先级，调用失败直接报错。未设置时沿用原有 CPU 组和 `chrt` 路径。

修复后用相同身份重新预检。`--run` 在探测 LowState 和释放运动服务前执行预检，实际控制线程仍会逐一校验优先级。失败时启动中止，不自动降级。`--realtime off` 仅用于显式诊断。

### 新机配置受限调度助手

如果用户服务下的 `--check-live` 报权限错误，管理员可以审核并部署本仓库的 [Linux 调度助手](../src/control/wbc/scripts/realtime_helper.py)，无需其他项目的程序或授权。先核实实际运行账号、系统 Python 3、sudo 和内核的实时带宽。此方案允许获授权账号为自身调用进程、其线程或直接子进程申请固定的 FIFO 优先级 1–3。cgroup v1 中当前组的实时预算为零时，助手还会将目标线程移到有带宽的根 CPU 组。它验证 UID 和进程关系，不能鉴别用户自编的程序。只向可信的专用运行账号授权。

以下是**管理员操作**。不要在没有授权时执行。示例从部署账号的仓库目录开始。先运行无特权测试，审核源码和安装路径。若已有助手或同名规则，先比较并备份，由管理员决定是否更新。

```bash
python3 src/control/wbc/test/realtime_helper_test.py
id -un
sudo install -d -o root -g root -m 0755 /usr/local/libexec/sim2real
sudo install -o root -g root -m 0755 src/control/wbc/scripts/realtime_helper.py \
  /usr/local/libexec/sim2real/wbc-realtime
sudo visudo -f /etc/sudoers.d/sim2real-wbc
```

将下方的 `robotuser` 替换为实际部署账号。只允许调用这一个由 root 管理的程序，参数由助手严格校验。不要授权解释器、任意 chrt 或 tee。

```text
robotuser ALL=(root) NOPASSWD: /usr/local/libexec/sim2real/wbc-realtime
```

执行 `sudo visudo -c` 核对完整策略。在 `configs/local/<robot>/runtime.env` 中写入以下配置，再以运行账号从新终端重复 `--check-live --json` 和工作台在线预检。失败时核对父进程链、CPU 组及日志，不放宽规则。变更不会自动启动工作流。

```bash
SIM2REAL_WBC_REALTIME_HELPER=/usr/local/libexec/sim2real/wbc-realtime
```

回退时先确认工作台空闲，恢复原环境文件，由管理员撤销本次新增的授权和助手并重新验证规则。仓库中的脚本更新后，已安装的 root 副本需要重新审核和安装。

## 确认改动实际生效

源码、构建输出、安装文件和运行进程分别检查。WBC 启动脚本使用 `install/` 下的程序；
模型和配置在进程启动时加载。修改文件或构建完成，不代表旧进程已经更新。
需要核对时查看进程命令行、`/proc/<PID>/exe` 和安装路径；构建与安装的 RPATH
可能不同，不单凭二进制哈希不同判定安装错误。

重启只作用于本次任务涉及的进程。Workbench 网页服务与其分离任务具有不同生命周期，
重启网页服务不会重启既有 Retarget 或 WBC；外部终端启动的任务保留原有管理归属。
更新 Workbench 命令生成逻辑后，需要让网页服务加载新版本，再确认实际子进程参数。
保留现有采集任务和数据，不通过保存、丢弃或 Reset 来顺手清理现场。

## 排查输入与控制链路

先加载 `source .env`，使用日志、`ros2 topic info -v`、`ros2 topic hz`
及当前状态核对真实发布者、类型、频率与数据新鲜度。不要把 topic 存在或
模式名切换成功视为策略已经在推理。

- 检查机器人参考 `/robot/reference`。使用 PICO 时，检查 `/pico/body_raw` 与 `/pico/controllers` 的单一发布者、时钟和流 ID。
- 沿原始 PICO、Retarget、参考缓存、WBC、RobotIO、Viewer 分段检查；区分输入陈旧、播放积压、控制周期不足和显示延迟。
- SONIC 日志中的 `first_reference_age_ms`、`control_hz`、`max_command_interval_ms` 用于观察消费与控制时序；参考窗口跨度和首参考年龄都不等于人体到机器人的端到端响应时延。
- 数学对齐后仍有异常时，继续核对资产、初始化、时间推进和运行负载；不直接缩短模型窗口或更换权重来掩盖接入问题。

切换 XR 服务会中断现有 TCP 会话。用 `ss -lntp` 核对 63901 的监听进程，再用 `ss -ntp` 检查是否已建立连接。
若只有监听、没有输入，在头显端重新连接目标主机的 PC Service，逐路确认人体和手柄消息在更新。
XR 会在客户端连接前创建发布者。视频回传也可独立工作，两者都不能证明有实时人体输入。

XR 接收服务有输入时每 5 秒输出 `PICO timing`：包/人体帧频率，接收间隔、SDK 时间戳间隔、
队列等待、解码与五路 ROS 发布总耗时的平均值/P99/最大值，尖峰计数、解析失败和累计队列丢包。
任一耗时超过 50 ms 输出 `PICO timing spike`，普通告警限每秒一条，达到 200 ms 的事件不受此限制，周期统计仍计入全部尖峰；
连续 250 ms 未收到数据会输出 `PICO receive idle`。重连和 SDK 时钟回退单独记录，
不当成延迟尖峰。日志同时进入 ROS 的 `~/.ros/log/RoboticsServiceProcess_*.log`。

接收与参考目标是否变化应分别检查。原始身体持续更新、缓存 `queued_frames` 非零，
但 `pico_buffer.phase=manual_resume_required` 时，Reference 在主动保持目标；来源切换、
设备时钟重置或 Retarget 拒绝求解都可能触发该状态。按当前机器人状态与操作者意图恢复
Reference，再核对 `holding`、参考姿态内容和缓存欠载计数，不把稳定发布相同目标误判为网络断流。

`rx_gap_ms` 是主机收到 SDK 状态回调的间隔，包含无线传输及 SDK/Qt 调度；
`sdk_gap_ms` 只比较设备自身相邻时间戳，二者不是同步时钟，不能相减当作端到端时延。
接收间隔大而 SDK 间隔正常时，继续检查网络/SDK 接收路径；`queue_wait_ms` 或
`decode_publish_ms` 大时检查本机接收工作线程和 ROS 发布。需要区分网卡到包与回调停顿时，
另外采集带内核时间戳的包到达记录。此日志不证明人体姿态内容一直更新或机器人实际执行正常。

PICO USB 对照可在连接头显并授权 USB 调试后使用
`adb reverse tcp:63901 tcp:63901`，头显 PC 服务地址填 `127.0.0.1`；
这是 [XRoboToolkit 上游给出的连接方式](https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python/issues/28)。
先测 USB 到工作站接收器，再用双向原始 TCP 转发到机器人，保留机器人本机 XR 时间戳。
不直接跨主机转发包含单调时钟的 ROS 消息。USB 仅排除 PICO 无线段；若工作站到机器人仍
使用 Wi-Fi，该段抖动仍可能存在。视频走独立的 13579 端口，姿态 USB 转发不自动转发视频。

USB 设备已枚举不代表姿态已走 USB，应同时核对 `adb reverse --list` 和接收端 TCP 对端。
工作站已有接收器占用 63901 时，透明转发器可监听本机 63902，并用
`adb reverse tcp:63901 tcp:63902` 接到机器人 63901；不要让两个程序争用同一监听端口。
修改映射不会迁移既有 TCP 连接，须在适合切换的控制和录制状态下重连后再验证实际路径；
拔出 USB 后也应重新确认连接是否回到了无线，分开统计重连间隔与连接内停顿。

## 仿真与采集

集成测试使用独立 ROS Domain、ZMQ 和 Viewer 端口，避免接入正在使用的现场链路。
参数从当前测试脚本发现。真机与仿真共用[本机或机型录制配置](../configs/README.md#采集方案)，独立录制用 `--config` 指定文件，用 `--target robot` 或 `--target simulator` 选择目标。

模拟器默认存在弹力绳辅助。判断自由根动态行为前，要明确关闭并确认；
`native_sim_runtime.py` 提供 `--free-root`，以当前实现为准。
文件首帧初始化、从 Velocity 切入、真人实时输入是不同场景，分别定位问题。
仿真机器人资产、惯量和力矩上限由共享 Description 模型决定，不随 WBC 策略切换。
公共 Simulator 使用 0.005 秒步长、`implicitfast` 和执行器内 PD；目标、增益与前馈
来自 WBC，最终力矩按共享资产限幅。数值积分修正适用于所有策略。
训练资产与部署机型不同属于需要验证的模型差异，不通过覆盖仿真惯量来消除。
录制器能够启动不代表必需话题齐全；检查保存后的 MCAP 和实际数据范围。
日志、录制、轨迹和复现记录放在 Git 忽略的 `out/<任务>/` 或 `data/` 中。

## 相机与视频部署

G1 的[头部相机支架（宇树 SV1-25）](../hardware/g1/head_camera/)和[腕部相机支架（迎龙鑫 S858）](../hardware/g1/wrist_camera/)均提供 STL 文件。

`./install.sh camera` 可独立安装采集节点。按[本机驱动配置](../configs/README.md#设备驱动)选择相机，
用 `scripts/services/camera.sh ID --check` 检查驱动和设备匹配，按[服务说明](../scripts/services/README.md)
安装 `sim2real-camera@ID.service`。外部 ROS 图像源可直接用于预览和视频回传。

SV1 部署脚本适用于 Ubuntu 20.04、aarch64、ROS 2 Humble 和 USB ID
`1bcf:2cd1` 的头部相机（1856×800、30 FPS）。普通 UVC 相机或第三方 ROS 驱动请走
[其他相机接入流程](../src/hardware/camera/README.md#接入其他相机)，跳过此部署脚本。
使用 SV1 时先按[真机部署指南](deployment.md)准备依赖、构建环境和 `.venv`，
按[相机说明](../src/hardware/camera/README.md)准备外部 `UNITREE_CAMERA_SDK`，再执行：

```bash
bash scripts/init_local_configs.sh
# 先填写 configs/local/g1/runtime.env 中的网卡和相机参数。
scripts/services/install_camera_video.sh
```

相机服务安装脚本会构建相机、视频节点和 SV1 初始化器，安装并启用服务，等待真实 JPEG。
初始化器使用 OpenCV 4.2，构建时需能从 apt 源下载 `4.2.0+dfsg-5` 包；
其动态库独立放在 `~/.local/libexec/sim2real/opencv42`，不替换系统 OpenCV。
通用 `scripts/services/install.sh camera video` 只安装服务定义，区别见[服务说明](../scripts/services/README.md)。

默认 SV1 配置按 USB ID 找到唯一的 `video-index0` 节点；多个同型号设备时，在
`configs/local/g1/runtime.env` 中用 `SIM2REAL_CAMERA_DEVICE` 指定稳定的
`/dev/v4l/by-id/` 路径。`SIM2REAL_CAMERA_USB_ID` 仅更改匹配条件，
`driver: sv1` 才会执行 SV1 初始化。ROS 网卡由 `SIM2REAL_ROBOT_INTERFACE` 设置。

默认腕部相机使用 `sim2real-camera@left_wrist_rgb.service` 和 `sim2real-camera@right_wrist_rgb.service`，分别由
`SIM2REAL_LEFT_WRIST_CAMERA_DEVICE`、`SIM2REAL_RIGHT_WRIST_CAMERA_DEVICE` 绑定
稳定设备路径，以 1280×720、30 FPS 持续发布 ROS 图像和帧元数据。
安装和启用见[服务说明](../scripts/services/README.md)。Workbench 的相机按钮只启动
预览器；腕部采集服务运行后，预览器才会发现对应话题。开机自启依赖用户服务管理器，
无人登录也需运行时检查 `loginctl show-user "$USER" -p Linger`。
相机采集线程只向有界的最新帧队列投递；订阅者查询、JPEG 发布和原始图解码由
输出线程执行，避免 DDS 发布者锁阻塞设备取帧。输出变慢时检查元数据中的
`compressed_dropped`／`raw_dropped`，设备输入缺帧检查 `driver_sequence_gaps`。
多路相机同时采集需检查 `lsusb -t` 的上行分支；USB 2.0 相机共用一个 Hub 时可能
因带宽预留不足报 `No space left on device`，应分开 USB 上行连接后同时验证实际图像。

S858 腕部相机（USB ID `1bcf:2cd2`）可使用受限的 MJPEG 等时带宽档位，
保持 1280×720、30 FPS，同时减少 USB 上行预留。L4T 35.3.1、
`5.10.104-tegra`、aarch64 的安装入口为：

```bash
sudo -v
bash src/hardware/camera/scripts/install_s858_uvc.sh
```

安装器从固定的 NVIDIA 内核源码提交构建 UVC 模块，将覆盖模块放入
`/lib/modules/$(uname -r)/updates/sim2real/uvcvideo.ko`，保留原厂模块；
将 `src/hardware/camera/drivers/uvc/s858-uvc.conf` 安装到 `/etc/modprobe.d/sim2real-s858-uvc.conf`。
参数 `s858_mjpeg_payload_cap=944` 对应每 125 微秒 944 字节，即每路约
60.4 Mbps 的第 6 档，只作用于该型号的 USB 2.0 MJPEG 流；
它是 USB 端点容量，不修改 JPEG 编码质量、请求分辨率或请求帧率；
实际持续帧率仍需测量。
模块已加载时，临时修改 `/sys/module/uvcvideo/parameters/s858_mjpeg_payload_cap`
只影响随后重新开启的视频流；录制器空闲时重启对应腕相机服务即可对照档位，
不必重载整个 UVC 模块。测试后恢复原参数和视频流，并从 USB 接口的
`bAlternateSetting` 核实实际档位，不能只看参数值。
`bad_buffers` 只统计送到用户态后拒收的帧；内核默认会提前丢弃部分损坏帧，
因此该计数为零不能证明 USB 无丢包，需结合驱动序号间隙和内核 UVC 诊断。
该参数随模块自动加载，相机继续使用既有的用户服务开机自启。
安装不会重载正在使用的驱动；运行中首次切换驱动须等当前录制段结束，再停止三路
相机服务、重载模块并启动服务。如启动镜像包含 UVC 模块，还需更新对应的
initramfs，避免根文件系统配置生效前已加载旧模块。
内核升级后需针对新版本重新构建和验证，不能直接复用此二进制。

回退时先将相机分配到足够的 USB 上行分支，删除上述覆盖模块和
`/etc/modprobe.d/sim2real-s858-uvc.conf`，执行 `sudo depmod -a`；
下次模块加载即恢复原厂驱动。变更后同时验证三路图像、实际帧率、坏帧和驱动序号
间隙；动态复杂画面仍需单独测试，不能只凭设备节点存在判定成功。

PICO 视频服务优先使用 `configs/local/g1/video/pico-video.yaml` 中的 `streams`，默认还会发现其他压缩图像话题。设置 `discover_topics: false` 可限制到配置列表。
`scripts/services/video.sh --check` 校验配置。每路使用同一 TCP 端口的独立连接，默认端口 13579。
新版 GENERIC 客户端通过「Preview」选择布局和每窗 Topic，同一 ID 共享连接，未显示的通道不传输。旧版仅头部及三路同看模式依赖默认 ID。
[客户端构建与安装](https://github.com/SuLvXiangXin/XRoboToolkit-Unity-Client/blob/generic-video/Docs/generic-video_zh.md)独立于 ROS 构建。
本机 `POST /source` 可按 `camera_id` 临时切换某一路，持久配置修改后重启 `sim2real-video.service`。
关闭预览不停止相机发布或录制。协议和兼容行为见 [Video Sender](../src/hardware/pico/video_sender/README.md)。

PICO 画面延迟时，分开检查相机帧龄、实际发送帧率和无线传输。`/health` 中的
`fps` 是配置上限；用间隔采样的 `received`、`sent` 增量计算实际帧率，注意同一路
有多个接收连接时 `sent` 为累计发送数。结合 `ss -tinm 'sport = :13579'` 查看
Send-Q、RTT、重传及拥塞窗口。TCP 超时重传并不单独证明整条无线链路暂停：
同一时间窗口还需核对 PICO 姿态连接、到 PICO 和路由器的 ping，以及必要时的
USB 传输完成情况，区分单个视频连接滞留、整机链路停顿和应用处理延迟。
结合接收端 STATUS 的 `received`、`decoded`、`displayed` 增量区分完整帧接收不足、
解码不足和显示不足。发送线程若停在 `sk_stream_wait_memory`，表示 TCP 发送受背压；
仍需查明对端确认为何延迟，不能据此判定 JPEG 解码或无线驱动故障。
发送端以 ROS 收帧时间加 500 毫秒作为整帧写入的绝对截止时间，部分写入不会延长它；
超时会重置该视频连接，接收端重连后取最新帧。该预算只约束应用写入 TCP，
不能丢弃已经进入对端接收缓冲的数据，也不约束完整帧的网络确认或显示时间。
PICO 的 `display_age_ms` 从完整帧接收后计龄，不包含此前的传输排队，
因此不等于采集到显示的端到端时延；Unity 帧率也不等于视频帧率。
怀疑接收端软件时，在无线设置不变的条件下记录收包、JPEG 解码和画布提交耗时，
并核对视频线程实际优先级及 GC，再用单一变量对照验证。

原始 JPEG 的带宽按「平均帧大小 × 实际帧率 × 8」估算，另计腕部、网页预览和
其他无线流量。用仅头部、三路、不同网页预览数量分别采样，避免将模式变化归因于
网卡设置。可用 `iw dev wlan0 get power_save` 和网卡驱动状态核对省电；
`sudo iw dev wlan0 set power_save off` 可在线对照而无需重连。确认采用关闭省电时，
用 `nmcli connection modify <Wi-Fi连接名或UUID> 802-11-wireless.powersave 2` 持久化，
但仍需验证重传和卡顿是否改善，不将该设置视为根因证明。
用 `lsusb -t` 核实网卡的实际 USB 速率，不能用无线协商速率代替吞吐测量。
全无线部署应核实两端实际频段及路由器的无线调度配置，SSID 相同不代表频段相同。
仍怀疑无线兼容性时，可通过同一网卡、相同视频负载的 Wi-Fi 5 / Wi-Fi 6 对照继续定位；
无线网卡模式切换与驱动重载会中断 PICO 姿态输入，留到停止跟踪且结束当前录制段后。

降低预览带宽可在每路设置 `fps`、`preview_max_width` 和 `preview_jpeg_quality`，示例见 [Video Sender 的低带宽预览](../src/hardware/pico/video_sender/README.md#低带宽预览)。
这些参数只调整发送给 PICO 的画面，不改变相机采集或录制。缩放与重编码会增加机器人 CPU
处理量，需结合 `/health` 的 `preview_encode_ms`、实际发送码率及姿态尖峰对照验证。

```bash
systemctl --user status sim2real-camera@head_rgb sim2real-video
curl http://127.0.0.1:13581/health
source .env
.venv/bin/python src/hardware/camera/test/check_camera_stream.py
.venv/bin/python src/hardware/pico/video_sender/test/check_video_sender.py
```

视频探针检查默认通道，传 `--camera-id ID` 检查指定通道，传 `--all` 逐路验证。健康接口的 `cameras` 字段报告各路连接和发送计数。
无帧时检查设备节点、电源、网卡与相机服务日志。相机有 10 秒无有效帧看门狗，
设备断开或初始化失败时服务会退出重试；SDK、系统或 OpenCV 不匹配时先修复构建条件。
更换机器人后在目标硬件检查真实图像，并确认断电重启后的恢复。
独立构建初始化器的入口为 `src/hardware/camera/scripts/build_sv1_opencv42.sh`。

## 本地导出与回放 G1 仿真片段

先通过 `./install.sh dataset` 或完整仿真组合安装[数据工具](../src/data/dataset_tools/README.md)。

将 `RAW` 改为包含 `episodes/` 和 `collection.json` 的任务目录，使用新的输出目录。以下命令与 Workbench 使用相同的[导出配置](../configs/README.md#转换配置)和已保存的任务指令。旧任务缺少 `export_task` 时补充 `--dataset-name 任务名_YYYYMMDD` 和 `--instruction "实际指令"`，任务名使用英文、数字、下划线或连字符。

```bash
export SIM2REAL_ROBOT_INTERFACE=lo
source .env
export RAW="$PWD/data/teleoperation_data/raw/reach_XXXXXXXX"
export DATASET="$PWD/out/lerobot/$(basename "$RAW")"
mkdir -p "$(dirname "$DATASET")"
.venv/bin/python scripts/collection/convert.py --raw-root "$RAW" --output-dir "$(dirname "$DATASET")" --workers 1
.venv/bin/python -m robot_dataset_tools.lerobot_viewer "$DATASET" --port 8083
```

打开 [localhost:8083](http://127.0.0.1:8083) 检查视频和关节轨迹。`dataset`、`simulation` 和 `full` 组合均安装回放所需依赖。也可在[工作台的片段库](../src/workbench/README.md)点「转换」，数据集保存在本机。
