# 真机部署与验收

这份指南面向在目标机上操作的工程师和 Codex。从一份[当前项目源码](../README.md)和干净的 Ubuntu 系统开始。在仓库根目录使用 Bash，构建、配置和用户服务均使用同一普通账号。完成时工作台可从操作电脑访问，所有适用的常驻服务随系统启动，真机控制与录制保持空闲。

> 请按 docs/deployment.md 在本机完成 Sim2Real 真机部署。先识别装配，安装依赖并构建，按实际设备启用所有适用的常驻服务。逐项验收并给出工作台地址、证据、缺项和恢复办法。不要启动运动或录制。

[盘点](#1-盘点机器与设备) · [系统环境](#2-安装系统环境) · [驱动和模型](#3-准备驱动和模型) · [构建](#4-构建工作区) · [配置](#5-填写本机配置) · [预检](#6-离线预检) · [上线](#7-启用常驻服务) · [验收](#8-独立验收) · [恢复](#9-交付与恢复)

## 1. 盘点机器与设备

先按[机型接入](skills/sim2real/references/bringup.md)确认机型 ID、装配、RobotIO、控制策略和设备。机型目录提供默认值，`configs/local/<robot>/` 保存本机参数，[服务目录](../scripts/services/README.md)声明可检查和安装的服务。下文把厂商和型号特有的命令标成示例。不能由主机名、网段、ROS 话题或目录中恰好存在的配置推断实体型号。

- 准备当前版本的完整源码和访问上游仓库、软件源的网络。普通 Git 克隆即可。PICO 头显端按[独立客户端说明](https://github.com/SuLvXiangXin/XRoboToolkit-Unity-Client/blob/generic-video/Docs/generic-video_zh.md)准备 XRoboToolkit Video。离线部署可准备同架构、同 ABI 的独立依赖包和校验清单。不要复制其他项目的环境、构建目录、用户单元或机器配置。
- 请管理员提供系统包安装、设备访问、登录前启动用户服务以及受限实时调度所需权限。不要把密码或令牌写入配置、命令记录或验收报告。
- G1 控制器需要授权的 **Velocity** 包。需要规划、SMR、UMR、专有外设或头显时，同时确认对应资产、SDK 和客户端。缺项时继续独立部分，记录受影响的服务或模式。空的模板和未连接的设备不能算通过。
- 上线范围是常驻设备服务和 Workbench。不得自动启动 WBC、释放高层控制、发送手部动作、试播语音、录制或重启整机。保留现有安全禁用标记。检查到控制、采集或其他设备消费者仍在使用时，先做离线工作，协调好停机窗口再切换。

在新登录的 Bash 中检查环境。若启动文件加载了其他 ROS 工作区、Conda 或 SDK，先用不继承这些设置的终端。保留用户会话的 D-Bus 和 XDG 环境。

```bash
root=$PWD
run="$root/out/deploy/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$run" "$root/out/deps"
cat /etc/os-release
uname -m
id
df -h .
free -h
ip -br addr
ip route
lsusb
ls -l /dev/v4l/by-* /dev/serial/by-* /dev/ttyCH* 2>/dev/null || true
ss -lntup
env | grep -E '^(ROS_DISTRO|AMENT_PREFIX_PATH|CMAKE_PREFIX_PATH|VIRTUAL_ENV|CONDA_PREFIX)=' || true
loginctl show-user "$USER" -p Linger | tee "$run/linger.before"
systemctl --user list-unit-files --type=service > "$run/user-units.before"
systemctl --user list-units --type=service --all > "$run/user-state.before"
systemctl list-units --type=service --all > "$run/system-state.before"
```

若缺少盘点工具，安装下一节依赖后补查。记录当前提交或源码包校验值、操作电脑访问的管理 IP、机器人通信网口和 MAC、厂商域、ROS 域、实物装配及序列号。保留原 `.env`、`configs/local/`、相关单元和启动链接的私有备份。检查开机服务对设备、ROS 话题、8090 和所选 Viewer 端口的占用。已有工作台时读取 `GET /api/status`，再查实际进程及外部发布者。

## 2. 安装系统环境

优先使用 Ubuntu 22.04 amd64 或 arm64。按[安装基础环境](development.md#安装基础环境)安装 ROS 2 Humble、Python 3.10、uv、Node.js 22 和系统库。Jetson 保留匹配的板卡系统、驱动和 CUDA。Ubuntu 20.04 使用下方独立分支。

```bash
sudo apt-get install libturbojpeg0-dev usbutils v4l-utils iproute2 util-linux rsync acl
# 仅适用于系统安装的 Humble
export SIM2REAL_ROS_SETUP=/opt/ros/humble/setup.bash
```

### Ubuntu 20.04 与自建 ROS

已有上面的 Jammy 环境可跳到[工具检查](#工具检查)。20.04 无 Humble 的 Jammy 二进制安装路径。使用[源码构建步骤](development.md#为-ubuntu-2004-构建-humble)，或安装独立提供的、与板卡和 Python 3.10 匹配的 Humble 前缀。始终显式导出 `SIM2REAL_ROS_SETUP` 指向所选的 `setup.bash`。不要加载系统自带的其他 ROS 版本。

### 工具检查

```bash
(
  set -e
  test -r "$SIM2REAL_ROS_SETUP"
  source "$SIM2REAL_ROS_SETUP"
  test "$ROS_DISTRO" = humble
  for pkg in rclcpp rclpy sensor_msgs rosidl_default_generators rmw_cyclonedds_cpp rosbag2_transport rosbag2_storage_mcap; do
    ros2 pkg prefix "$pkg"
  done
  command -v idlc || test -x "$CYCLONEDDS_HOME/bin/idlc"
)
uv --version
node --version
npm --version
cmake --version
```

Unitree HG 温度驱动需要 Cyclone DDS 的 IDL 编译器。若 Humble 没有提供 `idlc`，按[独立工具构建](development.md#构建-idlc)补齐。检查每条命令的退出码。网络或证书异常先修复 DNS、系统时间、代理和 CA，保留下载校验。

## 3. 准备驱动和模型

在运行安装器之前，确认 `SIM2REAL_ROS_SETUP` 是前一步验证过的绝对路径，不能留空让脚本猜测其他工作区的安装位置。按实物选取以下项目。所有路径都以当前工作区为基准。将可重复使用的构建参数保存在忽略目录，例如 `out/deploy/build-env.sh`。再次构建要恢复同一套选项，尤其是 `BRAINCO_SDK_ROOT`，否则会关闭已安装的插件。

| 能力 | 构建前准备 |
| --- | --- |
| Unitree SDK2 机身、温度和语音 | 执行 [SDK2 下载与校验](../src/hardware/unitree/README.md#构建与检查)。使用已验证的版本，设置 `UNITREE_SDK_ROOT`。保留 SDK 自带 DDS，避免把它加进全局库路径。 |
| Revo2 | 按 [Stark SDK 2.0.5 清单](../src/hardware/hand/vendor/manifest.yaml)下载对应架构，按[目录结构](../src/hardware/hand/vendor/SOURCE.md)解压。将 `BRAINCO_SDK_ROOT` 导出为包含 `include/` 和 `linux-<arch>/` 的绝对路径，运行时也保留该目录。无手时 `unset BRAINCO_SDK_ROOT`。 |
| 相机 | USB UVC 使用内置驱动。[VideoHub 网络前摄](../src/hardware/camera/README.md#unitree-videohub-网络前摄)需要 `robot_camera` 和带 SDK2 的 `robot_unitree`。SV1 需[厂商包和 OpenCV 4.2 初始化器](../src/hardware/camera/README.md#仅-sv1-需要相机-sdk)，仅限脚本支持的 Ubuntu 20.04 aarch64。其他驱动按各自 ABI 构建。 |
| PICO | 需要 XR 接收器时准备 [Qt、gRPC 和 Protobuf](../src/hardware/pico/xr_service/README.md#独立准备构建依赖)。视频发送与姿态接收分别验收。 |
| 真机 Planner 和 Hybrid | G1 默认使用 [MotionPlanner](../src/motion/planner/README.md#motionplanner)。构建前放入匹配的 `checkpoints/planner/motionplanner/planner.onnx`，否则不会注册插件。使用 ONNX Runtime 推理，可选本机 TensorRT 缓存。上线前核对每 5 帧的规划耗时是否满足 100 ms 的更新周期。 |

G1 默认使用 GMR 重定向，搭配 Velocity 和 MimicLite。按实际组合准备模型。

- **控制**　从 [Velocity-G1-v1.0](https://huggingface.co/SuLvXiangXin/Velocity-G1-v1.0) 下载 `policy.yaml` 和 `policy.onnx` 到同一目录，构建后用[导入器](../src/control/wbc/scripts/import/velocity.py)校验。选择 [Humaniom-WBC v1.0](../src/control/wbc/scripts/README.md#humaniom-wbc) 时可从 Hugging Face 自动下载跟踪策略。
- **重定向**　使用 SMR 时，按[转换说明](../src/motion/retarget/README.md#smr)下载并校验 [SMR-G1-v1.0](https://huggingface.co/SuLvXiangXin/SMR-G1-v1.0)，生成 `checkpoints/smr/g1/`。SMR 只替换重定向求解器。UMR 和 SMPL 可视化另需各自的[资产](../src/motion/retarget/README.md)。
- **规划**　使用 Planner 或 Hybrid 时，按[规划器说明](../src/motion/planner/README.md#motionplanner)在构建前准备 [MotionPlanner-G1-v1.0](https://huggingface.co/SuLvXiangXin/MotionPlanner-G1-v1.0)。

其他策略按[模型指南](checkpoints.zh-CN.md)分别准备。禁止以相近名称的权重替代或重写校验值。

## 4. 构建工作区

选择[构建组合](development.md#按需安装)。内置机型用注册的 ID，独立机型先构建 platform 与外部包、加载 overlay，再初始化对应配置。按机型声明准备实际使用的驱动、策略与权重。首次构建会下载并构建 [Clarabel](../src/motion/retarget/tools/bootstrap_umr_native.py)，需要 GitHub、Rust 工具链和 crates.io，缺少 Cargo 时脚本在工作区内准备 Rust。内存有限时先降低并发。

**Unitree SDK2 示例**　将 `SIM2REAL_ROBOT` 设为已确认并已在当前源码中注册的 ID，例如 `g1`。单机型构建使用同一个 ID 选择厂商适配器。以下命令适用于需要语音和 HG 温度的装配。

```bash
export SIM2REAL_ROBOT="${SIM2REAL_ROBOT:?请先设置已确认的机型 ID}"
export SIM2REAL_UNITREE_MODELS="$SIM2REAL_ROBOT"
export SIM2REAL_UNITREE_TEMPERATURE=ON SIM2REAL_UNITREE_VOICE=ON
export SIM2REAL_BUILD_WORKERS=1 CMAKE_BUILD_PARALLEL_LEVEL=2
(
  set -eo pipefail
  test -r "${SIM2REAL_ROS_SETUP:?请先选择独立的 Humble 环境}"
  bash scripts/init_local_configs.sh --robot "$SIM2REAL_ROBOT"
  ./install.sh full --dry-run
  ./install.sh full 2>&1 | tee "${run:?请先建立本次部署记录目录}/build.log"
)
```

确认 colcon 无失败或中止，前端静态文件和可执行文件已安装。安装器会创建 `.env` 和缺失的本机模板，保留已有参数。此时不启动设备。

使用 SMR 时，`full` 已包含插件。先运行 [G1 SMR 仿真预检](../src/motion/retarget/README.md#smr)，核对模型配对、关节顺序和几何契约，通过后在工作台选择 SMR，再预检实际装配和跟踪策略。

**G1 策略示例**　仅所选配置引用下列模型时执行。其他机型使用其策略配置及对应导入器，禁止沿用其他机型的权重。

```bash
.venv/bin/python src/control/wbc/scripts/import/public_models.py mimiclite
(cd checkpoints/mimic-lite/v1_1 && sha256sum -c SHA256SUMS.txt)
```

在已取得 Velocity 时执行下列命令，`VELOCITY_DIR` 为源目录。

```bash
.venv/bin/python src/control/wbc/scripts/import/velocity.py "${VELOCITY_DIR:?请指定授权的 Velocity 包目录}"
```

## 5. 填写本机配置

在 [configs/local](../configs/README.md#本机初始化) 填真实值。工作站文件 `configs/local/runtime.env` 选择机型、装配和 ROS。系统服务不读取交互终端的 export。以下示例为无手 G1，双手改为 `SIM2REAL_HAND=revo2`。自建 ROS 填实际绝对路径。下面两处参数应写入对应文件，不能只在终端中设置。

```bash
SIM2REAL_ROBOT=g1
SIM2REAL_HAND=none
SIM2REAL_ROS_SETUP=/opt/ros/humble/setup.bash
```

在 `configs/local/<robot>/runtime.env` 填 `SIM2REAL_ROBOT_INTERFACE`、`SIM2REAL_ROBOT_INTERFACE_MAC` 和 `ROS_DOMAIN_ID`。用 `ip route get` 加厂商给出的机器人地址选接口，再查 `/sys/class/net/<接口>/address`。MAC 绑定优先，必须唯一。保留管理网络。厂商温度和语音配置中的 `domain_id` 与机身域匹配，ROS 域按[网络约定](skills/sim2real/references/runtime.md)统一。独立启动的 `scripts/runtime.py` 读取自己的实例 YAML，无手需写 `hand_id: none`，复制模板后重算相对路径。

以下均相对 `configs/local/<robot>/`。设备身份不明确时保留待确认项。逐项检查账号对设备的读写权限，按 udev 规则由管理员授权相应的 video、dialout 等组。组变更后重新登录，核对用户管理器的实际组，避免给设备全员写权限。

- [相机](skills/sim2real/references/camera.md)先查已有 ROS 图像源、厂商网络接口和本地设备。没有 `/dev/video*` 只排除了本地 V4L2 节点。例如 R1 前摄可通过机器人网卡请求 VideoHub。每个自管采集节点在 `camera/cameras.yaml` 配一个 ID。对空闲 USB 设备运行 `v4l2-ctl -d 设备路径 --list-formats-ext`，选稳定路径，确认分辨率、帧率和像素格式。删除本机模板中未安装的相机条目。彩色主视角沿用 `head_rgb`。深度可独立配置 `head_depth`，仅确认单位为毫米时用 `z16_mm`。深度不会自动加入录制。SV1 单独执行 `bash src/hardware/camera/scripts/build_sv1_opencv42.sh`。
- [视频](skills/sim2real/references/video.md)使用 `video/pico-video.yaml`。只保留实际的 JPEG 通道，核对默认通道和来源话题。单目选 `layout: mono` 和 `view: full`。同步检查 [Viewer](skills/sim2real/references/camera-viewer.md) 和 [Recorder](skills/sim2real/references/recorder.md) 需要的话题。无相机时选择不录相机方案。
- [灵巧手](skills/sim2real/references/hand.md)使用 `hand/hands.yaml`，分别在对应驱动文件填写序列号、串口和从站编号。用 `udevadm info --query=property --name=设备路径` 核对实体和侧别。无手装配不启用手桥。
- [温度](skills/sim2real/references/temperature.md)与[语音](skills/sim2real/references/voice.md)分别检查 `temperature/temperature.yaml` 和 `voice/voice.yaml`。默认按机型选择提供方，逐项确认来源、告警阈值、驱动文件、网卡和语言。仅在有手部温度遥测时添加对应来源。
- 真机控制预检需要[受限实时调度权限](operations.md#真机实时调度预检)。用实际运行账号核对。新机可由管理员[安装仓库提供的助手](operations.md#新机配置受限调度助手)。缺权限时保留失败报告，仍可验证独立设备。不得为通过预检关闭实时或安全检查。

### 本机采集与导出

部署方应根据实物和任务填写本机配置，并核对工作台在对应装配、目标下保存的采集方案。真机和仿真分别保存选择。新任务前检查 `/api/status` 中 `recorder_preset` 及采集命令的 `--config` 展开结果。

| 现场情况 | 部署与验收 |
| --- | --- |
| 需要图像且已到帧 | 选择包含该视角的方案，核对必录图像、元数据和导出必需源。恢复设备后复查旧的本机覆盖和“不录相机”选择。 |
| 已确认无相机或明确不录图像 | 排除相应发布和回传服务。选用 `no_camera` 或等价方案，将本机 `export.yaml` 对应相机源设为 `required: false`。核对展开后无图像和元数据订阅。 |
| 预期有相机但未出图 | 保留任务的图像要求，报告相机验收未通过。查网卡、驱动、独占、发布者和帧龄，不能因一次超时自动切换无图方案。 |

按实际相机核对[采集方案](../configs/README.md#采集方案)与[转换配置](../configs/README.md#转换配置)。默认导出要求头部 RGB，自动省略没有有效画面的可选腕部视角。若要停止订阅未安装的腕部相机，可在本机 `recorder.yaml` 删除对应图像和元数据话题。

仅在需要覆盖机型默认值时执行以下命令。每份本机文件会完整替代同名模板，已有文件会保留。

```bash
bash scripts/init_local_configs.sh --robot "${SIM2REAL_ROBOT:?请设置机型 ID}" recorder export
```

改动前结束已有采集任务，修改后重启 Workbench。话题变化时新建任务。另行获准试录后，核对 `collection.json` 的 `profile.topics`、导出后 `meta/info.json` 的视频字段以及 `conversion_report.json` 中的 `omitted_cameras`。

### 构建 PICO 接收器

需要 PICO 时按 [XR 说明](../src/hardware/pico/xr_service/README.md)获取固定版本上游源码并设置依赖前缀。已完成 full 时跳过 minimal 构建。用独立 Qt 时在机型环境中将 `SIM2REAL_XR_QT_PLUGIN_PATH` 指向其 plugins 目录。没有头显在场也可构建和启动接收器。

```bash
source .env
bash src/hardware/pico/xr_service/build.sh
python3 src/hardware/pico/xr_service/runtime.py check --match-source
scripts/services/xr.sh --check
```

## 6. 离线预检

换机和移植时，由负责上线的人核对机型描述、实际硬件、构建选项和本机配置。检查下方工具的 `service_coverage`，按组列出服务模板、提供方、本机配置是否存在和本次是否选中。对未选中的候选服务记录不适用的依据或缺项。检查范围包括 XR、Workbench 和按实例启动的设备。若语音或温度缺少提供方，先查厂商协议及已安装插件。不要仅因旧工程没有声明就判定硬件不支持。

以 Unitree 为例，在 `build/robot_unitree/CMakeCache.txt` 核对 `SIM2REAL_UNITREE_MODELS`、`SIM2REAL_UNITREE_VOICE` 和 `SIM2REAL_UNITREE_TEMPERATURE`。只安装通用节点不能提供设备驱动。检查 `scripts/services/temperature.sh --list-drivers` 和 `scripts/services/voice.sh --check`。若机型 JSON 更新后查询仍返回旧值，重建嵌入机型注册表的 `robot_description` 并复核安装结果。精简构建和离线调试时关闭的选项要在上线前复核。

用干净的新登录终端加载本机配置。先查看注册的服务、实际配置路径、关节和装配，再决定启用范围。工作台和控制服务应使用同一套机型和资产。

```bash
source .env
robot="${SIM2REAL_ROBOT:?检查 configs/local/runtime.env}"
hand="${SIM2REAL_HAND:?明确手部装配，无手填 none}"
run="$PWD/out/deploy/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$run"
inspect=docs/skills/sim2real/scripts/inspect_setup.py
python3 -c 'import rclpy, rosbag2_py, robot_interfaces.msg, sensor_msgs.msg'
ros2 pkg prefix robot_workbench
.venv/bin/python "$inspect" --robot "$robot" --hand "$hand"
```

以下示例使用机身语音、温度、一台彩色相机、视频回传、XR 与工作台，无手。按装配修改 `selected` 和 `excluded`。只在确认不适用时排除整组，写明原因。使用外部 ROS 图像源时可排除本地 camera 并保留 video。无视频源时另排除 video。双手装配从排除项移除 hand，选中本机配置中的每个实例，例如 `hand/left_hand hand/right_hand`。

- `--require-coverage` 逐项核对已注册的服务。多实例组必须列出本机 YAML 的全部顶层 ID。先核对实物与配置，删除本机模板中未安装的占位条目。不要为了通过检查删除故障设备。工具无法发现没有登记在配置中的实物。
- `--preflight robot` 会把 Workbench 加入清单，使用独立的临时状态目录检查机型默认组合。XR 单独选中。检查网页已保存的实际选择仍要执行第 8 节。
- `reference_rates` 只报告配置频率。当前 Reference 要求明确填写 `publish_hz: 50`，仅 `retarget_hz` 省略时默认 50。两者不同时检查策略与时延依据，并按[参考动作实测](skills/sim2real/references/reference.md)核对求解率、重复帧和输入欠载。

```bash
selected=(voice temperature camera/head_rgb video xr)
excluded=(hand)
checks=(--robot "$robot" --hand "$hand" --require-coverage --preflight robot)
for name in "${selected[@]}"; do checks+=(--service "$name"); done
for group in "${excluded[@]}"; do checks+=(--exclude-service "$group"); done
modules=()
units=()
if .venv/bin/python "$inspect" "${checks[@]}" > "$run/preflight.json"; then
  mapfile -t modules < <(python3 -c 'import json,sys; print(*json.load(sys.stdin)["deployment"]["modules"], sep="\n")' < "$run/preflight.json")
  mapfile -t units < <(python3 -c 'import json,sys; print(*json.load(sys.stdin)["deployment"]["units"], sep="\n")' < "$run/preflight.json")
  printf '%s\n' "${units[@]}"
  scripts/services/install.sh --dry-run "${modules[@]:?检查预检清单}"
else
  cat "$run/preflight.json"
fi
```

要求 `errors` 为空且 `checks.workbench.ready` 为真。仅完整检查成功才生成 `deployment`。失败时保留报告，单独用 `--service` 检查其余设备，修复后重跑完整预检。修改配置或切换工程后重新生成清单。若本次包括 WBC，从报告中确认 `wbc_config` 后对所选策略检查实时权限。

```bash
wbc_config=$(python3 -c 'import json,sys; print(json.load(sys.stdin)["wbc_config"] or "")' < "$run/preflight.json")
scripts/wbc.sh --robot "$robot" --hand "$hand" --config "${wbc_config:?核对实际 WBC 配置}" --check-live --json
```

预检不向机器人发运动指令。核对 `ready=true`、`realtime=available`、`issues=[]`。按需用[工作台参数](../src/workbench/README.md)预检各计划模式和策略。使用 [Inference](skills/sim2real/references/inference.md) 时对照模型与实物检查 `io.hands`、图像通道和字段顺序。G1 默认协议为缺失的手补零，其他模型须先确认服务端支持。工作台能打开并不代表所有可选模式已准备好。

## 7. 启用常驻服务

再次确认控制和采集空闲，检查其他工作区的进程、命令发送者及相机和串口占用。仅停止已获授权替换的冲突单元并记录原状态。对于手桥，先确认无外部命令源，在设备空闲时逐台用 `scripts/services/hand.sh 实例名 --read-only` 核对身份、反馈和行程，退出只读进程后再启用。只有预检成功、单元清单与现场一致后才执行下方批量命令。缺项时只单独处理已核实的服务，并保留未完成项。

```bash
scripts/services/install.sh "${modules[@]:?完整预检未通过}"
loginctl show-user "$USER" -p Linger
```

需要无人登录自动启动而 Linger 为 no 时，由管理员运行 `sudo loginctl enable-linger "$USER"`，其中 USER 是部署账号。用户单元用该账号执行，不能用 sudo 代替用户会话。仅向可信管理网开放工作台，核对防火墙和路由。

```bash
for unit in "${units[@]:?完整预检未通过}"; do
  systemctl --user enable --now "$unit" || break
done
systemctl --user show "${units[@]}" -p Id -p FragmentPath -p MainPID -p ActiveState -p SubState -p UnitFileState -p NRestarts
```

安装脚本只更新定义和链接。切换已有实例时 `enable --now` 不会刷新已在运行的进程，按[服务说明](../scripts/services/README.md)在确认空闲后只重启受影响单元。不要启动任何工作流。按需检查残留的用户级和系统级服务。

## 8. 独立验收

在同一终端对原清单加 `--check-units`，同时检查配置、Workbench 预检和所有选中单元。确认 `errors` 为空，每个 `deployment.units` 条目有对应的 `units` 结果。检查器要求加载的单元定义和启动链接都解析到当前工程，并拒绝等待 daemon-reload 的旧定义。

```bash
.venv/bin/python "$inspect" "${checks[@]:?先执行第 6 节}" --check-units > "$run/online-$(date +%s).json"
```

至少间隔 30 秒重复检查一次。每个选中实例要处于 enabled、active、running，主进程稳定且自动重启计数未增加。链接已更新时，旧进程仍可能在运行。对照报告的 `MainPID` 核对进程命令行、实际安装前缀和本机配置，检查用户单元覆盖项。失败看 `journalctl --user -u "$unit" -n 80 --no-pager`。日志为空见[用户服务排查](skills/sim2real/references/services.md)。

```bash
url=http://127.0.0.1:8090  # 仅绑定管理网卡时改用实际监听地址
curl --noproxy '*' -fsS --max-time 10 "$url/api/status"
curl --noproxy '*' -fsS --max-time 90 -H 'Content-Type: application/json' -d '{}' "$url/api/preflight"
```

- **工作台**　检查返回的机型、装配、目标、输入、WBC、参考模式和录制方案。核对所有任务空闲、无异常重启及预检结果。再从操作电脑浏览器打开 `http://管理IP:8090/`，确认 JS、CSS 和状态接口成功加载，界面有控件。空闲时预览显示未运行属于正常状态。若目标机本地成功而远端失败，检查实际 IP、Wi-Fi、路由、地址解析、隔离策略、监听地址和防火墙。若仅能在目标机检查，标记远程访问待验证。
- **相机**　先运行下方 JPEG 探针。每路订阅 `/camera/<ID>/image_raw` 和 `frame_metadata`，核对单一发布者、帧率、递增时间戳、分辨率、编码及坏帧计数。深度核对非零像素和单位，不能用 JPEG 探针代替。
- **视频和 XR**　视频探针验证本机协议。头显接入后在客户端选择 GENERIC 并核对实际画面。检查 TCP 63901 连接和 `/pico/body_raw`、`/pico/controllers` 的发布者、序号和更新频率。切换服务后可能需要在头显端重连。只有监听或发布者时标记等待输入。
- **灵巧手**　每侧核对心跳、位置、关节顺序和连接状态。运行 `install/robot_workbench/lib/robot_workbench/check_hands "$robot" "$hand" wbc` 检查控制能力。不要用试动作验收。
- **温度与语音**　连续读取两次状态，逐源检查温度测点、序号、有效期和告警。语音驱动应就绪且无失败，按需用[只读音量查询](../src/hardware/unitree/README.md#客户端与进程)验证厂商链路。未试听时不宣称扬声器发声正常。

以下命令按清单选用。连续订阅可用 Ctrl+C 结束，传感器话题使用兼容的 QoS。跨网卡核对 LowState 的方法见[网络说明](skills/sim2real/references/runtime.md)。

```bash
# 采集要求帧元数据时，验证同时间戳的 JPEG 和元数据。仅验第三方 JPEG 时省略 --metadata-topic。
.venv/bin/python src/hardware/camera/test/check_camera_stream.py --topic /camera/head_rgb/image_raw/compressed \
  --metadata-topic /camera/head_rgb/frame_metadata --frames 30
.venv/bin/python src/hardware/pico/video_sender/test/check_video_sender.py --all
ros2 topic info /pico/body_raw --verbose
ros2 topic hz /pico/body_raw
ros2 topic hz /pico/controllers
python3 scripts/robot.py temperature "$robot"
cat "${SIM2REAL_VOICE_SOCKET:-$XDG_RUNTIME_DIR/sim2real-voice.sock}.json"
```

## 9. 交付与恢复

把日志、实际清单和预检 JSON 存在本次 `out/deploy/` 目录。报告工作台地址、提交版本、依赖来源、启用的单元、自动启动状态、实测数据、支持的运行组合和待处理项。区分通过、失败、等待外部条件和未验证。缺少控制权重、驱动或权限时不可宣称真机可控。未实际重启时只报告已配置自启。

回退前再次确认无在用流程。按切换记录只停止本次新增或替换的实例，恢复原配置、单元链接和启用状态，再执行 `systemctl --user daemon-reload`。只恢复原先运行的常驻服务，复查设备独占和数据新鲜度。保留任务目录、历史片段和日志。系统权限、Linger 和驱动的变更交由管理员按变更记录回退。
