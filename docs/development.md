# 开发约定

用于修改代码、配置和依赖。模块归属见[项目结构](architecture.md)，
模块配置与模型接入见 [Sim2Real Skill](skills/sim2real/SKILL.md)。

## 找到真实入口

从用户使用的脚本或 Workbench 命令生成处追踪到节点、配置加载与实现，
再读对应包的 `CMakeLists.txt` 和 `test/`。确认问题发生在源码、安装文件还是运行进程，
不要根据旧记录推断当前行为；运行排查见[运行与排障](operations.md)。

新功能沿现有接口扩展。消息变化同时检查上下游，新增资源同时检查构建安装；
共用逻辑已有实际重复时再提取，不为每个模型或机器人装配复制一套流程。

## 配置与依赖

- 机型配置和服务模板在 `configs/robots/<robot>/`，设备与网络实际值在 `configs/local/<robot>/`；详见[配置说明](../configs/README.md)。
- Python 依赖统一由根目录 `pyproject.toml` 和 `uv.lock` 管理，运行环境使用根目录 `.venv`。
- 默认依赖使用 `uv sync --frozen`，需要本地数据回放时加 `--extra replay`。
- UMR 离线资产准备与数值对照使用 `uv sync --frozen --extra umr-offline`；[Retarget 说明](../src/motion/retarget/README.md)包含原生 Clarabel 构建入口。
- 第三方 SDK、模型和资产沿现有来源及校验机制维护；模型恢复信息随 `checkpoints/` 产物保存。

## 策略文件的安装方式

常规工作区通过 [CMake 公共安装函数](../cmake/Sim2RealProfiles.cmake)链接各模块的机型配置目录及 Reference 入口。新增、编辑或删除[策略文件](../configs/README.md#新增策略配置)直接作用于工作区和已安装入口。已启动任务不会热换权重。新增 C++ 后端、改变 ABI 或修改前端仍需构建相应包。

独立分发时给相关包传 `--cmake-args -DSIM2REAL_COPY_PROFILES=ON`，安装配置快照并核对目标机的模型与相对路径。此模式下更新分发文件要重新安装。在 WBC 中启用 `WBC_BUNDLE_CHECKPOINTS` 会同时选择快照模式。首次切换到链接安装时，原安装副本保存在对应包的构建目录 `previous-install/`，不会回写源码。

## 安装基础环境

以下命令用于 Ubuntu 22.04 的 amd64 和 arm64。真机从[部署入口](deployment.md)开始。Ubuntu 20.04 走[源码构建](deployment.md#ubuntu-2004-与自建-ros)，不要混用 Jammy 的软件源。在普通用户的 Bash 中从仓库根目录执行，系统包由管理员安装。使用 UTF-8 环境，先用 `locale charmap` 核对。

### ROS 2 Humble

按 [ROS 官方安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)启用 Universe 和 ROS 2 软件源。已有有效的 Humble 源可跳过第一段。安装前查看 apt 的变更计划，尤其注意机器人厂商的系统包。

```bash
sudo apt-get update
sudo apt-get install ca-certificates curl software-properties-common
sudo add-apt-repository -y universe
(
  set -e
  . /etc/os-release
  test "$ID:$VERSION_CODENAME" = ubuntu:jammy
  repo=https://github.com/ros-infrastructure/ros-apt-source/releases
  release=$(curl -fsSL -o /dev/null -w '%{url_effective}' "$repo/latest")
  version=${release##*/}
  test -n "$version"
  pkg=$(mktemp --suffix=.deb)
  curl -fLSs "$repo/download/$version/ros2-apt-source_${version}.jammy_all.deb" -o "$pkg"
  sudo dpkg -i "$pkg"
  rm -f "$pkg"
)
```

```bash
sudo apt-get update
sudo apt-get install git curl ca-certificates xz-utils unzip patch python3-venv
sudo apt-get install build-essential cmake pkg-config python3.10-dev \
  ros-humble-ros-base ros-humble-rosidl-default-generators ros-humble-rmw-cyclonedds-cpp ros-humble-rosbag2 \
  ros-humble-rosbag2-storage-mcap ros-humble-sensor-msgs \
  libopencv-dev libudev-dev libyaml-cpp-dev libeigen3-dev nlohmann-json3-dev \
  libssl-dev libzmq3-dev libmsgpack-dev libboost-system-dev libegl-dev libgl-dev libglfw3 libegl-mesa0 libgl1-mesa-dri
export SIM2REAL_ROS_SETUP=/opt/ros/humble/setup.bash
test -r "$SIM2REAL_ROS_SETUP"
```

### 用户工具

可用现有的 [uv](https://docs.astral.sh/uv/getting-started/installation/) 和带 npm 的 [Node.js 22](https://nodejs.org/dist/latest-v22.x/)。以下命令只在缺少相应工具时执行，安装在用户目录。后续打开新终端时重新导出 PATH 和 ROS 前缀。构建前让 Python 和 ROS 的 Python 扩展都使用 3.10。

```bash
tools="$HOME/.local/share/sim2real/tools"
mkdir -p "$tools"
python3 -m venv "$tools/uv"
"$tools/uv/bin/python" -m pip install uv
(
  set -eo pipefail
  case "$(uname -m)" in aarch64) arch=arm64 ;; x86_64) arch=x64 ;; *) exit 1 ;; esac
  url=https://nodejs.org/dist/latest-v22.x
  work=$(mktemp -d)
  cd "$work"
  curl -fsSLO "$url/SHASUMS256.txt"
  file=$(awk -v suffix="linux-$arch.tar.xz" 'index($2,suffix) {print $2}' SHASUMS256.txt)
  test -n "$file"
  curl -fsSLO "$url/$file"
  awk -v f="$file" '$2==f' SHASUMS256.txt | sha256sum -c -
  mkdir -p "$tools/node22"
  tar -xJf "$file" --strip-components=1 -C "$tools/node22"
)
export PATH="$tools/node22/bin:$tools/uv/bin:$PATH"
uv --version
node --version
npm --version
```

### 为 Ubuntu 20.04 构建 Humble

适用于需要保留板卡系统的 Jetson。上游 Humble 的 Ubuntu 二进制基线是 22.04，以下是从[上游源码清单](https://github.com/ros2/ros2/blob/humble/ros2.repos)构建的移植路径。20.04 的依赖版本随板卡系统而异，逐步确认构建结果。不要替换系统 Python 或系统 CUDA。已有兼容的独立前缀时直接执行[工具检查](deployment.md#工具检查)。

1. 先装下面的原生依赖，再执行上面的[用户工具](#用户工具)步骤。用 uv 建独立的 3.10 构建环境。确保清单中的依赖可以从目标机器访问。

```bash
sudo apt-get update
sudo apt-get install build-essential git curl ca-certificates xz-utils unzip patch \
  python3-venv python3-pip pkg-config libopencv-dev libudev-dev libyaml-cpp-dev \
  libeigen3-dev nlohmann-json3-dev libssl-dev libzmq3-dev libmsgpack-dev \
  libboost-system-dev libegl-dev libgl-dev libglfw3 libasio-dev libtinyxml2-dev \
  libsqlite3-dev libzstd-dev libacl1-dev libbullet-dev libxml2-dev libcurl4-openssl-dev \
  libboost-dev libpoco-dev liblz4-dev libfmt-dev libspdlog-dev zlib1g-dev bison flex
```

2. 在仓库外构建，避免 colcon 把 ROS 本身当作项目包。首次获取后保存准确版本。清单中的 Git 分支会更新，复现时改用之前保存的 `resolved.repos`。

```bash
ros="$HOME/.local/share/sim2real/ros-humble"
mkdir -p "$ros/src"
uv venv --python 3.10 --seed "$ros/tools"
uv pip install --python "$ros/tools/bin/python" 'setuptools<70' 'cmake>=3.24,<4' \
  colcon-common-extensions vcstool rosdep 'empy==3.3.4' lark catkin-pkg \
  'numpy<2' PyYAML netifaces psutil packaging pyparsing pybind11 argcomplete \
  importlib-metadata lxml 'pytest<9' cryptography
(
  set -eo pipefail
  cd "$ros"
  export PATH="$ros/tools/bin:$PATH"
  curl -fsSL https://raw.githubusercontent.com/ros2/ros2/humble/ros2.repos -o humble.repos
  vcs import src < humble.repos
  vcs export --exact src > resolved.repos
)
```

3. 用 rosdep 核对所选包的原生依赖。首次使用且尚未初始化时执行 `sudo "$ros/tools/bin/rosdep" init`。先看模拟结果，再由管理员安装缺失的系统包。Focal 缺少对应规则时逐条处理，确认 Python 依赖装在构建用的 3.10 环境中。不要强制指定其他 Ubuntu 发行版或忽略未解决的依赖。

```bash
pkgs=(ament_cmake ament_index_cpp rosidl_default_generators rclcpp rclpy \
    rmw_cyclonedds_cpp sensor_msgs nav_msgs rosbag2_cpp rosbag2_transport \
    rosbag2_storage_mcap rosbag2_py ros2bag ros2topic ros2pkg ros2run ros2node)
(
  set -eo pipefail
  cd "$ros"
  export PATH="$ros/tools/bin:$PATH" ROS_PYTHON_VERSION=3 ROS_DISTRO=humble
  rosdep update --rosdistro humble
  mapfile -t paths < <(colcon list --base-paths src --packages-up-to "${pkgs[@]}" --paths-only)
  test "${#paths[@]}" -gt 0
  rosdep install --simulate --from-paths "${paths[@]}" --ignore-src --rosdistro humble \
    -t build -t buildtool -t build_export -t buildtool_export -t exec \
    --skip-keys "fastcdr rti-connext-dds-6.0.1 urdfdom_headers"
)
```

4. 保留第 3 步设置的 `pkgs` 数组。使用同一环境完成构建。

```bash
(
  set -eo pipefail
  cd "$ros"
  export PATH="$ros/tools/bin:$PATH" ROS_PYTHON_VERSION=3 ROS_DISTRO=humble
  export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
  test "${#pkgs[@]}" -gt 0
  colcon build --merge-install --base-paths src --packages-up-to "${pkgs[@]}" \
    --executor sequential --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
    -DPython3_EXECUTABLE="$ros/tools/bin/python" -DPYTHON_EXECUTABLE="$ros/tools/bin/python" \
    -Dpybind11_DIR="$(python -m pybind11 --cmakedir)" 2>&1 | tee build-humble.log
)
export SIM2REAL_ROS_SETUP="$ros/install/setup.bash"
export CMAKE_BIN="$ros/tools/bin/cmake"
export PATH="$ros/tools/bin:$PATH"
cmake --version
```

保留 tools 目录供 ROS 命令的解释器使用。若 `idlc` 未安装或生成代码与厂商头文件不匹配，使用下一节的工具。回到[真机部署指南](deployment.md#工具检查)复核 Python 扩展、DDS 和存储插件。若 `ros2` 提示缺少 Python 模块，先检查它的 shebang 和 `sys.executable`，分别修复相应环境，避免混入系统 3.8 包。

### 构建 idlc

仅在缺少适用工具时执行。以下使用 [Cyclone DDS 0.10.2](https://github.com/eclipse-cyclonedds/cyclonedds/tree/0.10.2) 单独生成 IDL 编译器。仅向驱动构建传递工具路径，保持 ROS 和厂商 DDS 的库搜索路径独立。

```bash
dds="$PWD/out/deps/cyclonedds"
git clone --depth 1 --branch 0.10.2 https://github.com/eclipse-cyclonedds/cyclonedds.git "$dds"
export CYCLONEDDS_HOME="$PWD/out/deps/idlc"
cmake -S "$dds" -B "$dds/build" -DCMAKE_INSTALL_PREFIX="$CYCLONEDDS_HOME" \
  -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_IDLC=ON -DCMAKE_INSTALL_RPATH="$CYCLONEDDS_HOME/lib"
cmake --build "$dds/build" --parallel 2
cmake --install "$dds/build"
"$CYCLONEDDS_HOME/bin/idlc" -h
```

## 按需安装

从工作区根目录运行 `./install.sh <组合>`。脚本安装当前组合的 Python 依赖、补齐缺失的
本机配置，并使用 colcon 构建指定包及依赖。带 Workbench 的组合还会使用 Node.js 22
和 npm 构建前端。系统软件包由用户环境提供，脚本不接触设备或 systemd。

| 组合 | 提供的功能 | 额外的 uv 依赖组 |
| --- | --- | --- |
| `minimal` | 消息、机型描述、Common 核心库 | 无 |
| `human-input` | 人体样本、标准 ROS 输入、设备转换和缓冲 | 无 |
| `retarget` | 人体输入、手部映射与 GMR，包含可独立运行的 `retarget_node` | `viewer` |
| `planner` | 回放规划器、轨迹读取和离线 `planner_check` | 无 |
| `reference` | 组合人体输入、Retarget 与 Planner，提供统一发布节点 | `viewer` |
| `wbc` | 控制核心、策略、人体输入、仿真传输和外部 RobotIO 驱动接口 | `inference` |
| `camera` | 驱动加载、图像采集与相机预览 | 无 |
| `hand` | 驱动加载、手部桥接、装配描述和消息定义，Revo2 驱动可选 | 无 |
| `temperature` | [多源温度](../src/hardware/temperature/README.md)、手部遥测、语音和描述，机身驱动另装 | 无 |
| `voice` | [语音服务](../src/hardware/voice/README.md)与中英文事件表，驱动可单独安装 | 无 |
| `unitree` | 机型 I/O 与可选服务，需外部 SDK2 | 无 |
| `recording` | MCAP 录制与回读，保留 `unitree_hg` 消息定义 | `recording` |
| `platform` | [外部机型](../src/core/description/README.md)、仿真、工作台、Reference、WBC、相机、手部、温度、语音和通用录制 | `viewer`、`inference` 和 `recording` |
| `dataset` | 离线审计、LeRobot 转换和可视化 | `export` 和 `replay` extra |
| `default`（省略组合名） | `preview`、Reference 和 SMR 插件，模型需[另行下载](checkpoints.zh-CN.md) | `viewer`、`inference` |
| `preview` | 无权重 MuJoCo、相机预览、Workbench | `viewer` |
| `simulation` | 预览、原生 Reference、远端 VLA、Python 适配、WBC、录制与导出 | `viewer`、`inference`、`export` 和 `replay` extra |
| `full` | 仿真、Unitree、视频发送、UMR 与手部节点 | 同 `simulation` |

`export` 包含 `recording`，`dataset --tests` 额外安装测试模型几何所需的 MuJoCo。
`wbc --tests` 额外安装 `wbc-test` 组的 PyZMQ，用于本机收发测试。普通 WBC 安装只需系统的 libzmq，不引入 Python 仿真环境。
`./install.sh` 等同于 `./install.sh default`。只需无权重预览时运行 `./install.sh preview`，该组合不含 Reference、SMR 或 ONNX Runtime。
`default`、`preview`、`platform`、`simulation` 和 `full` 需要 Node.js 与 npm。
`default`、`platform`、`simulation` 和 `full` 默认启用 ONNX 并构建 [SMR 插件](../src/motion/retarget/README.md#smr)。
`retarget` 和 `reference` 加 `--with-onnx` 也会构建 SMR。`planner` 和 `reference` 加 `--with-onnx` 后可构建已准备好权重的 MotionPlanner。
`wbc` 默认启用 ONNX，不引入 Retarget 或 SMR。
`retarget`、`reference` 和 `simulation` 可以加 `--with-umr`，`full` 默认启用 UMR。
首次启用 UMR 时会构建 Clarabel。如果本机已有相同架构的离线构建，安装过程复用它。

`full` 的视频发送端需要 `libturbojpeg0-dev`。设备构建先按 [Unitree 说明](../src/hardware/unitree/README.md) 提供 SDK2，设置 `UNITREE_SDK_ROOT` 或使用 `out/deps/unitree_sdk2`。
`unitree` 和 `full` 都接受 `SIM2REAL_UNITREE_MODELS`（默认 `g1`）、
`SIM2REAL_UNITREE_VOICE` 和 `SIM2REAL_UNITREE_TEMPERATURE`。例如，编译 G1 并关闭语音可运行
`SIM2REAL_UNITREE_MODELS=g1 SIM2REAL_UNITREE_VOICE=OFF ./install.sh unitree`。
若 WBC、Reference 或录制器已链接旧的机型组合，使用相同选项运行 `./install.sh full` 同步重新构建。
`hand`、`platform` 和 `full` 在设置 `BRAINCO_SDK_ROOT` 时编译 Revo2 插件。
`camera` 和 `hand` 可在无设备 SDK 的环境中用 `--tests` 验证[独立驱动](architecture.md#硬件接入)。
XR 使用独立入口。启用策略还需准备对应模型。`uv sync --frozen`
保留全部默认组，直接构建 Common 时 ONNX 和 Viewer 默认开启。

安装脚本从调用环境读取 `SIM2REAL_ROS_SETUP`，不加载本机运行配置。非标准前缀需在构建前导出 Humble 的 `setup.bash` 路径，
并在 `configs/local/runtime.env` 中配置相同值供服务使用。自建 Humble 时核对 rclpy 和项目 Python 3.10 的 ABI。
XR 单独构建，系统 CMake 过旧时将 `CMAKE_BIN` 指向带同目录 ctest 的 CMake 3.20+ 可执行文件。
UMR 复用 `robot_ik_common` 导出的 MuJoCo 头文件和库。变更 MuJoCo 前缀时连同该包重建。
用 `SIM2REAL_BUILD_WORKERS` 和 `CMAKE_BUILD_PARALLEL_LEVEL` 分别控制并发包数和每个包的编译并发。
`--dry-run` 仅展示命令，`--tests` 构建测试目标。下例在独立的干净工作区验证安装与跨包调用。

```bash
./install.sh planner --dry-run
./install.sh planner --tests
source .env
.venv/bin/python scripts/test/install_profile_test.py planner
ros2 run robot_planner planner_check
```

安装时若指定 `--with-onnx` 或 `--with-umr`，在 `install_profile_test.py` 后也传入相同选项。
`planner_check` 读取安装的合成轨迹并检查 Planner，无需启动 ROS 发布者。
如需连续输出，使用 `reference` 组合和[回放配置](../src/motion/planner/examples/g1/replay.yaml)。
增量安装会保留旧的 Python 包和已构建模块，缩小组合时请在新目录检查依赖隔离。
直接用 colcon 选择硬件可选包时，同时设置 `SIM2REAL_WITH_UNITREE=0` 和
`--cmake-args -DSIM2REAL_WITH_UNITREE=OFF`，使清单依赖选择和编译选项一致。
单独构建 Reference 时，`SIM2REAL_WITH_VLA` 与 `SIM2REAL_WITH_PYTHON_BACKEND` 分别控制内置 G1 远端协议和 Python 适配。
关闭内置协议后仍可安装[独立 VLA 后端](../src/motion/reference/README.md#接入独立-vla-后端)。
禁用时同时将环境变量设为 `0`、同名 CMake 开关设为 `OFF`。无 Viewer 同理使用 `SIM2REAL_WITH_VIEWER=0` 和 `-DSIM2REAL_WITH_VIEWER=OFF`。

修改公共 C++ 接口后同步重编译插件。当前 WBC 的 RobotIO 和策略插件使用 ABI 第 2 版，
外部动作后端使用各自的 ABI 第 1 版。
用 `bash scripts/test/external_robot.sh` 在独立前缀验证发现、预检、仿真和参考发布。
该测试在内存驱动上验证[外部 WBC 真机准入](../src/control/wbc/README.md#外部策略接入真机)，并对同一机型测试无手与单侧两轴手。
修改装配接口时还应运行 `robot_description`、`robot_hand`、`robot_simulator` 和 `robot_workbench` 的 CTest。

## 持续集成

[GitHub Actions](../.github/workflows/ci.yml) 在推送和拉取请求时为每种安装组合创建独立的 ROS 2 Humble 环境。
任务使用回环网络、模拟设备和测试数据，无需真机、厂商 SDK 或策略权重。
复现失败时，在干净目录按该任务的构建参数安装，加载 `.env`，再运行
[`install_profile_test.py`](../scripts/test/install_profile_test.py) 和该任务的附加步骤。

- 安装测试核对实际安装的 ROS 包集合与 Python 依赖。新增组合时同时核对 `install.sh`、包清单、测试预期和工作流中的系统依赖。
- 模块单测由所属包的 CMake 注册。使用 CTest 的任务需要 `--tests`，空测试集视为失败。PICO 缓冲由 `human-input` 测试，控制保护和参考动作处理由 `wbc` 测试。
- `platform` 通过外部机型验证准入。对同一策略分别改变运行目标、手部装配或允许的目标，核对预检状态、错误码与配置路径，避免依赖界面措辞。
- `simulation` 验证无权重预设，`minimal` 额外检查源码归档和文件清单。

## 构建与检查入口

首次安装见[基础环境](#安装基础环境)，真机见[部署指南](deployment.md)。
已有环境从仓库根目录加载 `.env`，只构建受影响的包。例如修改 WBC：

```bash
source .env
.venv/bin/colcon build --base-paths src --packages-select robot_wbc
.venv/bin/colcon test --base-paths src --packages-select robot_wbc
.venv/bin/colcon test-result --verbose
```

上例假设依赖已构建；需要连同依赖构建时使用 `--packages-up-to`。
消息变化还需重建受影响的消费者。定位单个 CTest 失败可在对应构建目录执行
`ctest -R <测试名> --output-on-failure`，测试名从当前 CMake 定义发现。

| 改动 | 额外入口 |
| --- | --- |
| XR 接收服务 | `bash src/hardware/pico/xr_service/build.sh`，包含独立构建、测试和发布，不启动服务 |
| Workbench 页面与打包 | `bash src/workbench/build.sh`，构建前端及相关 ROS 包；接口测试见 [Workbench README](../src/workbench/README.md) |
| 服务安装与启动脚本 | `.venv/bin/python scripts/test/install_services_test.py`；详见[服务说明](../scripts/services/README.md) |
| 策略或参考流的集成行为 | `src/control/wbc/test/native_sim_runtime.py`；按任务选择参数，先阅读脚本与[运行约定](operations.md) |

根据实际改动选择检查：数学和张量变更用源实现对照，生命周期变更覆盖进入、
重入和缺输入，录制或导出变更检查保存后回读。文档或简单配置整理不要求重跑整套机器人流程。
新增测试应验证外部行为或真实故障，不以复述实现或匹配文档措辞作为测试。

## 机型扩展的兼容性检查

新增或迁移机型时，先按[机型扩展边界](architecture.md#机型扩展边界)确定每项差异由谁声明、谁消费。
改动前保留一个原有机型的可运行用例。交付前对照基线检查完整改动，包含新增文件和其他工作区交付的部分。

1. **检查接口。** 对照基线检查公开结构体、虚函数和跨进程报文。即使只在结构体末尾追加可选字段，也可能改变按值返回的 C++ 对象布局。保持原 ABI 时，用原头文件构建的插件验证新宿主。确需破坏兼容时，同步更新受影响的版本、注册与加载入口，验证旧版本在使用前被拒绝。内部 IPC 和外部插件 ABI 分别检查。
2. **做对照测试。** 用目标机型验证新增能力，用原有机型验证旧配置与默认行为。涉及通用发现或选择规则时，用独立示例或最小测试机型证明无须再加机型分支。按改动覆盖错误关节顺序、错配资产、缺失反馈或未知契约的拒绝路径。
3. **核对运行入口。** 比较安装后的模块发现、命令行检查和 Workbench 预检所选机型、策略及资源。涉及运行时切换或保护时，再用隔离仿真或内存驱动验证进入、断流与恢复。按实际覆盖范围分别记录结果，列明未验证的硬件行为。

## 完成改动

核对源码入口与安装入口都能找到本次需要的资源。构建不会刷新已运行进程；
需要运行验证时按[运行与排障](operations.md)处理。
最终回复说明改动、实际执行的检查和未覆盖范围。临时数据、调研与过程报告放入
`out/<任务>/`，不为了记录一次任务而新增 Git 文档；长期约定更新到原有入口。
