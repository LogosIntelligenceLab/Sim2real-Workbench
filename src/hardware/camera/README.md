# 相机驱动与网页预览

`robot_camera` 提供统一采集节点 `camera_node` 和独立预览程序 `camera_viewer`。
[驱动接口](include/camera/driver.hpp)负责设备、取帧和时间戳，节点统一处理 ROS 发布、JPEG 转换、
元数据和积压控制。每台设备由一个进程独占，录制和 [PICO 视频](../pico/video_sender/README.md)
直接订阅 ROS 话题。换设备先看[接入其他相机](#接入其他相机)。

## 安装与离线验证

在仓库根目录按[开发约定](../../../docs/development.md#按需安装)准备 ROS 2 Humble、C++17、
OpenCV、libudev-dev、nlohmann-json、Python 3.10 和 rclpy。以下命令不打开设备。

```bash
./install.sh camera --tests
source .env
ros2 run robot_camera camera_node --list-drivers
ros2 run robot_camera camera_node --driver uvc --check-driver
.venv/bin/colcon test --base-paths src --packages-select robot_camera
.venv/bin/colcon test-result --verbose
```

`preview`、`simulation`、`full` 也包含本包。已初始化的工作区可单独构建。

```bash
.venv/bin/colcon build --base-paths src --packages-up-to robot_camera \
  --cmake-args -DBUILD_SV1=OFF -DBUILD_TESTING=ON -DPython3_EXECUTABLE="$PWD/.venv/bin/python"
```

`--list-drivers` 列出 ament 索引中的驱动 ID。`--driver ID --check-driver` 加载动态库并验证工厂和 ABI。
附带 `--camera NAME` 后还会运行驱动的参数检查。以上步骤都不验证设备是否能出图。

## Unitree VideoHub 网络前摄

支持通过 [VideoHub GetImageSample](https://github.com/unitreerobotics/unitree_sdk2_python/pull/168/files) 返回 JPEG 的设备。用已安装的 [SDK2](../unitree/README.md) 构建 `robot_unitree` 和 `robot_camera`。前者提供只读取帧的独立进程，后者安装 `unitree_videohub` 插件。取流程序由提供方在 ament 的 `robot_camera_helpers/unitree_videohub` 注册相对于安装前缀的可执行文件路径。升级时同步重建两个包，先检查加载的 overlay 中有该注册项。无需 Python SDK 或 SV1 初始化器。先确认设备提供该服务，且没有其他节点发布同一视角。

以下是 R1 前摄示例。将网卡写入本机 `runtime.env` 的 `SIM2REAL_ROBOT_INTERFACE`，在 `configs/local/<robot>/camera/cameras.yaml` 中引用它。

```yaml
head_rgb:
  driver: unitree_videohub
  device: "${SIM2REAL_ROBOT_INTERFACE}"
  width: 1280
  height: 720
  fps: 10
```

宽高用于核对服务返回的 JPEG。帧率限制每秒请求数，按链路带宽选 1–30。时间戳为主机收到回复的时间，无法推断传感器曝光时间。单次 RPC 超时跳过该帧并累计到元数据的 `videohub_timeouts`，已接收完整负载但 JPEG 标记残缺时丢弃该帧并累计 `bad_buffers`，持续无帧由节点看门狗处理。

```bash
source .env
scripts/services/camera.sh head_rgb --check
# 按部署指南启用对应相机服务后验证
.venv/bin/python src/hardware/camera/test/check_camera_stream.py \
  --metadata-topic /camera/head_rgb/frame_metadata --frames 30
```

工作台相机模块只管理预览。按[部署指南](../../../docs/deployment.md#本机采集与导出)分别检查采集方案和导出配置。

## 仅 SV1 需要相机 SDK

默认同时安装 `uvc`、`sv1` 驱动，`BUILD_SV1=OFF` 仅跳过 SV1 初始化助手的构建。
UVC 与预览均无需相机 SDK。使用 SV1 时，向 Unitree 或相机供应方
获取 UnitreeCameraSDK arm64 开发包，按[来源记录](vendor/UnitreeCameraSDK/SOURCE.md)
核对版本。完整解压到工作区 `out/deps/UnitreeCameraSDK/`，或将环境变量
`UNITREE_CAMERA_SDK` 设为已有目录的绝对路径。根目录需包含以下文件。

- `include/` 中的 `UnitreeCameraSDK.hpp`、`StereoCameraCommon.hpp`、`SystemLog.hpp`
- `lib/arm64/` 中的 `libunitree_camera.a`、`libtstc_V4L2_xu_camera.a`、`libsystemlog.a`

在工作区根目录核对开发包完整性。

```bash
sdk="${UNITREE_CAMERA_SDK:-$PWD/out/deps/UnitreeCameraSDK}"
checks="$PWD/src/hardware/camera/vendor/UnitreeCameraSDK/SHA256SUMS"
(cd "$sdk" && sha256sum -c "$checks")
```

头部 SV1 服务使用[独立的 OpenCV 4.2 助手](scripts/build_sv1_opencv42.sh)。
脚本仅支持 Ubuntu 20.04 aarch64，构建前校验上述文件，初始化程序安装到用户目录。
CMake 的可选 `-DBUILD_SV1=ON` 使用当前工作区的 OpenCV，为
`camera_node --driver sv1` 生成同目录助手。`--option init_helper=/path/to/helper` 可显式指定助手的绝对路径。
CMake 也接受 `-DUNITREE_CAMERA_SDK=/absolute/path`，环境变量优先。
完整部署脚本会启停相关服务，操作前请阅读[相机与视频部署](../../../docs/operations.md#相机与视频部署)。

## 设备和话题

在 `configs/local/g1/camera/cameras.yaml` 中按相机 ID 选择驱动、设备、宽高、帧率和可选的 `frame_id`。
[相机模板](../../../configs/robots/g1/services/cameras.yaml.example)提供下列默认映射。
`device` 可以直接填稳定的 `/dev/v4l/by-id/*-video-index0` 路径，也可引用
[本机环境变量](../../../scripts/templates/robots/g1.env.example)。左右腕绑定不同设备，按机器人自身左右核对画面。

| 相机 ID | 设备变量 | 服务采集格式 |
| --- | --- | --- |
| `head_rgb` | `SIM2REAL_CAMERA_DEVICE`，省略时按 USB ID 唯一匹配 | 双目 1856×800，30 FPS |
| `left_wrist_rgb` | `SIM2REAL_LEFT_WRIST_CAMERA_DEVICE` | 单目 1280×720，30 FPS |
| `right_wrist_rgb` | `SIM2REAL_RIGHT_WRIST_CAMERA_DEVICE` | 单目 1280×720，30 FPS |

所有相机使用 `sim2real-camera@<相机 ID>.service`。每个设备可声明多路图像。
主流名为空，对应 `/camera/<相机 ID>/`，命名流对应 `/camera/<相机 ID>/<流名>/`。
每路图像独立使用 SensorDataQoS，队列深度为 2，按订阅需求发布以下话题。

- `image_raw` 发布 `sensor_msgs/msg/Image`，彩色为 bgr8，灰度或红外为 mono8/mono16，深度为 16UC1/32FC1。
- 有标定的流提供 `camera_info`，类型为 `sensor_msgs/msg/CameraInfo`，分辨率、时间戳和坐标系与该路图像一致。
- `image_raw/compressed` 仅为彩色流发布 `sensor_msgs/msg/CompressedImage`，JPEG 输入保留原始字节，RGB8/BGR8 输入按需编码。
- `frame_metadata` 发布 `std_msgs/msg/String`，内容为 [JSON 帧元数据](src/metadata.hpp)，
  包含设备、时间戳、流标识和丢帧计数。

[服务脚本](../../../scripts/services/README.md)按相机 ID 启动。
`scripts/services/camera.sh left_wrist_rgb --check` 校验对应配置、设备匹配和驱动加载，
ID 必填。移除 `--check` 后会实际启动采集。新建视角可使用
`sim2real-camera@<相机 ID>.service`。同一设备已有常驻进程时请勿重复启动。
独立 `camera_viewer` 默认监听 `127.0.0.1:8082`。使用 `--target simulator` 选择仿真首选话题，
或用 `--topic` 指定初始话题。

### 多视角预览

只启动一个预览进程。一个工作台页面的多个相机窗口优先选择尚未使用的已发布话题。
窗口多于可用相机时允许复用，后续发现新相机时优先分给自动复用的窗口。手动选择允许重复。
相机 Viewer 按工作台窗口标识在浏览器本地记住视角。工作台只传窗口标识，不解析相机话题。
同一话题共享 ROS 订阅，每个可见窗口占用一路 MJPEG 连接。

预览进程读取 `configs/local/g1/camera/camera-viewer.yaml`，缺失时使用[配置模板](../../../configs/robots/g1/services/camera-viewer.yaml.example)。
独立启动可以用 `--config` 指定路径。修改配置后重启预览进程即可。

- `max_previews` 限制所有浏览器的并发预览连接数，默认 8。
- `preview_fps` 限制单路发送帧率，默认 10。两项均为正整数，调整时应考虑网络带宽。
- `preferred_topics` 按运行目标指定优先使用的话题，`labels` 可为话题配置中英文短名称。
  这两项均可省略。选择列表来自 ROS 自动发现，未命名的相机从话题生成短名称。

预览左下角切换相机，展开后可见完整话题。右下角 FPS 按当前连接最近两秒发送的帧统计。
齿轮菜单显示采集帧率、帧间隔、预览上限和连接列表。断开某个 IP 会暂停该设备的全部预览。
鼠标离开画面后控件自动隐藏，触屏可直接操作。独立页面使用浏览器语言，嵌入工作台时跟随工作台切换中英文。
预览页面由相机包的 `scripts/camera_viewer.html` 提供，与 `camera_viewer` 一起安装。

## 接入其他相机

| 设备输出 | 接入方法 |
| --- | --- |
| Linux V4L2 单平面采集，支持流式 MMAP 和 MJPEG、YUYV 或毫米 Z16 | 用 [uvc](drivers/uvc/device.hpp) 驱动，按设备能力选择分辨率和帧率 |
| 需要 Unitree SV1 初始化的双目相机 | 用 [sv1](drivers/sv1/driver.cpp) 驱动，在设备锁内调用独立初始化助手，再使用 V4L2 取帧 |
| 只有 H.264、RTSP 或厂商 SDK | 编写独立插件，将彩色数据解码为 RGB8/BGR8 或输出完整 JPEG |
| 已有 ROS 2 驱动 | 直接订阅 JPEG 话题。只有原始 `Image` 时，先用桥接节点转成 JPEG |

深度使用小端无符号 16 位毫米值（0 无效）或 32 位浮点米值（NaN 无效），保留原始字节。
例如 `/camera/bench_rgb/depth/image_raw` 可与 `/camera/bench_rgb/depth/camera_info` 按时间戳配对。
预览和 PICO 视频使用 JPEG。发布深度不会自动将其加入录制配置。

### 普通 USB 相机

UVC 用 `driver_options.pixel_format` 选择输入格式。命令行对应 `--option pixel_format=yuyv` 等。
默认 `mjpeg` 直传 JPEG。`yuyv` 要求偶数宽度，转 BGR8 后按订阅需求发布原图和 JPEG。
`z16_mm` 只适用于已确认每个原始单位为 1 毫米的小端 Z16，按行去掉填充后发布 `16UC1`。
驱动不会读取或修改设备深度比例。其他单位需先转换。SV1 仅使用原有 MJPEG 模式。

复合 USB 相机可能有独立的彩色和深度采集节点。逐个用 `v4l2-ctl` 核对，避免选到元数据节点。
若 `by-id` 重名，分别用 `/dev/v4l/by-path/` 的不同接口路径，并核对 USB ID。
每个独立采集节点用一个实例，分别设置分辨率、帧率和光学坐标系。
彩色实例可沿用 `head_rgb` 并填写 `driver_options: {pixel_format: yuyv}`，
深度实例可用 `head_depth` 和 `driver_options: {pixel_format: z16_mm}`。
同时验证两路持续出帧。单目回传还需将视频通道改成 `layout: mono`、`view: full`。

在仓库根目录执行。用 `v4l-utils` 提供的 `v4l2-ctl` 检查一台空闲设备，将示例路径换成实际路径。
默认选择设备列出的 `MJPG` 模式。节点会核对分辨率，协商帧率与请求值的差须在 0.1 FPS 以内。

```bash
source .env
ls -l /dev/v4l/by-id/
device=/dev/v4l/by-id/usb-EXAMPLE-video-index0
v4l2-ctl --device "$device" --list-formats-ext
ros2 run robot_camera camera_node --driver uvc --camera bench_rgb --device "$device" \
  --width 1280 --height 720 --fps 30
```

`bench_rgb` 是独立的测试名称，ID 以英文字母或下划线开头，只能包含英文字母、数字和下划线。
要在服务中加入此相机，可在 `configs/local/g1/camera/cameras.yaml` 加一项。
替换现有头摄时保留 `head_rgb`，改用对应的设备参数，移除旧的 `driver_options` 引用。
`scripts/init_local_configs.sh` 从 [SV1 模板](drivers/sv1/camera-sv1.yaml.example) 创建
`configs/local/g1/camera/camera-sv1.yaml`。UVC 和 SV1 支持 `usb_id`，只有 SV1 接受 `init_helper`（绝对路径或 `~/`）。
如果同时指定路径和 USB ID，驱动会校验二者一致。仅给 USB ID 时必须唯一匹配。

```yaml
bench_rgb:
  driver: uvc
  device: /dev/v4l/by-id/usb-EXAMPLE-video-index0
  width: 1280
  height: 720
  fps: 30
```

执行 `scripts/services/camera.sh bench_rgb --check` 校验配置。
安装服务定义后执行 `systemctl --user enable --now sim2real-camera@bench_rgb.service`。

### 编写独立驱动

[pattern 示例](examples/pattern/) 是可单独安装的 ament 包，默认生成 RGB8，添加 `--option rgbd=1` 后同步生成半分辨率深度、标定和红外图像。
构建时只需要已安装的接口，默认工作区会跳过示例。运行前先在空闲的本机 ROS 域测试。

```bash
source .env
cmake -S src/hardware/camera/examples/pattern -B out/pattern/build \
  -DPython3_EXECUTABLE="$PWD/.venv/bin/python" -DCMAKE_INSTALL_PREFIX="$PWD/out/pattern/install"
cmake --build out/pattern/build --target install
export AMENT_PREFIX_PATH="$PWD/out/pattern/install:$AMENT_PREFIX_PATH"
export ROS_DOMAIN_ID=181 ROS_LOCALHOST_ONLY=1
unset CYCLONEDDS_URI
printf '100 20 10\n' > out/pattern/color.txt
ros2 run robot_camera camera_node --driver pattern --check-driver
ros2 run robot_camera camera_node --driver pattern --camera bench_rgb \
  --driver-config "$PWD/out/pattern/color.txt" --option rgbd=1 --width 640 --height 480 --fps 20
```

在另一终端使用下文预览命令。加载 `.env` 后需同样设置 `ROS_DOMAIN_ID=181`、
`ROS_LOCALHOST_ONLY=1` 并执行 `unset CYCLONEDDS_URI`。自动测试
[driver_extension.py](test/driver_extension.py) 独立构建示例，检查动态发现、参数校验、原始图像、
JPEG 及元数据是否使用相同时间戳。

1. 复制示例包到单独的工作区，更改 `package.xml` 和 CMake 工程名。选择唯一驱动 ID，
   只用小写字母、数字和下划线，首字符为字母。SDK 依赖放在驱动包内。
2. 继承 [camera::CameraSource](include/camera/driver.hpp)。构造和 `validate` 不打开设备。
   `open` 打开设备并返回实际身份和非空 `streams` 列表。每路有独立的编码、尺寸、帧率、坐标系和可选标定。`device` 可表示设备路径或厂商标识。
   `driver_options` 可填写字符串映射或引用本地 YAML 映射，启动器将各项原样传为 `--option KEY=VALUE`。
   `driver_config` 指向可选的厂商文件，格式由驱动校验。
3. `read` 在有限时间内返回一帧或 `std::nullopt`，断开时抛出异常。检查停止标志，在析构时释放设备。
   `Frame::stream` 必须与已声明的流名相同，命名流用单个 ROS 标识符。每次可返回任意一路。
   `Frame::data` 独占完整 JPEG 或逐行紧密排列的像素。同步帧共用 Unix 纳秒时间戳 `stamp_ns`，
   未提供时节点记录主机接收时间。可选 `driver_sequence` 用于统计跳帧。不要在驱动中发布 ROS 消息。
4. 在 [C++ 源码](examples/pattern/driver.cpp) 以 `ROBOT_CAMERA_REGISTER_DRIVER("my_camera", MyCamera)`
   注册实现。在 [CMake](examples/pattern/CMakeLists.txt) 中使用 `find_package(robot_camera REQUIRED)`、
   `add_library(my_plugin MODULE driver.cpp)` 和 `robot_camera_register_driver(my_camera my_plugin)`。
   安装后生成 `robot_camera_drivers/my_camera` 资源及 `lib/librobot_camera_driver_my_camera.so`。
5. 使用与主程序一致的 C++17 编译器和标准库 ABI，相机接口为 ABI 2，旧驱动需按新接口重新构建。把可信安装前缀加入启动进程的
   `AMENT_PREFIX_PATH` 后重新启动该进程。先运行 `--driver my_camera --check-driver`，
   再用 `driver: my_camera` 加入本机配置。`driver_config` 相对路径以 `configs/local/` 为基准。

常驻服务需要在自己的环境中找到第三方驱动。以 CMake 独立安装的插件为例，可在
`configs/local/runtime.env` 添加下面一行，将安装前缀换成实际绝对路径。
若厂商还提供动态库，请按其说明配置运行时搜索路径。

```bash
AMENT_PREFIX_PATH="/absolute/path/to/my_camera/install${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
```

### 对接外部 ROS 驱动

以 `/camera/bench_rgb/image_raw/compressed` 为例，同一 ROS 域内的驱动发布
`sensor_msgs/msg/CompressedImage`，`data` 每条消息含一张完整 JPEG，`format` 推荐
`bgr8; jpeg compressed bgr8`。`header.stamp` 填写与机器人时间基准一致的图像时间，
`header.frame_id` 指向对应相机坐标系。内置节点使用 SensorDataQoS，深度 2。

若驱动支持 ROS 参数，可在它的启动命令末尾添加以下重映射，左侧换成原话题。

```bash
--ros-args -r /driver/color/image_raw/compressed:=/camera/bench_rgb/image_raw/compressed
```

### 验证与下游配置

保持采集进程运行，在另一终端验证。检查程序在 20 秒内等待三个不同时间戳的帧，
检查 JPEG 首尾标记和大小（每帧超过 1000 字节）。再打开 [本机预览](http://127.0.0.1:18082/)
核对实际画面、朝向和帧率。已有 Workbench 时也可从相机列表选择新话题。

```bash
source .env
topic=/camera/bench_rgb/image_raw/compressed
.venv/bin/python src/hardware/camera/test/check_camera_stream.py --topic "$topic"
ros2 run robot_camera camera_viewer --topic "$topic" --host 127.0.0.1 --port 18082
```

预览会发现有发布者的 `CompressedImage` 话题。录制、导出和模型输入分别配置。

- 替换已有相机时复用对应 ID，确保同一话题只保留一个图像源。[真机录制](../../../configs/robots/g1/recorder.yaml)
  默认要求头部图像和 `/camera/head_rgb/frame_metadata`，双腕可选。外部驱动可由桥接节点发布
  `std_msgs/msg/String` 格式的 JSON 对象，参考[帧元数据](src/metadata.hpp)填写真实的
  流标识、序号、图像时间戳和尺寸。若没有元数据，需在自定义录制配置中调整必需话题。
- 增加独立视角时，在录制配置加话题，在 [LeRobot 配置](../../../configs/robots/g1/export.yaml)同步添加
  `sources` 和 `outputs`，用短片段核对导出的视角与时间对齐。
- [VLA](../../../configs/robots/g1/inference/robot.yaml) 可指定 `image_topic`、`wrist_image_topics`。
  当前支持头部或头部加双腕，按模型要求核对布局，`format` 必须含小写 `jpeg`。
- [PICO 视频服务](../pico/video_sender/README.md) 从 `configs/local/g1/video/pico-video.yaml` 读取每路图像的 `topic`。
  单目使用 `layout: mono` 和 `view: full`。

### 增加第四路录制视角

以下示例将 `bench_rgb` 作为可选视角。把两段内容分别合并到对应配置的现有键下，保留其他条目。
只需要网页预览时跳过此步。

```yaml
# configs/robots/g1/recorder.yaml
targets:
  robot:
    topics:
      /camera/bench_rgb/image_raw/compressed:
        type: sensor_msgs/msg/CompressedImage
        required: false
```

```yaml
# configs/robots/g1/export.yaml
sources:
  bench_rgb:
    topics: {real: /camera/bench_rgb/image_raw/compressed, sim: null}
    adapter: image
    output: camera.bench_rgb
    required: false
outputs:
  observation.images.bench_rgb: [camera.bench_rgb]
```

配置变更后用新录制任务验收。确认 MCAP 有该话题的实际帧，转换结果有
`observation.images.bench_rgb` 且画面可读。可选话题缺失时，任务完成本身无法证明新相机已录到。
