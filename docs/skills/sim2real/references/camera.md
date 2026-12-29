# 相机采集

先选定 `SIM2REAL_ROBOT`，运行 `bash scripts/init_local_configs.sh --robot "$SIM2REAL_ROBOT" camera`。只读取该机型的 `configs/local/<robot>/camera/cameras.yaml`。

先确认是替换设备、增加视角，还是订阅已有图像。执行 `ros2 run robot_camera camera_node --list-drivers`，核对目标 ROS 域、设备占用和已发布话题。

## 选择接入方式

| 现场条件 | 处理 |
| --- | --- |
| Unitree VideoHub 网络前摄 | 按[网络前摄](../../../../src/hardware/camera/README.md#unitree-videohub-网络前摄)使用 `unitree_videohub`，指定机器人有线网卡。该接口无需本地视频设备节点 |
| 已有 ROS 2 图像源 | 按[外部驱动约定](../../../../src/hardware/camera/README.md#对接外部-ros-驱动)直接订阅完整 JPEG 的 `CompressedImage`。仅有原始 `Image` 时为预览增加 JPEG 桥接，保留时间戳和坐标系。跳过采集实例配置 |
| 普通 USB 设备 | 在空闲设备上用 `v4l2-ctl --device "$device" --list-formats-ext` 选实际支持的 [MJPG、YUYV 或毫米 Z16 模式](../../../../src/hardware/camera/README.md#普通-usb-相机)。`uvc` 要求 V4L2 单平面流式采集与 MMAP |
| 已有专用插件 | 使用对应驱动及其参数。需要 SV1 初始化时核实 [SDK 和助手](../../../../src/hardware/camera/README.md#仅-sv1-需要相机-sdk) |
| 只有 H.264、RTSP 或专用 SDK | 先查可复用的 ROS 驱动。没有适配实现时按下文新增插件 |

## 配置采集实例

按[模板](../../../../configs/robots/g1/services/cameras.yaml.example)合并到 `configs/local/g1/camera/cameras.yaml`，替换示例路径和模式。替换同一视角时保留 ID 并清理旧驱动参数。增加视角使用独立 ID，匹配 `[A-Za-z_][A-Za-z0-9_]*`。同一采集节点的多路输出共用一个实例，独立 V4L2 采集节点分别配置。

```yaml
bench_rgb:
  driver: uvc
  device: /dev/v4l/by-id/usb-EXAMPLE-video-index0
  width: 1280
  height: 720
  fps: 30
```

- [启动器](../../../../scripts/services/camera.py)要求 `driver` 和正整数 `width`、`height`、`fps`。设备标识按驱动填写，优先稳定路径。UVC 也可用唯一匹配的 `usb_id`。检查不同 ID 没有指向同一设备。
- 可选 `frame_id` 指定坐标系。`driver_options` 是字符串映射或指向该映射的 YAML 文件，数值和布尔值也要加引号。`driver_config` 仅用于支持它的厂商文件。两类文件路径均相对 `cameras.yaml` 所在目录解析。
- 顶层不接受 `topic`、`outputs`。节点按 `/camera/<ID>[/<流名>]` 发布 `image_raw`、彩色流的 `image_raw/compressed`、`frame_metadata` 和有标定时的 `camera_info`。

## 新增驱动

按[插件步骤](../../../../src/hardware/camera/README.md#编写独立驱动)从 [pattern 示例](../../../../src/hardware/camera/examples/pattern/)建立独立包。涉及独立 DDS 运行时的 SDK 放在厂商子进程中，其他 SDK 限定在驱动内部。

1. 实现 [CameraSource](../../../../src/hardware/camera/include/camera/driver.hpp)。`validate` 不开设备，`open` 返回身份和各流描述。`read` 限时返回带流名的帧，支持停止和断开，ROS 发布交给公共节点。
2. 彩色提供完整 JPEG 或 RGB8/BGR8，深度按[编码约定](../../../../src/hardware/camera/README.md#接入其他相机)保留精度。同步流共用 Unix 纳秒时间戳，核对各流尺寸、坐标系和标定。
3. 用相同 ID 调用 `ROBOT_CAMERA_REGISTER_DRIVER` 和 `robot_camera_register_driver`。构建安装后让终端及[服务](services.md)都能发现可信安装前缀和动态库。参考[扩展测试](../../../../src/hardware/camera/test/driver_extension.py)验证插件发现、参数和多流输出。

## 分层验收

1. `scripts/services/camera.sh "$id" --check` 校验实例和驱动。仅执行 `--driver ID --check-driver` 只验证插件加载。实际协商分辨率和帧率要等开流后确认。
2. 部署时只处理对应的 `sim2real-camera@<ID>.service`。用 `ros2 topic info -v "$topic"` 核对发布者、类型和 QoS。用 `.venv/bin/python src/hardware/camera/test/check_camera_stream.py --topic "$topic"` 检查 JPEG 到帧。录制需要元数据时加 `--metadata-topic "/camera/$id/frame_metadata" --frames 30`，再核对画面、朝向和帧率。深度流另查单位、无效值和时间对齐。
3. 按需求分别验证[预览](camera-viewer.md)、[回传](video.md)和[推理](inference.md)。录制前检查必需的帧元数据。新增视角按[录制和导出示例](../../../../src/hardware/camera/README.md#增加第四路录制视角)配置，短片段确认 MCAP 有实际帧且导出图像与时间正确。
