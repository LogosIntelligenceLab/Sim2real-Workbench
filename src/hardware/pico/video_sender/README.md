# PICO JPEG 视频

`video_sender` 默认将 ROS `sensor_msgs/msg/CompressedImage` 的原始 JPEG 转发到
PICO；也可为预览独立开启缩放和 JPEG 重编码。相机发布、录制和视频连接独立。
默认 TCP 13579 允许并发连接；本机控制接口在 127.0.0.1:13581。

## 安装

`./install.sh full` 包含 `robot_video_sender`。也可在已初始化的 ROS 2 工作区中按
[验证](#验证)单独构建该包。程序使用 ROS 图像接口、yaml-cpp 和本机编码库，
无需 Unitree SDK 或本地采集设备。图像源见[相机采集](../../camera/README.md)。
构建与[常驻服务安装](../../../../scripts/services/README.md)分开进行。

## 相机与按需传输

| camera_id | 默认 ROS 话题 | 显示方式 | 最大发送帧率 |
| --- | --- | --- | --- |
| `head_rgb` | `/camera/head_rgb/image_raw/compressed` | 原双目图的左半幅，由 PICO 裁剪 | 30 FPS |
| `left_wrist_rgb` | `/camera/left_wrist_rgb/image_raw/compressed` | 完整单目图 | 15 FPS |
| `right_wrist_rgb` | `/camera/right_wrist_rgb/image_raw/compressed` | 完整单目图 | 15 FPS |

执行 `scripts/init_local_configs.sh` 从[模板](../../../../configs/robots/g1/services/pico-video.yaml.example)补齐
`configs/local/g1/video/pico-video.yaml`。每个 `streams` 键定义一个与硬件无关的 `camera_id`，
可以只保留一路、改名或增加通道。上表是默认配置。旧头显若固定请求某些 ID，请保留这些键并修改其话题。

```yaml
host: 0.0.0.0
port: 13579
control_port: 13581
default_camera: front
streams:
  front:
    topic: /external/front/compressed
    fps: 30
  desk:
    topic: /camera/desk_rgb/image_raw/compressed
    fps: 12
    preview_max_width: 640
    preview_jpeg_quality: 70
```

`camera_id` 使用英文字母、数字、下划线、点和短横线。至少配置一路，
`default_camera` 省略时取首项。只接受绝对 ROS 话题及完整 JPEG 格式的
`sensor_msgs/msg/CompressedImage`。每路默认 `layout: mono` 和 `view: full`。
左右拼接的双目图配置 `layout: side_by_side`，可选择 `full`、`left_half` 或 `right_half`。

```bash
./scripts/services/video.sh --check
systemctl --user restart sim2real-video.service
```

单独运行可用 `ros2 run robot_video_sender video_sender --config configs/local/g1/video/pico-video.yaml`。
`--check` 校验文件，不绑定端口，不验证话题是否正在发布。
每个 TCP 连接选择一路，连接总数上限为通道数的两倍且至少为 6，包含尚未完成握手的连接。
实际发送帧率取接收端请求与通道上限的较小值，不改变相机或录像帧率。
每路仅在有接收请求时订阅 ROS 图像，缓存最新一帧；连接关闭后自动退订。
各路独立处理网络背压、断线和重连，仍共享实际无线链路的带宽。
视频帧从 ROS 接收时起具有 500 毫秒的发送截止时间；部分写入不会延长截止时间。
超过截止时间会重置该连接，接收端重连后取最新图像，避免在半个 JPEG 后继续拼接新帧。
这约束应用写入 TCP 的时间，不包含已写入内核后的确认时间，也不保证端到端帧龄。

## 低带宽预览

在 YAML 的每个通道内分别设置参数。预览设置不修改相机或录制消息。

| 参数 | 省略时 | 低带宽示例 |
| --- | --- | --- |
| `fps`（1～60） | 30 | 15 |
| `preview_max_width` | 0 | 640 |
| `preview_jpeg_quality` | 70 | 65 |

宽度 `0` 保持原始 JPEG 字节；正值按宽度上限缩小并保持长宽比，不放大。
宽度须为 32～4096 的偶数，JPEG 质量为 1～100，仅在重编码时生效。
头部宽度指完整双目图：1856×800 缩为 1280×552 后，PICO 裁出的单眼为 640×552；
保持原有 `side_by_side`、`left_half` 协议。1280×720 腕部图缩为 640×360。

预览编码在发送线程中执行，使用 TurboJPEG 的 IDCT 缩放及单线程 OpenCV resize；
其耗时包含在原有 500 ms 截止时间内。
`/health` 的每路 `sent_bytes` 是累计 JPEG 载荷字节数，`preview_encode_ms` 是最近一帧的
预览处理耗时。结合 `sent` 增量测实际帧率和带宽；相机静止、运动及多路同开应分别验证，
不能由配置的质量或分辨率直接推断实际码率。构建需要 `libturbojpeg0-dev` 和 OpenCV core/imgproc/imgcodecs。

## 协议兼容

沿用协议 v2：`type:u8 | length:u32 big-endian | payload`，
CONFIG=1、VIDEO=2、STATUS=3。VIDEO 的负载为完整 JPEG。

[PICO Unity 客户端](https://github.com/SuLvXiangXin/XRoboToolkit-Unity-Client/blob/generic-video/Docs/generic-video_zh.md)
先连接 XR 主机的 TCP 13579，发送一个 STATUS 查询。发送端直接返回 CONFIG，随后关闭这条查询连接。
该操作不需要相机出帧，不创建 ROS 订阅。

```json
{"protocol":2,"codec":"jpeg","list_cameras":true,"include_topics":true}
```

```json
{"protocol":2,"codec":"jpeg","default_camera":"front","available_cameras":["front","desk"],"topics":["/external/front/compressed","/camera/desk_rgb/image_raw/compressed"]}
```

连接 PC Service 后，在 **XRoboToolkit Video** 中选择 **GENERIC → Preview**。
首次默认打开主相机。顶部六个布局图标从左到右为单画面、画中画、双画中画、双画面、一主两副或四宫格。
点击各窗口的下拉框选择 Topic，副窗可点「Set Main」交换画面。拖动左上角移动整个面板，
拖动右下角缩放。「Reset」恢复面板位置和大小。「Clear」清空所选窗口，「X」关闭预览。布局和选源按主机和端口保存。
选择菜单打开时刷新列表，也可手动刷新。后台每 10 秒重新查询，失联时每 3 秒重试。

新版查询加上 `include_topics: true`，返回的 `topics` 与 `available_cameras` 按索引对应。
YAML 通道优先，保留已有 ID、裁剪和限帧设置。其他有发布者的 ROS
`sensor_msgs/msg/CompressedImage` 话题自动加入，跳过 `/compressedDepth`，
默认全幅、30 FPS 上限。发现阶段仅检查类型，选中后才校验 JPEG，PNG 等其他格式无法显示。
只在可信局域网使用。要限制到 YAML 通道，在配置顶层设置 `discover_topics: false` 并重启服务。
旧版查询省略 `include_topics` 时仍只返回配置的 ID，未升级的发送端可按 ID 选源。

同一路相机在多个窗口复用一条连接和纹理，隐藏或清空最后一个使用它的窗口会停止该路。
每个不同的相机 ID 建立独立连接，发送 STATUS 例如

```json
{"protocol":2,"codec":"jpeg","camera_id":"desk","fps":60}
```

不带 `camera_id` 的旧客户端使用 `default_camera`。未知相机或非法帧率会关闭连接。
CONFIG 包含所选 `camera_id`、`available_cameras`、`default_camera` 及该路格式和会话信息。
接收端核对相机 ID、完成 Surface 初始化后以 `session` 和 `ready:true` 确认，再开始发送视频。
该路分辨率或源配置变化会重建相应会话，其他相机保持连接。旧版固定三窗口客户端仍需要模板中的三个 ID。

## 在线切换话题

控制接口只监听本机。`POST /source` 仅操作 YAML 中的通道，影响该通道的所有接收者。头显选源无需调用此接口。下例把 `desk` 临时切换到另一条 JPEG 话题。

```bash
curl -fsS http://127.0.0.1:13581/health
curl -fsS -H 'Content-Type: application/json' \
  -d '{"camera_id":"desk","topic":"/external/side/compressed","layout":"mono","view":"full"}' \
  http://127.0.0.1:13581/source
```

`POST /source` 需要 `topic`，不传 `camera_id` 时更新默认通道。省略布局和视图时保留当前值，
改为单目会自动使用全幅。重复提交相同设置不会重连。有效变更会清空该路缓存并结束其旧会话，
客户端应重新握手。其他通道保持连接。返回成功代表已接受配置，实际出帧还需核对发布方和接收计数。
在线变更仅存于内存，需持久保留时同步修改 YAML。新增、删除通道或修改编码参数后重启视频服务。

`GET /health` 返回 `default_camera`、`available_cameras` 和 `cameras`。
其中 `available_cameras` 是配置的 ID，`cameras` 还包含扩展查询发现的通道。每路报告配置、连接数、`generation`、收发计数和错误。原顶层 `source` 和 `video` 对应默认通道。
接收端报告的显示年龄从完整数据包接收时开始，不是相机到显示的端到端时延。

## 验证

```bash
source .env
.venv/bin/colcon build --base-paths src --packages-select robot_video_sender --cmake-args -DBUILD_TESTING=ON
.venv/bin/colcon test --base-paths src --packages-select robot_video_sender
```

`video_streams_test` 在回环网络验证 8 个配置通道与自动发现话题并发、按需退订、逐路切换、配置校验及默认通道。
`video_ros_test` 在独立 ROS Domain 中验证三路并发、原始 JPEG 保持不变、
旧客户端、帧率上限、未知相机拒绝、关闭退订，以及反馈分包、慢接收端超时和重连后的
新鲜帧。`video_send_test` 验证持续部分进展不会延长整包发送截止时间。
实际部署还需在 PICO 验证三路纹理、模式切换、断线恢复，以及视频开启前后的
Unity 帧率和姿态发送间隔。服务启停遵循[运行约定](../../../../docs/operations.md)。
