# PICO 视频回传

先选定 `SIM2REAL_ROBOT`，运行 `bash scripts/init_local_configs.sh --robot "$SIM2REAL_ROBOT" video`。只读取该机型的 `configs/local/<robot>/video/pico-video.yaml`。

确认头显请求的 `camera_id` 和现有 ROS JPEG 发布者。回传服务可直接订阅外部图像，与[相机采集](camera.md)及 [XR 接收](input.md)独立。

## 配置通道

按[模板](../../../../configs/robots/g1/services/pico-video.yaml.example)填写 `configs/local/g1/video/pico-video.yaml`。以下示例仅演示本机验证，头显接入时将 `host` 改为目标网络可达的监听地址，选择空闲且不同的端口。

```yaml
host: 127.0.0.1
port: 13579
control_port: 13581
default_camera: desk
streams:
  desk:
    topic: /camera/desk/image_raw/compressed
    layout: mono
    view: full
    fps: 15
```

- 至少配置一路。ID 用英文字母、数字、下划线、点或短横线，保留客户端依赖的 ID。`default_camera` 指向已有通道。每路使用绝对话题和完整 JPEG 的 `CompressedImage`。
- 双目拼接用 `side_by_side`，选择 `full`、`left_half` 或 `right_half`。按[带宽说明](../../../../src/hardware/pico/video_sender/README.md#低带宽预览)分别设置 `preview_max_width` 和 `preview_jpeg_quality`，对照实测发送量和画质。
- `scripts/services/video.sh --check` 校验本机文件。独立文件用 `ros2 run robot_video_sender video_sender --config "$config" --check`。检查期间不绑定端口。

## 在线切换与验证

[控制接口](../../../../src/hardware/pico/video_sender/README.md#在线切换话题)只监听本机。`POST /source` 切换已有通道的话题、布局与视图，客户端需重新握手。临时修改只在内存生效。持久化需更新 YAML，增删通道或改变编码时刷新 `sim2real-video.service`。

用 `curl -fsS "http://127.0.0.1:$control_port/health"` 核对通道、连接、`generation` 和收发计数。让头显实际请求该路后再检查画面方向、帧率、断线恢复及其他通道是否连续。
