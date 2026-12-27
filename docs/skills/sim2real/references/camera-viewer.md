# 相机预览

[Viewer](../../../../src/hardware/camera/README.md#多视角预览)发现发布 JPEG 的 `sensor_msgs/msg/CompressedImage`。先用 `ros2 topic info -v "$topic"` 查域内的发布者和类型。只有原始图像时按[采集指南](camera.md)处理。一个进程可服务多个窗口，各窗口在 Viewer 内选择话题。

## 本机配置

修改 `configs/local/g1/camera/camera-viewer.yaml`，缺失时使用[模板](../../../../configs/robots/g1/services/camera-viewer.yaml.example)。独立启动可显式传 `--config`，`--topic` 覆盖初始选择。示例中的话题换成实际名称，保留其他目标和标签。

```yaml
max_previews: 6
preview_fps: 12
preferred_topics:
  robot: /camera/desk/image_raw/compressed
labels:
  /camera/desk/image_raw/compressed: {zh-CN: 桌面, en: Desk}
```

- 两个上限都用正整数。`max_previews` 统计所有浏览器的并发预览连接，`preview_fps` 限制发送频率。`preferred_topics` 用 `robot` 或 `simulator` 分目标指定首选项，其他发现的话题仍可选。
- 离线按[实际加载器](../../../../src/hardware/camera/scripts/view_camera.py)的 `load_viewer_config(path, target)` 解析两个目标。新增预览能力时在该模块及[页面](../../../../src/hardware/camera/scripts/camera_viewer.html)维护，参考[并发测试](../../../../src/hardware/camera/test/preview_limits_test.py)。

## 验收

只刷新预览进程。访问实际 Viewer 地址的 `topics.json`、`status.json`，核对发现列表和连接数。开两个窗口分别切换话题，检查画面独立、帧率、中英文标签及关闭后的连接释放。预览设置不改变录制与回传。
