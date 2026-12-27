# 多源温度监控

每个用户运行一个 `sim2real-temperature.service`，绑定工作站选择的机器人。切换 Workbench 预览不会切换实体设备。服务独立于 WBC，不发送控制指令。运行与配置见 [Sim2Real Skill](../../../docs/skills/sim2real/references/temperature.md)。

## 接口边界

- `robot_temperature` 监听各源的状态，负责样本校验、按组阈值、告警迟滞、重复间隔、日志和状态文件。每个源有独立进程、通信库和超时。阻塞或退出时重建该读取进程，其余来源继续更新。
- 设备插件按 [Driver](../common/include/robot_hardware/temperature_driver.hpp) 提供数据。传输、校验、物理地址映射、量程和厂商字段由插件处理。现有 [HG 适配器](../unitree/services/temperature/) 仅订阅 LowState。[手部适配器](drivers/hand_telemetry/) 复用手桥发布的消息。
- [语音服务](../voice/README.md)按工作台语言渲染。每个来源独立替换或取消自己排队的告警。语音不可用时仍保存状态和事件。

## 增加插件

参考 [Demo Bot](../examples/demo_bot/temperature.cpp)。独立 ament 包依赖 `robot_hardware`，链接 `robot_hardware::api`，实现 `configure(robot, config_path)`、`open()`、`read(now_s)`。构造和配置检查仅校验本地参数。首次连接放在 `open()`。使用 `ROBOT_TEMPERATURE_REGISTER_DRIVER("my_sensor", MyDriver)` 导出，在 `ament_package()` 前注册。

```cmake
find_package(robot_hardware REQUIRED)
add_library(my_sensor MODULE sensor.cpp)
target_link_libraries(my_sensor PRIVATE robot_hardware::api)
robot_hardware_register_driver(robot_temperature my_sensor my_sensor)
```

`read` 返回 [Sample](../common/include/robot_hardware/temperature.hpp)。序号和本机单调时钟秒数对应最后一次真实接收，缓存命中保留原值。部件 `id` 在源内唯一，`group` 匹配配置，`celsius` 为非空有限数值数组。可带双语 `labels` 和整型 `diagnostics`。热状态按部件 ID 保持，重排不影响告警。测点数量、ID、组或探头数量改变时重新部署配置并重启。整帧含元数据的 CBOR 上限为 64 KiB。缺测抛出异常，明确无该能力时抛出 `Unsupported`。允许重连的驱动在 `read` 内自行恢复连接。

## 使用状态

原子快照 `$XDG_RUNTIME_DIR/sim2real-temperature.json` 的版本为 2。顶层含 `robot`、`received_monotonic_s`、`valid_until_monotonic_s`、`sources`。每个来源有自己的 `state`、`driver`、`required`、`alarms_enabled`、`label`。只有 `online` 且快照与样本均未过期时才使用 `components`。每部件含 `alarm`。查询命令保留离线来源的原因，清除过期值。机型不符、快照过期或没有有效来源时退出码非零。部分可用时调用方应逐项检查所需来源。日志目录为 `data/temperature/<robot>/`，每份 10 MiB，最多保留五份历史文件。
