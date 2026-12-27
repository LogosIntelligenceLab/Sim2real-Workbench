# 灵巧手

如果驱动能提供温度，按[温度配置](temperature.md)在统一服务中逐侧订阅手桥遥测。核对能力声明、关节顺序和过期状态。没有传感器时保留不支持状态，避免使用零值代替。

先用 `ros2 run robot_hand hand_node --list-drivers` 查硬件驱动，再用 `python3 scripts/robot.py describe "$robot"` 查 `hand_options`。按用户目标区分独立设备、机器人装配和手部动作映射。

| 目标 | 需要配置 |
| --- | --- |
| 更换同型号设备 | 保留匹配的驱动与装配，按物理侧别更新设备身份、通信参数和实际行程 |
| 用已支持的手搭配另一台机器人 | 查目标机型是否已有装配。缺失时注册装配，核对安装位置和所需映射 |
| 新型号或新协议 | 先验证驱动，再按需注册装配和映射。关节数相同也要核对运动含义、方向、零点、耦合与限位 |
| 只改抓握方式 | 核对现有装配和有效行程，调整手部映射或新增映射插件 |

## 配置设备实例

按[模板](../../../../configs/robots/g1/services/hands.yaml.example)合并到 `configs/local/<robot>/hand/hands.yaml`。在服务环境设置 `SIM2REAL_ROBOT` 时，每个启动的实例必须与其一致。以下是[示例机器人](../../../../src/hardware/examples/demo_bot/)与[模拟驱动](../../../../src/hardware/hand/examples/two_axis/)安装后的单侧配置。实际设备按对应驱动替换参数。

```yaml
left_hand:
  robot: demo_bot
  hand_id: two_axis
  driver: two_axis
  side: left
  namespace: ''
  rate_hz: 100
  command_timeout_s: 0.3
  driver_config: {label: bench}
```

- [配置解析器](../../../../src/hardware/hand/src/config.hpp)用实例键作为设备名。装配只用 `left_hand` 和 `right_hand`，与实际侧别一致，只配置装配存在的侧。单独调试可省略 `hand_id`，使用 `gripper` 等名称。`left`、`right` 为保留名。
- `robot`、`namespace`、`driver`、`rate_hz`、`command_timeout_s` 和 `driver_config` 必填。轮询频率非负，0 表示随设备读取，写入频率由驱动报告。超时必须为正。驱动参数可内联或引用相对当前 YAML 的文件，按序列号等稳定标识绑定设备。
- 默认话题为 `/hand/left/` 或 `/hand/right/`。自定义命名空间要同步核对所有订阅方，Workbench 默认检查标准路径。`position_limits_rad` 需要装配，只能按关节收窄行程并包含静止角。

## 按缺失能力扩展

1. **驱动。** 按[驱动步骤](../../../../src/hardware/hand/README.md#编写驱动)独立实现 [Driver 和 Device](../../../../src/hardware/hand/include/hand/driver.hpp)。配置时不连接，连接时核实身份、侧别和物理限位。只读时禁写。读写设超时，反馈使用实测 rad 和 rad/s。用同一 ID 调用 `ROBOT_HAND_REGISTER_DRIVER` 与 `robot_hand_register_driver`。
2. **装配。** 按[装配注册](../../../../src/core/description/README.md#身体与手部装配)调用 `robot_description_register_hand`。核对 `body_asset`、独立 `asset` 和驱动 ID。按各侧实际顺序声明 `joints/lower/upper/rest`，左右自由度可不同。安装 JSON 及关联资源，确保终端、[服务](services.md)和 Workbench 加载相同安装前缀。
3. **映射。** 按[更换手部](../../../../src/motion/retarget/README.md#更换手部)设置 `hand_mapping`。扳机映射按装配顺序给出张开、闭合角度。需要 IK 时核对 `hand_model`。新算法独立注册 HandMapper，检查 Retarget 是否覆盖装配默认值。
4. **下游。** [仿真](simulator.md)需整机模型和匹配的关节、执行器与行程。[推理](inference.md)需核对装配对应的协议和观测维度。扩展控制、力矩、遥测和触觉按[消息接口](../../../../src/hardware/hand/README.md#话题与运行)分别确认驱动支持和实际发布情况。

## 分层验收

1. 使用装配时先用 `python3 scripts/robot.py describe "$robot" --hand "$hand"` 核对选择。逐实例执行 `scripts/services/hand.sh "$id" --check-driver`。驱动可能延迟到连接时检查关节。新驱动先参考[离线测试](../../../../src/hardware/hand/test/check_external_driver.py)验证错侧、错序和超时，另用模拟设备验证[断线重连](../../../../src/hardware/hand/README.md#验收)。
2. 设备空闲且允许连接时，先用 `scripts/services/hand.sh "$id" --read-only` 核对身份、实测位置和行程。每只手只运行一个进程。检查 `status` 心跳、连接、`capabilities` 与 `stream_id`，核对关节顺序和有效限位。
3. 接入 Workbench 时，用 `install/robot_workbench/lib/robot_workbench/check_hands "$robot" "$hand" collection` 检查采集绑定，独立安装时替换前缀。控制验收用末尾参数 `wbc`，要求可写的 `position` 模式。检查工具本身不发送动作。只读进程退出后才可按部署要求启用对应的 `sim2real-hand@<ID>.service`。
4. 按目标验证[重定向](retarget.md)、[控制](wbc.md)和[录制](recorder.md)。用短片段核对每侧实测反馈、时间戳与[导出](export.md)维度，区分已提交动作和实际位置。
