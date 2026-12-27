# 温度监控

## 配置顺序

1. `./install.sh temperature --tests` 构建通用服务、手部适配器、描述和语音。使用宇树 HG 时按[硬件包](../../../../src/hardware/unitree/README.md)安装匹配机型，开启 `SIM2REAL_UNITREE_TEMPERATURE`。外部驱动按[插件接口](../../../../src/hardware/temperature/README.md)安装，通过 [运行环境](runtime.md) 加载其前缀。
2. 在 `configs/local/runtime.env` 设置 `SIM2REAL_ROBOT`，在 `configs/local/<robot>/runtime.env` 设置设备网卡。执行 `bash scripts/init_local_configs.sh --robot "$robot" temperature voice`。按[示例](../../../../configs/robots/g1/services/temperature.yaml.example)在 `configs/local/<robot>/temperature/temperature.yaml` 配置来源和阈值，网卡、域和话题放在同目录的驱动配置里。
3. 每一路使用独立的 `sources.<id>`，ID 为小写字母开头的小写字母、数字或下划线，最多 64 字符。`driver: profile` 取机型的 `temperature_provider` 驱动 ID。也可显式填插件 ID，适用于只有手部或多个相同驱动的场景。`driver_config` 相对服务文件解析，省略时查同目录 `temperature-<driver>.yaml`，没有则传空路径。双语 `label` 同时提供 `zh-CN` 和 `en`，省略使用来源 ID。
4. 先配置 `observe_only: true` 核实单位、标签、测点组和刷新时间。确认设备规范后删掉这个键，改成 `thresholds`。每个组使用独立的 `warn_above_c` 和较低的 `clear_below_c`。多探头取最高温，严格高于上限触发，严格低于下限解除。未命中的组尝试 `default`，仍无阈值则拒绝该帧。见[机身和手部示例](../../../../src/hardware/examples/demo_bot/temperature-demo_bot.yaml)。示例阈值只用于内存设备。

## 服务参数

| 键 | 设置方法 |
| --- | --- |
| `check_hz` | 每秒检查 1–100 次，默认 10 |
| `state_timeout_s` | 默认 1 秒，可被各来源同名键覆盖。应覆盖设备更新周期和抖动，至少一个检查周期 |
| `startup_timeout_s`、来源的 `required` | 默认 60 秒、必需。可选设备未上线时不报启动故障，曾经在线后失联仍会报告 |
| `alarm.enabled`、`alarm.voice`、`alarm.repeat_s` | 默认开启判定和语音，每 10 秒重复。只观察的来源不播报。关掉语音仍能查告警。语言和队列见[语音](voice.md) |
| `logging.enabled`、`logging.frequency_hz` | 默认每秒一份样本，实际不超过检查频率。关闭样本日志仍记录状态变化。日志位于 `data/temperature/<robot>/` |

## 驱动参数

- [unitree_hg](../../../../src/hardware/unitree/services/temperature/temperature-unitree_hg.yaml.example) 的 `interface: runtime` 复用工作站网卡，也可填网卡名。`domain_id` 是设备原生 DDS 域，默认 0，`topic` 默认 `rt/lowstate`。按机型 `motor_ids` 映射受控电机，两路探头属于 `joint_motor`。G1 的[阈值示例](../../../../configs/robots/g1/services/temperature.yaml.example)仅用于该机型。
- [hand_telemetry](../../../../src/hardware/temperature/drivers/hand_telemetry/) 每只手一个来源。将下例放入已有的 `sources` 下。另一侧使用不同的 ID 和 `temperature-hand-right.yaml`。按[手桥配置](hand.md)设置 `name`、含命名空间的绝对 `topic_prefix`，可用 `hand_id` 和 `side` 收紧匹配。`status_timeout_s` 默认 3 秒，覆盖状态发布间隔。手桥应在同一主机发布，保持 ROS 域和网卡一致。

```yaml
  left_hand:
    driver: hand_telemetry
    driver_config: temperature-hand-left.yaml
    label: {zh-CN: 左手, en: left hand}
    required: false
    observe_only: true
```

手桥在 `capabilities.supported_feedback` 中声明 `temperature`，`status` 在线，`telemetry` 携带同一流 ID、递增序号、等长的 `temperature_sensors` 和 `temperature_c`。测点属于 `hand` 组。没有温度通道时为 `unsupported`，例如当前 Revo2 SDK。无需额外打开串口。

## 检查与切换

```bash
source .env
robot="${SIM2REAL_ROBOT:?请先配置机型}"
python3 scripts/robot.py describe "$robot" --field temperature_provider
scripts/services/temperature.sh --list-drivers
scripts/services/temperature.sh --check
```

检查只加载插件和校验参数。仿真预设禁用真机服务。检查通过后按[服务流程](services.md)安装并重启 `sim2real-temperature.service`。连续两次运行 `python3 scripts/robot.py temperature "$robot"`，核对各来源 `state`、`sequence`、`components`、`alarms_enabled`。出现 `unavailable` 先查数据时间和身份，`failed` 查驱动安装或连接，`expired` 表示取值时已超时。进程正常不代表每一路均在线。变更告警规则后运行 `ctest --test-dir build/robot_temperature --output-on-failure`，使用隔离语音套接字验证迟滞和断流恢复。
