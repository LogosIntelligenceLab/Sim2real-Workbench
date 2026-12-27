# 机器人与装配

`require_wbc` 声明整机流程是否依赖控制器。`require_velocity` 单独声明控制器是否必须提供速度状态，省略时为假。启用前先按 [WBC](wbc.md) 注册匹配的速度策略。即使机身关节数相同，固定布局的策略也要核对机型和顺序。

先加载目标安装环境，执行 `python3 scripts/robot.py list` 和 `python3 scripts/robot.py describe "$robot" --hand "$hand"`。查 `hand_options`、资产、驱动和模块路径。无手用 `none`，省略会使用机型默认。仅组合已有设备时直接看[装配](hand.md)和[实例](runtime.md)。

## 注册新机型

1. 内置机型看 [profiles](../../../../src/core/description/profiles/)。独立机型从[最小包](../../../../src/core/description/README.md#仅接入机型或仿真)起步，在 `ament_package()` 前调用 `robot_description_register_body(lab_robot robot.json)`。包名、机型和驱动可不同。
2. 在 `robot.json` 写入 `schema_version: 1`、`robot`、`vendor`、独立 `asset`、有序 `joints` 和 `root_body`。注册 ID 必须匹配 `robot`。关节顺序定义状态、参考和动作布局，改变布局时更新资产标识。按[字段约束](../../../../src/core/description/README.md#字段和限制)补齐实际能力。
3. 添加模型或模块配置时，同时安装到提供方的 `share/<包名>/`，描述内路径相对此目录。独立包在加载宿主环境后构建，加载新安装的 `local_setup.bash`，服务环境同步设置 `SIM2REAL_ROBOT_OVERLAY`。重跑查询，确认解析到预期前缀。列表缺项时直接 `describe` 查看重名、非法字段和资源错误。

## 按需接入和验收

- [仿真](simulator.md)先核对根关节、身体布局和模型。手部通过单独的装配注册。参考求解需要关节限位，按能力提供 `reference_config`、`retarget_config`、`planner_config`、`vla_config`。
- 真机按 [RobotIO](../../../../src/control/wbc/README.md#增加-robotio-驱动)实现并注册 `driver`，核对电机 ID、方向、偏置、传动比和限位。厂商通信留在对应包。按[控制说明](wbc.md)选择匹配的 `wbc_config`，缺失时保留可用的独立模块。
- [语音](voice.md)与[温度](temperature.md)按需声明提供方。原始状态、动作和参考符合通用消息契约时再按[录制](recorder.md)和[导出](export.md)验证数据能力。
- 按[独立示例](../../../../src/core/description/README.md#先运行独立示例)先在隔离环境验证注册、内存设备和故意错序的输入，再对目标机型运行 [Workbench 预检](workbench.md)，检查有手和无手的实际可用组合。
