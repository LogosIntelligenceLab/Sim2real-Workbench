# WBC 全身控制

先运行 `python3 scripts/robot.py describe "$robot" --hand "$hand"` 核对 `require_velocity`。为真时需要配置速度策略和对应状态。内置 G1 速度策略限制在自己的机型。新机型应按[策略接入](policy.md)提供兼容后端与权重。更换 RobotIO 只改变硬件接口。

安装 G1 时先查[模型与权重](../../../checkpoints.zh-CN.md)。分别检查 Velocity 和选中的跟踪策略。用[导入器](../../../../src/control/wbc/scripts/README.md#g1-速度控制)校验 [Velocity-G1-v1.0](https://huggingface.co/SuLvXiangXin/Velocity-G1-v1.0) 或原部署包，两个文件必须来自同一版本。找不到配套授权包时，说明缺少的文件，继续完成无需权重的预览和独立检查。不要用同名文件替代，也不要把可见的配置当成已安装的模型。

## 选择与配置

按显式路径、机型 `wbc_config`、[实例入口](../../../../configs/robots/g1/robot.yaml)的 `wbc_config` 定位。先用 `scripts/simulator_wbc.sh --describe` 查已安装后端和支持机型。替换权重时读[策略部署](policy.md)。

1. 从[现有 YAML](../../../../configs/robots/g1/wbc/)或[独立机型示例](../../../../src/hardware/examples/demo_bot/wbc.yaml)创建独立文件。核对 `robot`、控制频率、实际 RobotIO、状态和控制器话题、超时及姿态保护。仿真入口用 ZMQ，真机入口用 inline。
2. 在 `policies` 为每个实例选择 `backend`、`role`（`velocity` 或 `tracking`）和 `policy_config`。在线跟踪使用 `motion_backend: ros`。`flow.reference_policy` 指定跟踪实例，`flow.states.<状态>.policy` 绑定状态。逐项检查初态、进入、退出、暂停和保护路径。
3. 查看带配置的 `reference_kind` 与 `planner_backends`。空列表不接 Planner，`["*"]` 接受所有规划器，其余逐项匹配。另查所选装配的[手部绑定](hand.md)。

使用 `backend: sparse` 时核对五点 `sparse_command`、四点 `feedback` 和 `relocate` 坐标约定。只接收关节参考。Hybrid 仍需选择提供 G1 关节参考的 Retarget 和显式允许 Hybrid 的 Planner。

G1 的 [Humaniom-WBC v1.0](../../../../src/control/wbc/scripts/README.md#humaniom-wbc) 可运行 `.venv/bin/python src/control/wbc/scripts/import/public_models.py humaniom` 下载并校验公开权重，自动生成运动学文件与 `deploy.yaml`。离线环境用同一版本的两个原始文件按模块说明导入。预检时还需单独提供 Velocity。更换已选策略后，已启动的 WBC 仍使用原权重。

## 扩展

- 新策略按[独立插件](../../../../src/control/wbc/examples/demo_tracker/README.md)注册 `robot_wbc_policy`。包名作为后端 ID。内置策略按[工厂和注册表](../../../../src/control/wbc/README.md#增加策略实现)声明模型、观测和参考缓存，设备通信、切换与保护由宿主统一处理。
- 新设备按 [RobotIO](../../../../src/control/wbc/README.md#增加-robotio-驱动)实现 `RobotDriver`，注册 `robot_wbc_register_driver` 并绑定机型 `driver`。用内存设备验证读取、命令、接管失败和退出。真机能力按[外部策略约定](../../../../src/control/wbc/README.md#外部策略接入真机)单独核对。

## 离线验收

```bash
scripts/simulator_wbc.sh --robot "$robot" --hand "$hand" --config "$wbc" --describe
scripts/simulator_wbc.sh --robot "$robot" --hand "$hand" --config "$wbc" --check --json
```

真机配置的离线检查换用 `scripts/wbc.sh` 并保留 `--check --json`。`--describe` 只查声明，`--check` 校验资源并执行离线推理。核对退出码、`schema_version`、`ready`、`realtime` 和 `issues`。`--check-live` 另查现场条件。`--run` 会接管并发送低层命令，按[运行约定](../../../operations.md)单独处理。

换机后，在实际运行 Workbench 的账号下用同一份配置执行 `--check-live --json`。启用实时调度时确认 `realtime` 为 `available`。新机可由管理员[部署受限助手](../../../operations.md#新机配置受限调度助手)。若已有按角色授权的调度助手，按[调度协议](../../../operations.md#真机实时调度预检)核验后，在 `configs/local/<robot>/runtime.env` 设置 `SIM2REAL_WBC_REALTIME_HELPER` 的绝对路径，再重复检查。普通配置检查通过仍需验证实时权限。
