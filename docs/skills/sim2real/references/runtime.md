# 实例、网络与端口

## 选择修改范围

- 工作站在 `configs/local/runtime.env` 指定机型和 overlay。网卡、域和设备放在 `configs/local/<robot>/runtime.env`。机器人的实例入口为 `configs/robots/<robot>/robot.yaml`。复制 [G1 示例](../../../../configs/robots/g1/robot.yaml) 到其他位置时，重新计算相对模块路径。以[组合脚本](../../../../scripts/runtime.py)为准。
- `schema_version` 为 1。设置唯一的 `instance`、已注册 `robot` 和 `ros_domain_id`（整数 0–232）。`hand_id` 可选，无手明确填 `none`。按需覆盖机型提供的 `reference_config`、`retarget_config`、`planner_config`、`vla_config`、`wbc_config`。检查文件存在且机型匹配。
- `ports` 完整保留 Workbench、Reference、SMPL、仿真和相机 Viewer，以及仿真状态、命令、控制的八个键。端口在 1024–65535 内互异，用 `ss -lntu` 排查跨实例冲突。不同实例隔离 ROS 域和 `sim2real/instances/<实例>/` 状态。

## 选择网络

1. 用 `ip -br link` 和 `ip -br addr` 核实网卡。按[加载逻辑](../../../../scripts/load_runtime_env.sh)检查显式环境与本机默认值。稳定绑定用 `SIM2REAL_ROBOT_INTERFACE_MAC`，匹配必须唯一。实例 `robot_interface` 可覆盖默认选择。核对 `SIM2REAL_INSTALL_ROOT` 和机型覆盖包。
2. [Cyclone DDS](../../../../scripts/ros_dds_env.sh) 默认仅用组播发现，业务走单播。相机、XR、订阅者和录制器对齐实际 ROS 域与网卡。独立进程不会继承另一实例的环境。仿真预设使用回环和 `SIM2REAL_SIM_DOMAIN_ID`，另查厂商 DDS 域。
3. 硬件组播按[录制话题](../../../../configs/README.md#ros-网络)设置 `hardware_multicast`。多发布者许可单独配置。排查时查进程实际的 `CYCLONEDDS_URI` 和 `ROS_LOCALHOST_ONLY`。

## 验证组合

```bash
.venv/bin/python scripts/runtime.py --config "$instance_yaml" --dry-run workbench
.venv/bin/python scripts/runtime.py --config "$instance_yaml" --dry-run "$module"
```

`module` 选已声明能力的 `reference`、`wbc` 或 `simulator`。核对输出命令、域和端口，独立 Reference 默认目标为真机。再按对应模块做离线检查。上线后检查实际话题、发布者与频率，核对[工作台](workbench.md)已保存的选择。
