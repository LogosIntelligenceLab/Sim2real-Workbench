# Planner

## 选择已有后端

G1 的 [MotionPlanner](../../../../src/motion/planner/README.md#motionplanner) 使用 `g1_motionplanner`。构建前将 [MotionPlanner-G1-v1.0](https://huggingface.co/SuLvXiangXin/MotionPlanner-G1-v1.0) 的已授权权重放到 `checkpoints/planner/motionplanner/planner.onnx`，启用 ONNX 重新构建。用 `ros2 run robot_planner planner_check configs/robots/g1/planner/motionplanner.yaml` 验证。新增权重时使用发布名称和稳定的接口 ID，训练任务、实验批次及内部路径仅保存在本机来源记录中。

1. 执行 `scripts/reference.sh --describe` 查看 `planner`。对照[配置目录](../../../../configs/robots/g1/planner/)和[机型示例](../../../../src/hardware/examples/demo_bot/planner.yaml)，填写 `schema_version: 1`、`robot`、`backend`、`rate_hz`、`transport`、`command_source` 和 `allowed_targets`。按需设置固定指令或摇杆范围、死区与航向保持。`artifact` 相对 YAML 解析。
2. [文件回放](../../../../src/motion/planner/README.md#文件回放)限仿真。核对轨迹头、注册顺序、采样率、弧度、米和根姿态 WXYZ。独立回放的 `planner_only` 要求无手本体，跳过人体管线。模型规划另查权重、预测频率、历史窗口和执行步数。
3. 检查所选 [WBC](wbc.md) 的 `planner_backends`。需要 [Hybrid](reference.md) 时另查联合求解权限与实际能力，避免把仅仿真配置用到真机。

不带路径执行 `ros2 run robot_planner planner_check` 时先查 `SIM2REAL_PLANNER_CONFIG`，再查机型的 `planner_config`，最后尝试安装目录的 `examples/<robot>/replay.yaml`。新配置显式填 `robot`。普通回放使用 `reference_replay_v1`，文件头列出机型和关节顺序。已发布的专用模型由[后端表](../../../../src/motion/planner/src/backends/registry.hpp)约束可用机型。

## 新增规划器

按[独立包示例](../../../../src/motion/planner/README.md#扩展-planner)实现 [Planner](../../../../src/motion/planner/include/planner/planner.hpp)，用 `ROBOT_PLANNER_REGISTER_BACKEND` 和 `robot_planner_register_backend` 注册同一 ID。通过机型 `planner_config`、Reference YAML 或显式文件选择。

- `reset()` 清理实例状态，`step(advance=false)` 返回合法初姿。按注册关节数分配输出，避免全局共享历史。
- 轨迹模型声明 `history_frames()` 并用 `predict()` 读取上下文。区分 `trajectory_hz` 和最终发布频率。固定前缀模型核对已提交帧保持不变。历史只记录实际发布帧。

## 验收

`ros2 run robot_planner planner_check "$planner"` 检查本地资产和重置。给 [Reference 检查命令](reference.md)追加 `--planner-config "$planner"`，使用实际模式。隔离仿真验证首尾保持、切入对齐、暂停、延迟结果及指令中断。核对错误目标与错序关节会被拒绝。
