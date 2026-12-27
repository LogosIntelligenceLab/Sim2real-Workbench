# 仿真

## 选择模型

- 按[机型描述](../../../../src/core/description/README.md#仅接入机型或仿真)注册并安装 MJCF 及引用资源。用 `python3 scripts/robot.py describe "$robot" --hand "$hand"` 核对实际装配、关节顺序和解析后的模型路径。
- [仿真入口](../../../../src/simulation/simulator/src/node.cpp)的 `--scene empty` 使用 `simulation_model`，`scene_001` 读取装配的 `scene_model`。检查浮动根、支撑点、初始姿态、受控 hinge 和同名执行器。带手时按[整装约定](../../../../src/hardware/hand/README.md#注册到机器人)核对各侧直连 position 执行器、传动比和行程。
- MJCF 相机名用合法 ROS 标识符。订阅 `/sim/camera/<名称>/image_raw` 或其 `/compressed` 子话题验证画面。渲染按订阅触发。没有相机时检查所选采集和推理配置是否依赖图像。

## 实例与传输

预设使用 `SIM2REAL_SIM_DOMAIN_ID` 和回环网络。自定义实例按[网络配置](runtime.md)隔离域、Viewer 及状态、命令和控制端口。核对 [WBC](wbc.md) 的仿真端点和 [Reference](reference.md) 的输出命名空间。

```bash
.venv/bin/python scripts/runtime.py --config "$instance_yaml" --dry-run simulator
scripts/services/workbench.sh --preflight --json --target simulator --robot "$robot" --hand "$hand"
```

## 验收

内置预览可单独用 `scripts/services/workbench.sh --preset preview --preflight --json`。预检不执行物理步进。仅需验证注册资产时，可用下列命令在内存中步进空场景，无需启动 ROS 或控制器。

```bash
python3 scripts/robot.py describe "$robot" --hand "$hand" --field simulation_model | \
  .venv/bin/python -c 'import sys,mujoco as mj,numpy as np
m = mj.MjModel.from_xml_path(sys.stdin.read().strip())
d = mj.MjData(m)
mj.mj_step(m, d, nstep=10)
assert d.time > 0 and np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()'
```

新模型参考[身体测试](../../../../src/simulation/simulator/test/external_robot_test.py)和[手部测试](../../../../src/simulation/simulator/test/hand_layout_test.py)，在隔离仿真检查状态顺序、步进、复位和接管。闭环验收记录初始条件、支撑和辅助状态。
