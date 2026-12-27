# Common

`robot_common` 是一个 ament 包，共享头文件位于 `include/common/`，C++ 命名空间为
`robot::common`。消费者 `find_package(robot_common REQUIRED)` 后按需链接：

| CMake target | 职责 | 使用者 |
| --- | --- | --- |
| `robot_common::core` | YAML 配置、状态、来源序号与时间戳校验、文件 SHA256、可选语音客户端 | Planner、WBC、Recorder（文件校验） |
| `robot_common::inference` | 原生 ONNX 会话、张量校验与执行 | MotionPlanner、WBC |
| `robot_common::onnxruntime` | 已安装的 ONNX Runtime 原生头文件与共享库 | 需要原生 ONNX Runtime 接口的模块 |
| `robot_common::viewer` | 非阻塞显示 IPC、渲染子进程启动与退出 | Retarget、Planner、Simulator |

从工作区运行 `./install.sh minimal` 只安装本包的 `core`、共享配置头和基础 Python 工具。
`preview` 加入 `viewer`，`simulation` 与 `full` 同时加入 `inference`。
直接构建时可分别设置 `-DSIM2REAL_WITH_ONNX=OFF`、`-DSIM2REAL_WITH_VIEWER=OFF`。
关闭 Viewer 前还应导出 `SIM2REAL_WITH_VIEWER=0`，避免包清单引入 ZeroMQ。
外部包按需链接目标，构建组合详见[开发约定](../../../docs/development.md#按需安装)。

ONNX Runtime 固定为 1.23.2。Linux x86_64 和 aarch64 都从构建时的 Python 3.10 环境定位锁定的 wheel。两种架构都校验原生库的 SHA256，随本包安装并供 Planner 复用。
模型观测、历史、动作解码和参考时钟由策略或参考生产者负责。
`OnnxModel` 默认仅接受固定形状；可通过五参数构造器显式启用 `dynamic_batch_one`，
将二维输入／输出的符号 batch 轴绑定为 1。其他动态轴仍被拒绝，张量名称、类型、
数量与固定宽度仍严格校验；四参数构造器保留原有行为和链接接口。
消息定义、机器人资产和Unitree 平台接口包 `robot_unitree` 保持独立。

## 可选语音服务

[Voice](include/common/voice.hpp) 只向本机发送事件。为每个模块构造一次
`robot::common::Voice voice(robot_id)`，调用 `voice.notify("record.saved")`。
驱动发现、排队、翻译和故障恢复由[统一语音服务](../../hardware/voice/README.md)负责。
服务离线不影响控制、重定向和录制。

## Python utilities

`robot_common.ros` 提供通用消息边界校验、状态快照与转换；`robot_common.rotations`
提供纯 NumPy 旋转计算。它们不初始化 ROS，不依赖策略、机器人 SDK 或 Recorder。
Python 包由 ament 环境暴露；历史 WBC Python 路径保留转发导入，避免维护两份实现。

## Viewer

Python 包 `robot_common.viewer` 安装在 `share/robot_common/python/`，由 C++ 节点启动。
Reference Motion 与 Simulator 共用 MuJoCo/Viser 渲染器和子进程管理；Python 只显示
快照和传递界面事件，不承担规划、IK、物理步进、ROS 发布或电机控制。
Simulator 保留其物理控制事件适配，Reset 和弹力绳仍交回 C++。
弹力绳控件随 C++ 物理状态同步，HTTP 控制入口改变辅助状态时，Viewer 显示实际值。

Retarget 和 Planner 默认在端口 8081 启动 Reference Motion
（`--viewer-port PORT`、`--no-viewer`）。Workbench 通过 `/viewers/reference/`
代理所选来源，统一显示为 **Reference Motion**。Retarget 保留人体叠加与校准操作；
Planner 显示生成的身体参考，Reset 返回种子状态。Retarget 传模型 qpos；Planner
传具名关节与根位置／姿态，由显示层映射到安装的 G1 模型。

Workbench 的可选 **PICO SMPL** 由 `robot_human_input/smpl_viewer` 只读订阅原始
PICO，复用原生 SMPL 转换器，再经同一 IPC 交给 `robot_common.viewer.smpl`
显示完整 SMPL-H 人体网格。C++ 发送 52 个骨骼变换，浏览器执行蒙皮，
不逐帧传输顶点。网格资产准备见 [人体预览](../../motion/human_input/README.md#人体预览)。
该显示器无需 MJCF，默认端口 8083；不参与一键启动，
也不发布参考或控制话题。操作见 [Workbench](../../workbench/README.md#选择预览画面)。

Reference 的 VLA 模式在同一个 Viewer 增加文本、暂停／恢复及推理状态面板。
界面事件通过现有本地 IPC 返回 C++ Reference，按 ROS 控制命令的同一入口处理；
公共 Viewer 不连接模型服务。独立预览入口见 [Reference](../../motion/reference/README.md#原生-g1-vla-远程推理)。

## 验证

```bash
source .env
colcon build --base-paths src --packages-up-to robot_reference robot_simulator
colcon test --base-paths src --packages-select robot_common robot_reference robot_simulator robot_wbc
colcon test-result --verbose
```

Common 测试覆盖流／配置／文件校验、显示 IPC、具名关节映射、客户端连接与相机跟踪。
Planner 的 `planner_standalone` 覆盖无 WBC／Simulator 时的真实 VR 参考生成与预览。
完整仿真链路入口见 [开发约定](../../../docs/development.md) 与
[Planner 测试](../../motion/planner/README.md)。
