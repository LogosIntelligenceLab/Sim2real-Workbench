# Planner 后端

[Reference](../reference/README.md) 在进程中加载已安装的 `robot_planner` 库，统一处理历史、切换和发布。
G1 默认使用 [MotionPlanner](#motionplanner)。不需要权重的回放预设仅用于仿真。只检查本地规划器时，在仓库根目录执行以下命令。

```bash
./install.sh planner
source .env
ros2 run robot_planner planner_check src/motion/planner/examples/g1/replay.yaml
```

`planner_check [config.yaml]` 加载配置、检查资产并重置规划器，无 ROS 发布者。
上例使用随包的 G1 合成站姿。C++ 调用方可以通过 `find_package(robot_planner REQUIRED)`
链接 `robot_planner::planner_core`，使用 [Planner](include/planner/planner.hpp) 的接口。
需要实际发布动作时安装 `./install.sh reference`，重新加载环境后执行下面的命令。

## 文件回放

```bash
scripts/reference.sh --body-only --initial-mode planner --planner-only \
  --planner-config "$PWD/src/motion/planner/examples/g1/replay.yaml" \
  --target simulator --output-namespace /preview --no-viewer --no-voice-prompts
```

[示例配置](examples/g1/replay.yaml) 使用固定命令和两帧合成站姿，
回放结束后保持最后有效参考。独立运行时不加载人体管线。
若要回放自己的 50 Hz 轨迹，可复制配置到 `configs/local/g1/` 并指定 `artifact`，
相对路径从该配置所在目录解析。传入 `--planner-config configs/local/g1/my_replay.yaml`。
[轨迹读取器](include/planner/replay_reader.hpp) 要求第一行是 `g1_reference_replay_v1 50 N`，
N 为 2 至 1000000 的帧数。下一行是 G1 的 29 个关节名，顺序见[站姿示例](examples/g1/standing.txt)。
每帧按示例顺序提供关节角、根位置与 WXYZ 四元数。轨迹通过 Planner 进入统一的参考历史和切换流程。

其他机型使用 `reference_replay_v1`，在配置中显式填写 `robot`。轨迹头格式为
`reference_replay_v1 <机型 ID> 50 <帧数>`。第二行按注册顺序写出所有关节名，
每帧先写与关节名等长的弧度值，再写根位置（米）与 WXYZ 四元数。两个格式均限仿真。
读取器检查机型 ID、所有关节名和样本。测试覆盖[独立的 130 关节机型](test/replay_validation.py)。

## 扩展 Planner

在独立 ROS 2 包里声明 `robot_planner` 依赖，使用 [Planner](include/planner/planner.hpp)
实现自己的算法。类的构造函数接收 `const planner::Config&`，核对 `robot` 和 `joint_names`，
需要权重时从 `artifact` 读取。不要保存配置引用。实现文件包含 `<planner/backend.hpp>`，
类定义后在全局作用域调用 `ROBOT_PLANNER_REGISTER_BACKEND("lab_motion", LabMotion)`。
在 `ament_package()` 前注册共享库。

```cmake
find_package(robot_planner REQUIRED)
add_library(lab_motion MODULE lab_motion.cpp)
robot_planner_register_backend(lab_motion lab_motion)
```

通过 [机型包](../../core/description/README.md) 的 `planner_config` 选择规划配置。
例如以下配置对应已注册的 `lab_robot`。`artifact` 可省略，提供相对路径时按 YAML 所在目录解析。

```yaml
schema_version: 1
robot: lab_robot
backend: lab_motion
rate_hz: 50
transport: legacy_stream
command_source: fixed
allowed_targets: [simulator]
```

加载插件工作区的 `install/local_setup.bash` 后执行 `ros2 run robot_planner planner_check <配置文件>`。
[加载器](../../core/common/include/common/backend.hpp) 从 `robot_planner_backends` 读取后端 ID，
再检查 ABI、工厂入口和 ID。仅加载可信安装前缀。插件与宿主使用相同版本的 C++ 接口及工具链。
每次加载会创建独立实例。将状态保存在对象中，不要使用可变全局变量。更换包后重启对应进程。

`step(advance=false)` 应返回合法初始姿态，`reset()` 清除内部状态。
需要上下文的后端用 `history_frames()` 声明长度并通过 `predict()` 读取。
生成每帧时按 `config.joint_names.size()` 调用 `frame.q.resize(...)`，使用机型的关节顺序、
弧度、米及根姿态 WXYZ 四元数。单帧后端可用 `align_on_entry: true` 在切换时对齐原参考的 XY 与航向。
声明 `trajectory() == true` 的后端必须返回大于零的 `history_frames()`。
[轨迹播放](../reference/src/core/planner_playback.cpp) 默认按 30 Hz 采样上下文，
可在 Planner YAML 里用 `trajectory_hz` 指定模型频率。Reference 仍按 50 Hz 发布。
声明 `fixed_prefix() == true` 的后端使用[固定前缀播放](../reference/src/core/rtc_planner_playback.cpp)，
每次预测返回 10 帧、间隔 20 ms。收到 5 帧前缀时，逐帧原样复制位置、四元数和关节角，
只更新相对新起点的 `offset_ns`，避免重复归一化影响已提交的姿态。

配置使用 `schema_version: 1`、`rate_hz: 50`、`transport: legacy_stream`。
`command_source` 可选 `fixed` 或 `pico`。`allowed_targets` 默认仅允许 `simulator`。
`allow_hybrid` 默认关闭，启用条件见[混合模式](../reference/README.md#retargetplanner-参考姿态融合)。

## MotionPlanner

[G1 配置](../../../configs/robots/g1/planner/motionplanner.yaml) 直接指向
`checkpoints/planner/motionplanner/planner.onnx`。该目录只需要一个独立的 ONNX 文件。
构建前从 [MotionPlanner-G1-v1.0](https://huggingface.co/SuLvXiangXin/MotionPlanner-G1-v1.0) 下载 `planner.onnx` 到上述目录，运行 `./install.sh planner --with-onnx --tests` 或 `./install.sh reference --with-onnx --tests`。构建时检测到模型和推理库后注册 `g1_motionplanner`。需要 TensorRT 加速时，在目标机上用装有 ONNX 的 Python 环境执行 `python3 src/motion/planner/tools/build_engine.py`，然后重新构建 Planner 插件。
`out/planner-cache/` 下以 ONNX 摘要命名的 `.engine` 和 `.json` 必须配套。运行时核对模型、引擎摘要、TensorRT 版本和设备标识，未通过时使用 ONNX Runtime。
每次更换权重后，检查完整推理时间是否满足每 100 ms 更新 5 帧的要求。

模型接收世界坐标下的 15 帧 Motion38、目标、速度指令和 30 帧噪声。
返回的 `next_history` 仅最后 5 帧为新动作，`prediction_frames` 和 `execution_steps`
均为 5。每 20 ms 发布一帧。连续规划使用原始历史及 `next_goal`，关节限幅仅作用于发布队列。
从 Retarget 进入 Planner 或 Hybrid 时，以模型初始站姿构建 15 帧历史，水平位置与航向对齐到切换前的参考。
两种规划模式互切时保留模型状态和预测队列。丢弃超时预测后，从独立的规划历史重建状态，过渡和上身融合不参与推理。

```bash
source .env
ros2 run robot_planner planner_check configs/robots/g1/planner/motionplanner.yaml
build/robot_planner/motionplanner_test checkpoints/planner/motionplanner/planner.onnx
```

## MotionPlanner 的 15 帧输入与 30 帧输出变体

使用这一独立的 TensorRT 部署包时，在机型的 `planner/` 下新建 `motionplanner_15x30.yaml` 并将 `prediction_frames` 改为 30，`artifact` 指向下列目录的
`manifest.yaml`，`backend` 设为 `g1_motionplanner_15x30_v1`。需要 TensorRT、CUDA 和与本机兼容的
`checkpoints/planner/motionplanner/15x30/`。恢复该目录时从同一份部署包取出
`manifest.yaml`、校验表列出的 JSON、引擎和测试用的 `cases.npz`，再构建 Planner 与 Reference。
引擎依赖硬件和 TensorRT 版本。换设备需按清单中的构建参数从配套 ONNX 重新生成，并重新做数值验证。

插件核对 G1 关节顺序、Motion38 表示、归一化参数、参考风格与文件校验值。
默认风格为 `Neutral_FW`。50 Hz 下使用最近 15 个姿态预测 30 帧，每轮执行 5 帧。
Reference 按 `execution_steps` 和 `prediction_frames` 管理队列，把已排定的未来姿态投影到私有历史。
暂停、切换或人体持续中断时丢弃旧预测。启动前可在工作区根目录验证安装和数值。

```bash
source .env
ros2 run robot_planner planner_check configs/robots/g1/planner/motionplanner_15x30.yaml
.venv/bin/python src/motion/planner/test/motionplanner_contract.py build/robot_planner/motionplanner_probe \
  checkpoints/planner/motionplanner/15x30 --iterations 30 --out out/motionplanner-contract.json
```
