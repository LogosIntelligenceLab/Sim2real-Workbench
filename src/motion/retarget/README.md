# Retarget

`robot_retarget` 可以独立安装，或者由统一发布器加载。人体管线把 PICO 全局姿态转换为已对齐的右手 Z-up
米制输入，经 `Retargeter` 输出所选机器人的根位姿和有序身体关节。`pipeline.cpp` 管理人体输入、
校准、手部和后台求解。统一发布、历史与模式切换归 [Reference](../reference/README.md)。
内置和外部算法共用[后端工厂](src/factory.cpp)。

PICO 接收使用独立回调线程和有界队列，`PicoBuffer` 在求解线程选择最新有效帧或按设备时间重采样，
欠载期间不重复求解旧姿态。缓冲、断流保持及人工恢复的配置和状态见
[Reference 输入缓冲](../reference/README.md#pico-输入缓冲与断流保持)。独立 `retarget_node`
默认插值 40 ms，支持 `--pico-buffer-ms 150`，设为 `0` 可关闭缓冲作对照。

在仓库根目录安装和检查 GMR 时，无需推理模型或真机 SDK。

```bash
./install.sh retarget
source .env
ros2 run robot_retarget retarget_node --check
```

`--check` 核对输入源和关节顺序，加载配置与求解器后退出。指定 `--hand ID` 时，
预检还会加载所选手部映射。独立节点通过 `--robot ID` 选择已注册机型，默认 G1 本体。
`--hand none` 与 `--body-only` 都选择本体。旧参数 `--retarget-hands` 使用机型的默认手部，G1 为 Revo2。
指定 `--config FILE` 时会核对描述中的机型和有序关节名。外部包可用 `retarget_config` 提供
[自己的 GMR 映射](../../hardware/examples/demo_bot/retarget.json)，模型文件路径相对于映射文件解析。
随附的配置安装在 `share/robot_retarget/configs/robots/g1/retarget`。
独立发布者不能与同域同话题的 `reference_node` 同时运行。
统一切换和仿真文件输入使用 `./install.sh reference`。
C++ 调用方可用 `find_package(robot_retarget REQUIRED)`，按需链接
`robot_retarget::retarget_core` 或 `robot_retarget::retarget_pipeline`。

## 更换手部

手指映射由 `robot_hand_mapping` 提供。Retarget 在进程内加载插件，处理扳机死区、限速和关节校验。使用 [demo_bot 装配](../../hardware/examples/demo_bot/two_axis.json)
和 [grip.json](../../hardware/examples/demo_bot/grip.json) 时，以下命令检查一个只有左手、含两个关节的例子。
可把身体配置切换到 `pitch.json`，沿用同一手部映射。

```bash
ros2 run robot_retarget retarget_node --robot demo_bot --hand two_axis --check
ros2 run robot_reference reference_node --robot demo_bot --hand two_axis --check
```

在装配描述中用 `hand_mapping` 指向提供者包 share 目录下的映射文件。也可在 Retarget
配置中直接写入 `hand_mapping` 对象覆盖装配默认值。以下为按 PICO 扳机线性插值的完整映射。

```json
{
  "schema_version": 1,
  "hand_id": "two_axis",
  "backend": "trigger",
  "left": {"joints": ["bend", "spread"], "open": [0, 0], "closed": [1, -0.4]}
}
```

只写装配存在的 `left` 或 `right`，各侧关节数可以不同。每侧 `joints` 必须与装配的名称和顺序完全相同。
`open` 和 `closed` 是按此顺序给出的弧度值，分别对应过滤后扳机开度的两个端点。该映射无需手部 IK 模型。
G1 的 Revo2 装配共用 [revo2_ik 标定](../../core/description/profiles/mappings/revo2_ik.json)。
选中装配时加载独立手部模型及映射。显式提供的 `hands` 标定优先。无整装预览模型时使用 `--no-viewer`。
通用入口校验装配、侧别、关节顺序和范围。[Revo2 求解器](../hand_mapping/src/revo2/mapper.cpp)
通过与第三方手相同的 `robot_hand_mapping` 接口注册为 `revo2_ik`，在插件内部检查配对与标定。
映射参数可读取解析后的 `hand_model` 和 `hands`。

### 接入自定义手部映射

在外部包中实现 [HandMapper](../hand_mapping/include/hand_mapping/mapper.hpp)，在全局作用域调用
`ROBOT_HAND_MAPPING_REGISTER_MAPPER("custom_grip", CustomGrip)`，然后在 `ament_package()` 前注册模块。

```cmake
find_package(robot_hand_mapping REQUIRED)
add_library(custom_grip MODULE custom_grip.cpp)
robot_hand_mapping_register_mapper(custom_grip custom_grip)
```

将映射中的 `backend` 改为 `custom_grip`。构造函数接收 `const hand_mapping::HandMapperConfig&`，
在此检查机型、手部、输入源和参数。预检也会调用构造函数，勿在其中启动设备。
`reset()` 清除历史。每个有效输入侧调用一次 `map()`，左侧编号为 0，右侧为 1。
VR 提供处理后的 `closure`，标准人体输入可提供每侧 15 个手指关节的局部 6D 旋转 `pose`。缺失的手指不生成有效的手部目标。
返回 `HandTarget` 时提供有序弧度角，可选填人体手指姿态。返回 `std::nullopt` 会标记该侧无效。
宿主检查维数、有限性和装配限位，超出容差的结果不能作为有效指令发布。
`reference_node --describe` 的 `hand_mappers` 列出可选实现。

## 身体求解预设

| 预设 | 主要用途 | 额外依赖 |
| --- | --- | --- |
| `gmr.json` | G1 默认 GMR / IK，支持 VR 和仿真人体文件 | 无模型权重 |
| `umr.json` | 中性 SMPL-H 到机器人表面匹配 | 原生 Clarabel 和对应资产 |
| `smr.json` | G1 的 SMR 实验性逐帧重定向 | `robot_smr`、ONNX Runtime 和 SMR 流式资产 |

`gmr` 与 `ik` 使用同一求解器。
GMR / IK可用 `--actual-human-height` 指定身高（米），留空时在启动和重置时采样 0.5 秒估计。
UMR 根据骨架测量腿长，跳过公共身高采样并忽略外部身高值。地面校准独立运行。
安装统一发布器（`./install.sh reference`）后，可在仓库根目录检查 G1 本体仿真。

```bash
scripts/reference.sh --target simulator --body-only --retarget-config configs/robots/g1/retarget/gmr.json --check
```

## SMR

[SMR-G1-v1.0](https://huggingface.co/SuLvXiangXin/SMR-G1-v1.0) 为 G1 提供 50 Hz 重定向。[G1 配置](../../../configs/robots/g1/retarget/smr.json)默认开启双臂碰撞修正，首次有效姿态用于腿长标定。跟踪控制器单独选择。

在仓库根目录下载窗口模型、校验并生成流式模型。转换器需要全新的目标目录。如果 `checkpoints/smr/g1` 已存在，先在其他目录验证，保留原有资产。

```bash
(
  set -e
  repo=https://huggingface.co/SuLvXiangXin/SMR-G1-v1.0
  rev=42881be810803b3af0525b05023681e6ab530316
  src=checkpoints/SMR-G1-v1.0
  mkdir -p "$src"
  for file in window.onnx SHA256SUMS; do
    curl -fLsS --retry 3 "$repo/resolve/$rev/$file" -o "$src/$file"
  done
  (cd "$src" && sha256sum -c SHA256SUMS)
  uv run --no-project --python 3.10 --with onnx==1.19.1 python \
    src/motion/smr/tools/prepare_stream.py "$src/window.onnx" checkpoints/smr/g1
)
```

保留输出目录中的 `window.onnx`、`stream.onnx` 和 `manifest.json`。转换器与插件共用[版本契约](../smr/tools/g1.json)，校验窗口模型与流式模型的 SHA-256 配对。插件还逐项核对输出关节顺序、几何参数和尺度，再映射到机型关节顺序。预检报错时，请按上面的固定版本在新目录重新转换，保留原目录供回退。不要手改清单。公开包无需 `--metadata`。清单中的 `unverified` 表示转换时没有传入训练端对照报告。文件校验只确认下载完整，ONNX 与 PyTorch 的输出可能存在数值差异。

默认安装、`platform`、`simulation` 和 `full` 已包含 [SMR 插件](../smr)。只构建 Reference 时使用 `./install.sh reference --with-onnx`。完成构建后运行仿真预检。

```bash
scripts/reference.sh --target simulator --body-only --retarget-config configs/robots/g1/retarget/smr.json --check
```

若构建时启用了 `--tests`，可在 `source .env` 后运行 `(cd build/robot_smr && ctest -V -R '^smr_stream$')`。确认输出包含 764 帧的误差结果。缺少模型时测试会跳过。

## 接入独立 Retarget 后端

在独立 ROS 2 包里声明 `robot_retarget` 依赖，继承 [Retargeter](include/retarget/retargeter.hpp)。
构造函数接收 `const nlohmann::json&`，按需复制运行参数并校验本地资产。实现文件包含
`<retarget/backend.hpp>`，类定义后在全局作用域调用
`ROBOT_RETARGET_REGISTER_BACKEND("lab_solver", LabSolver)`。
在 `ament_package()` 前添加以下 CMake 配置。

```cmake
find_package(robot_retarget REQUIRED)
add_library(lab_solver MODULE lab_solver.cpp)
robot_retarget_register_backend(lab_solver lab_solver HEIGHT_MODE optional)
```

最小配置示例如下。将它随[机型包](../../core/description/README.md)安装并设置 `retarget_config`，
或通过 `--config` 显式指定。`reference_joint_names` 须逐项匹配机型描述。

```json
{
  "schema": "sim2real_native_retarget_v1",
  "robot": "lab_robot",
  "backend": "lab_solver",
  "reference_joint_names": ["hip_joint", "knee_joint"]
}
```

`HEIGHT_MODE` 由后端声明，`reference_node --describe` 通过 `retarget_height_modes` 提供给工作台。
可选值为 `none`（跳过身高输入和采样）、`optional`（手填或自动估计）、`required`（启动前必须提供身高）。
旧插件或未声明时沿用 `optional`。无需身高时将 `calibrate_height` 实现为空操作。

`compute` 接收按[标准顺序](../human_input/include/human_input/sample.hpp)排列的 24 个人体关节，
位置以米为单位，旋转采用 XYZW。输出 `joint_pos` 使用已注册的关节顺序和弧度，
`qpos` 为根位置 XYZ、单位四元数 WXYZ，再接模型顺序的关节角。`calibrate_height` 处理人体身高，
`seed` 接收求解初始姿态，`metadata` 返回可记录的 JSON 对象。暂停、输入重置与重复帧缓存由基类处理。
算法可以用 `artifact` 引用自己的文件，路径相对于该配置。外部算法无需提供内置 GMR 的 IK 表。
预览模型默认使用机型声明的 `ik_model` 或 `simulation_model`，可通过 `mjcf_path` 指定。

加载外部工作区的 `install/local_setup.bash`，运行
`ros2 run robot_retarget retarget_node --robot lab_robot --check --no-viewer` 进行本地检查。
[加载器](../../core/common/include/common/backend.hpp) 通过 `robot_retarget_backends` 查找插件，
校验 ABI、工厂入口和 ID。只加载可信前缀，宿主与插件应使用相同版本的 C++ 接口及工具链。
每次加载会创建独立实例。将状态保存在对象中，不要使用可变全局变量。更换包后重启对应进程。

## UMR

Reference 启动脚本用 `ROBOT_RETARGET_CHECKPOINT_ROOT` 指定模型根目录，默认是当前工作区的
`checkpoints/`。UMR 优先读取配置中指定的资产清单，其次使用 `ROBOT_RETARGET_UMR_ASSETS`，最后才查找模型根目录。
其他机型使用 UMR 时必须提供匹配的清单，不会自动套用 G1 资产。

原生后端在 [umr_cpp](vendor/umr_cpp/SOURCE.md) 中实现，
`UmrRetargeter` 负责人体输入与输出适配。[上游提交和文件校验值](vendor/umr/SOURCE.json)
用于核验独立的离线工具目录。原生求解器不需要 Python 或 Torch。
`umr.robot_model` 必须匹配生成对应关系时使用的 MJCF 与摘要。随附 G1 配置保留该模型，
在运行时换手或选择无手只影响当前装配。独立训练的对应关系请在配置中指定匹配的 MJCF 路径。
`src/umr_human.*` 负责 UMR 人体预处理。独立 Retarget 和[混合模式](../reference/README.md#retargetplanner-参考姿态融合)
都生成完整机器人参考。混合模式由 Reference 将腰臂和骨盆俯仰与 Planner 的步态融合。

## 构建与资产

在仓库根目录执行。准备依赖和模型不启动设备服务。

```bash
./install.sh reference --with-umr
source .env
```

若仅构建原 IK，可传 `--cmake-args -DROBOT_RETARGET_WITH_UMR=OFF`。之后恢复
UMR 时显式传 `ON`。原生库按主机架构构建，不提交 `.so`，不在运行时编译 Rust。
离线工具的 Torch 必须先于 MuJoCo 导入，避免 aarch64 OpenMP 静态 TLS 冲突。

仅在需要从授权的 SMPL-H 文件重新准备资产时，才需要独立的 UMR 源码和 Python 依赖。
下列命令将上游代码放在工作区外。脚本在导入上游模块之前逐个验证相关文件的 SHA-256。

```bash
git clone https://github.com/hanyang9/UMR.git ../UMR
git -C ../UMR checkout --detach d1cdaedaf67a827198da71c5fa831f48b2e51f91
uv sync --frozen --extra umr-offline
.venv/bin/python src/motion/retarget/tools/prepare_umr_assets.py \
  --umr-source ../UMR \
  --human-model /path/to/SMPLH_NEUTRAL.npz \
  --robot-model src/core/description/models/g1/simulation/empty.xml \
  --output checkpoints/umr-g1-smplh
```

该工具调用固定版本的上游训练器，在中性 SMPL-H 与 G1 的 T-pose 表面之间训练
对应关系，导出全蒙皮、姿态修正、三角形绑定、机器人几何绑定与校验信息。
CPU 默认 4096 个点、500 轮。`--stage build|train|export` 可单独重做某一阶段。
ARM 使用上游支持的 `normal_occlusion` 外表面采样，不依赖 Embree。
产物和校验文件保存在 Git 忽略的 `checkpoints/`，临时结果保存在 `out/`。

## UMR 数据契约

1. PICO 全局旋转乘固定 SDK→SMPL 关节轴变换。局部旋转为
   `R_local[j] = inverse(R_global[parent]) * R_global[j]`。
2. β 恒为零，固定模板自然身高由模型测量。未观测的手指局部旋转取单位阵。
   `umr.template_arm_scale` 在加载时统一缩放上臂、前臂，骨架、蒙皮和姿态修正
   同步变形。肩膀位置、躯干、腿和手部尺寸保持原值。
   不把首次输入姿态当成 T-pose。默认不逐帧拟合人体形状。可通过本机配置选择实测手臂适配。
3. 首个有效样本测量双腿平均长度，锁定真人根平移到模板的比例。固定模板足部
   最低点用于初始地面偏移。人体输入流切换时重新标定。
4. C++ 完整 SMPL-H FK、姿态修正与蒙皮产生表面，按固定身高比缩放到机器人。
   绑定的表面点和法向进入受约束 GN/Clarabel 求解，输出 root + 29 joints。
5. 连续求解保留真人帧顺序和动作相位，不重排落脚。地面接触由表面高度推断，
   配合锚点、原版默认的表面点地面约束、自接触间距、关节限制与时间平滑。
   有限角度更新后，再用最小根部竖直抬升恢复非线性地面可行性。不改局部关节角。

本移植面向人体与平地的因果重定向。不包含上游 HSI/HOI 物体、双向轨迹选择
和整段 LQR 滤波。接触由运动学推断，不是人体实测力。没有动力学可行性保证。
WBC 和机器人物理参数独立于后端。

自定义参数请复制基础配置到 `configs/local/`。下列选项仅改变对应的求解约束。

- `umr.flat_ground_constraints` 默认为 `true`。关闭后保留初始对齐，移除统一地面的接触、
  锚定、穿透约束和根部抬升。这种模式不估计地形，可能产生低于原地面的参考。
- `umr.source_arm_positions` 默认关闭。打开后使用实测手臂位置，
  `umr.source_arm_reach_scale` 在 1.0 至 1.5 之间调节臂长。
- 若已在资产准备时使用 `--template-arm-scale`，运行时的 `template_arm_scale`
  应保持 1.0，以免重复缩放。每个机型需独立准备表面资产并校验模型和网格。

## 启动与验证

```bash
scripts/reference.sh --target simulator --body-only --retarget-config configs/robots/g1/retarget/umr.json --check
```

对于资产字段使用 `${ROBOT_RETARGET_UMR_ASSETS}` 占位符的配置，脚本默认从
`checkpoints/umr-g1-smplh/manifest.json` 读资产，也可设置该环境变量。直接运行
`ros2 run` 时需显式设置。配置中明确指定的资产路径优先，环境变量不会覆盖它，
相对路径以配置文件所在目录解析。
默认选择 GMR，切到 UMR 前请先确认已编译对应后端并准备好资产。
模式、校准和暂停见 [Reference](../reference/README.md#模式与历史)。

```bash
source .env
.venv/bin/colcon test --base-paths src --packages-select robot_retarget robot_reference
.venv/bin/colcon test-result --verbose
```

支持 UMR 的构建在资产可用时测试地面约束、关节限位、姿态稳定性和模式切换。

## 人体来源

[人体输入](../human_input/README.md)将实时数据统一为世界系骨架。标准 ROS 发布者可以复用同一机型的 GMR 或 UMR 配置。
求解配置未声明 `input_source` 时可跨来源使用。手部映射、SMPL 和文件回放另行核对能力。
工作台、Reference 和录制器应选择相同来源。
