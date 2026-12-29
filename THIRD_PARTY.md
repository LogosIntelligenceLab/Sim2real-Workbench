# 许可与来源清单

未单独声明许可的自有代码适用根目录的 [Apache-2.0](LICENSE)。新建自有 ROS 包在 `package.xml` 中使用同一标识。
已有独立许可的包、上游代码和资源保留原声明与署名。模型权重、数据集和外部 SDK 的使用与分发条件需单独核对。
[Demo Bot](src/hardware/examples/demo_bot/) 的 MJCF 和演示策略生成脚本随源码提供。
示例使用单独 Python 环境中的 `onnx` 生成测试模型，源码包不包含生成的权重和该环境。

## 已有声明与待核实项

| 内容 | 仓库内证据 | 分发时需要核对 |
| --- | --- | --- |
| Workbench 的上游实现 | [Robot Policy Deploy MIT 声明](src/workbench/UPSTREAM_LICENSE) | 保留上游 MIT 声明和署名，包内分别标明自有代码与上游代码的许可 |
| G1 本体、Revo2 手部、场景 | [来源与变更](src/core/description/models/g1/SOURCE.md) · [派生场景](src/core/description/models/g1/simulation/SOURCE.md) · [BSD-3-Clause](src/core/description/models/g1/LICENSE) | 核对转换后的 MJCF、各网格、场景物品及 FK 模型的来源覆盖范围 |
| Unitree 消息、SDK2 与 DDS | [消息 BSD-3-Clause](src/hardware/unitree_hg/LICENSE) · [SDK 来源及库摘要](src/hardware/unitree/vendor/unitree_sdk2/SOURCE.md) · [SDK 声明](src/hardware/unitree/vendor/unitree_sdk2/LICENSE) · [附带依赖](src/hardware/unitree/vendor/unitree_sdk2/licenses) | 外部 SDK 仅供设备构建。分发安装目录前核对 DDS 库、RapidJSON、Cyclone DDS 和 iceoryx 的附带声明 |
| Unitree 相机 SDK | [MPL-2.0 文件](src/hardware/camera/vendor/UnitreeCameraSDK/LICENSE) · [来源与摘要](src/hardware/camera/vendor/UnitreeCameraSDK/SOURCE.md) | 仅 SV1 初始化器需要外部 SDK。保留来源与校验记录 |
| ONNX Runtime 1.23.2 | [MIT](src/core/common/vendor/onnxruntime/LICENSE) · [头文件与各平台的 SHA-256](src/core/common/vendor/onnxruntime/SOURCE.md) | 核对各平台 wheel 所含组件与第三方 notices |
| DAQP、Mink | [Mink 版本和改动](src/motion/retarget/vendor/README.md) · [DAQP 版本](src/motion/ik_common/vendor/README.md) · [DAQP MIT](src/motion/ik_common/vendor/daqp/LICENSE) · [Mink Apache-2.0](src/motion/retarget/vendor/mink/LICENSE) | 原始求解器代码与抽取的数学代码分别保留声明 |
| UMR、C++ 移植、Clarabel | [UMR](src/motion/retarget/vendor/umr/LICENSE) · [移植来源](src/motion/retarget/vendor/umr_cpp/SOURCE.md) · [Clarabel Apache-2.0](src/motion/retarget/vendor/clarabel/LICENSE.md) | UMR 有 MIT 声明。原生求解器由安装脚本构建。人体模型另行管理 |
| PICO 头显客户端 | [XRoboToolkit Unity Client 上游](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client) · [派生工程许可](https://github.com/SuLvXiangXin/XRoboToolkit-Unity-Client/blob/generic-video/LICENSE.txt) | 客户端在独立仓库维护。SDK、Unity 依赖和 APK 的分发条件需单独核对，签名密钥与产物不入库 |
| XR 接收端 | [Apache-2.0](src/hardware/pico/xr_service/vendor/LICENSE) · [第三方清单](src/hardware/pico/xr_service/vendor/THIRD_PARTY_NOTICE.txt) | XRoboToolkit 从[固定版本外部源码](src/hardware/pico/xr_service/vendor/UPSTREAM.json)构建。核对 Qt、gRPC 与生成的部署文件 |
| 前端和 Python 依赖 | [npm 锁文件](src/workbench/frontend/package-lock.json) · [uv 锁文件](uv.lock) | 核对直接和传递依赖，包含 Git 固定版本的 mjhub。若发布编译好的网页，另检查打包依赖的声明 |

## 外部、历史与可选内容

| 内容 | 来源和检查方式 | 当前处理 |
| --- | --- | --- |
| BrainCo Stark 2.0.5 | [来源和哈希](src/hardware/hand/vendor/manifest.yaml) · [本机安装](src/hardware/hand/vendor/SOURCE.md) | 原分发包未见独立许可文件。SDK 头文件与库由用户提供 |
| Velocity、Humaniom-WBC、MimicLite、SONIC、Anchor、ScaleBFM | [模型入口](src/control/wbc/scripts/README.md) · [Velocity 哈希](src/control/wbc/scripts/import/velocity.py) | 权重和派生文件保存在忽略的 `checkpoints/`。逐项确认获取和再分发条件。见 [Velocity-G1-v1.0](https://huggingface.co/SuLvXiangXin/Velocity-G1-v1.0) |
| SMR | [SMR-G1-v1.0](https://huggingface.co/SuLvXiangXin/SMR-G1-v1.0) · [转换方法](src/motion/retarget/README.md#smr) · [插件](src/motion/smr/) | 窗口模型及其校验文件单独下载，流式模型在本机生成。权重和转换结果不随源码分发。 |
| MotionPlanner、UMR | [规划模型](src/motion/planner/README.md#motionplanner) · [重定向资产](src/motion/retarget/README.md) | [MotionPlanner-G1-v1.0](https://huggingface.co/SuLvXiangXin/MotionPlanner-G1-v1.0) 提供 ONNX 权重。其他部署包、训练数据和本机 TensorRT 缓存单独准备。 |
| SMPL、SMPL-H、人体网格与数据集 | [Retarget 说明](src/motion/retarget/README.md) | 受单独条款约束的资源由用户准备，检查衍生文件来源和访问范围。示例站姿由程序合成 |

## 发布候选包

先用 `git status --short` 核对准备发布的改动是否已经提交。下列命令只打包指定提交，忽略工作区中未提交的修改。

```bash
python3 scripts/test/source_archive_test.py
python3 scripts/source_archive.py --ref HEAD
```

[归档脚本](scripts/source_archive.py) 在 `out/source/` 生成源码压缩包和逐文件 SHA-256 清单。它会检查关键模块、配置和文档，拦截常见凭据文件、私钥标记、录制数据和未列出的二进制。仍需人工核对源码中的令牌、主机名、设备编号、个人路径和第三方来源。

替换首页截图时，先核对画面、任务名和图像元数据是否可以公开，再用 `sha256sum docs/assets/workbench.png` 更新脚本中的 `REVIEWED_IMAGES`。操作指南使用[独立示意图](src/workbench/frontend/public/assets/guide/pico/)，不放入头显原始截图或连接日志。

**使用无历史的源码快照创建公开仓库。** 旧提交包含个人邮箱、设备截图、模型和厂商库。不要直接公开开发仓库或把原有分支、标签及 `.git/` 复制到新仓库。解压候选包，在没有本机配置、模型和设备 SDK 的目录按[无权重预览](docs/simulation.md#无权重预览)验证工作台。发布前完成上方的许可核对，保留上游声明和贡献者署名。
