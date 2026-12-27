# Inference 上层策略

接入已有模型服务时，先阅读 [Inference Server 接入指南](../../../../src/motion/reference/examples/inference_server/README.md)，核对握手、观测布局、坐标系和返回张量。兼容现有协议时可直接使用内置客户端。更换通信协议时再考虑独立后端。

内置网络客户端用 `vla_endpoint` 声明协议、机型和 `configurable_io` 能力。Workbench 读取这些声明并检查配置中的装配和资产。新增协议先在 Reference 端实现并注册，再核对发现结果和工作台选项。

执行 `scripts/reference.sh --describe` 查 `vla_backends`。用机型或装配的 `vla_config` 指定策略，也可从[参考配置目录](../../../../configs/robots/g1/inference/)选择或传 `--vla-config`。核对 `protocol`、`robot`、有序 `joint_names`、`hand_id`、`asset` 和 `allowed_targets`。

## 内置远程协议

换机时先核对模型 YAML 的 [io 输入输出](../../../../src/motion/reference/README.md#配置模型输入输出) 与实际装配。用 `io.hands` 声明模型顺序。默认配置为旧服务保留双手通道，缺侧补零，并忽略该侧动作。其他模型只有明确支持补零时才设置 `missing_hands: zeros`。已装手的观测过期时仍会等待。服务端握手检查状态和动作的维度、字段顺序、关节名及坐标系。

- 对照[真机](../../../../configs/robots/g1/inference/robot.yaml)和[仿真](../../../../configs/robots/g1/inference/simulator.yaml)分别设置 `host`、`port`、`timeout_s`、`max_age_s`、`max_skew_s` 和实际话题。独立脚本核实机型默认、`configs/local/g1/inference/robot.yaml` 与显式参数。按[观测契约](../../../../src/motion/reference/README.md#vla-发布和观测契约)选择头部或头部加双腕 JPEG，核对身体、手部、图像与参考历史的时间对齐。
- 新策略可直接放在 `configs/robots/<robot>/inference/` 或 `configs/local/<robot>/inference/`，同名时本机文件优先。内置协议复制与目标匹配的 YAML，按模型调整 `io`，保留 `protocol` 和 `allowed_targets`，可选填 `instruction`。无需按目标固定文件名。需要改变默认项时修改机型 `reference.yaml` 的 `vla_configs.robot` 或 `vla_configs.simulator`。机型包提供的 `vla_config` 和显式启动参数优先。
- [工作台](../../../../src/workbench/src/vla.cpp)使用所选 YAML 初始化各项参数。保存后以当前状态目录的 `inference/<assembly>/<target>/<文件名>.json` 为准。每个配置独立保存，切换回来恢复原值。需要恢复 YAML 默认值时，先停止相关任务，备份并移走对应设置文件。IP 不含协议或端口，指令允许留空。运行中仅指令可更新。
- 保存有效地址后可先启动工作流。观测齐全时 Reference 自动连接和重试。查看 `/api/status` 中的 `reference_status.vla`，用 `requests`、`completed` 和 `error` 区分等待观测、连接失败与已有结果。首次握手和模型参数校验通过前不会发出初始站姿。需要历史的模型在校验通过后积累真实发布帧。已有动作时等待期间保持最后目标。
- YAML 用 `enable_rtc`、`rtc_prefix_steps`、`rtc_execution_steps`。工作台对应步数键为 `prefix_steps`、`execution_steps`。前缀非负，执行至少一步，合计不超过 4096。另核对服务端 `future_len`、`max_delay`、原样返回的前缀和迟到处理。

## 新增协议

按[独立后端](../../../../src/motion/reference/README.md#接入独立-vla-后端)和 [DemoVision](../../../../src/hardware/examples/demo_bot/vla.cpp)实现 `VlaBackend`。以相同 ID 调用 `ROBOT_REFERENCE_REGISTER_VLA`、`robot_reference_register_vla`。从[示例 YAML](../../../../src/hardware/examples/demo_bot/vla.yaml)起步，外部插件自行读取协议参数。独立推理在 Reference 中提供 `standing_pose.root_height` 与完整 `joint_pos`。

构造时只查本地资源，`start` 再建立订阅和线程。`observations_ready` 验证新鲜度，`submit/take` 非阻塞，保留请求 epoch，失效时清除旧结果。输出世界位置、WXYZ 和注册顺序的弧度角，带手时提供各侧初始实测值及逐帧目标。

## 验收

先在仓库根目录运行 `.venv/bin/python src/motion/reference/examples/inference_server/check.py` 验证默认协议。要验证模型机上已经启动的兼容服务，在模型机执行该脚本，追加 `--port 10093 --mode chunk` 或 `--port 10093 --mode rtc`。自定义布局时同步调整测试数据与断言。

给 [Reference 检查命令](reference.md)传 `--initial-mode vla --vla-config "$vla"`。本机校验与网络可达性均不能证明模型匹配。用[隔离测试](../../../../src/motion/reference/test/vla_integration_test.py)和 [RTC 测试](../../../../src/motion/reference/test/vla_rtc_integration_test.py)验证首个有效请求、错序或过期拒绝、指令切换清队列和超时恢复。
