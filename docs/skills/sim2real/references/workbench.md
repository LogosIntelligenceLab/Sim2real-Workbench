# Workbench 与 Viewer

## 查实际选择

- 「人体输入」仅在 Retarget 或 Hybrid 有多个可选来源时显示。G1 默认只用 PICO。启用外部设备和核对可用选项见[工作台输入选择](input.md#工作台输入选择)。

- 四个模块都从[配置文件本身](../../../../configs/README.md#新增策略配置)读取展示信息和目标限制。可选 `workbench.label`、`label_en`、`description`、`description_en`、`order`、`url`，省略名称时显示文件名。不要为新策略维护另一份展示清单。
- [机型入口](../../../../configs/robots/g1/robot.yaml)给出默认文件和输入。模块目录中每个可用配置单独列出。[示例预设](../../../../src/workbench/examples/g1/presets.json)只在显式传入 `--preset` 时加载。检查 `--state-dir`、`SIM2REAL_WORKBENCH_STATE_DIR`、[实例](runtime.md)和 `presets/<名称>/` 状态。按目标与装配核对已存选择。测试新默认值时使用隔离状态目录，保留原有任务。
- 缺少选项时，先读 `GET /api/status` 的 `capabilities`、`modules.*.reason`、`catalog`、`input_capabilities` 和后端列表。查[安装发现](../../../../src/workbench/src/discovery.cpp)与[配置筛选](../../../../src/workbench/src/profiles.cpp)，逐项确认安装前缀、机型、装配、来源、目标和模型契约。
- 新增配置优先使用模块目录或机型包声明。需要新预设时按现有目录结构加入组合与展示名，核对预检范围。更新预设、采集方案、安装插件后按读取时机刷新相关进程。

## 注册已有后端的新策略

1. 确认 `robot`、`hand`、`target`，通过 `scripts/reference.sh --describe` 或 `scripts/wbc.sh --describe` 核对后端。选择同一输入契约的配置，复制到对应目录第一层，使用独立文件名。不要覆盖正在使用的权重。
2. [WBC](wbc.md) 修改 `policies.<实例>.policy_config` 和状态机引用。[Planner](planner.md) 修改 `artifact` 和命令源。[Retarget](retarget.md) 使用 JSON，核对 `schema`、求解器和输入映射。[Inference](inference.md) 独立设置 `protocol`、观测与服务端参数。展示信息放在文件根节点的 `workbench` 对象中。先把新实验的 `allowed_targets` 设为 `[simulator]`，按后端支持范围验证。
3. 查看当前实例的 `GET /api/status`。文件名应出现在对应的 `wbc_configs`、`planner_configs`、`retarget_configs` 或 `vla_configs`。在 `catalog` 核对标签和说明。若未列出，核对扩展名、语法、机型、目标、手部、已安装后端、人体输入和同名本机覆盖。Hybrid 额外检查 `hybrid_planner_configs` 与 `hybrid_retarget_configs`。
4. 在工作台选中新文件或用下方命令指定文件名预检。核对 `modules.*.command` 中实际路径、模型文件和指令。正常工作区无需重建。已运行模块只在下一次启动读取新策略。独立分发参考[安装方式](../../../development.md#策略文件的安装方式)。
5. 恢复时先重新选择旧文件，确认不再有任务依赖新配置后再移出目录。删除配置不会自动清除已保存的推理参数。若新增的是算法实现，先按模块说明安装相应后端，再执行上述检查。

## 组合预检

```bash
scripts/services/workbench.sh --preflight --json --target "$target" --robot "$robot" --hand "$hand"
scripts/services/workbench.sh --preset "$preset" --preflight --json
```

两种方式分开使用。显式组合可选 `--reference-mode` 和 `--retarget-config`、`--planner-config`、`--vla-config`、`--wbc-config`，传发现列表中的配置文件名。核对退出码、`ready`、`scope`、`issues` 和实际配置。`POST /api/preflight` 用于工作台检查。预检不保存网页选择，也无法确认在线数据。

按[预检逻辑](../../../../src/workbench/src/preflight.cpp)解释 `scope`。`full` 涵盖控制和采集，要求 WBC 的机型即使可预览也可能缺控制配置。此时分别验证[仿真模型](simulator.md)和 [Reference](reference.md)，保留完整组合未通过的结论。`simulation`、`reference`、`controller` 与预设检查只证明各自范围。

## 接入模块与界面

按[源码分工](../../../../src/workbench/README.md#开发与验证)把能力、预检、任务参数和就绪条件分别接到发现、预检、任务与 ROS 层。区分自管进程和外部发布者。验证模块未安装、安装后发现、参数不兼容、启动与退出，不在界面写死机型或设备数量。

Viewer 端口由实例分配，工作台负责布局和代理。公共渲染看 [Viewer](../../../../src/core/common/README.md#viewer)，[相机预览](camera-viewer.md)独立配置。按[前端约定](../../../../src/workbench/frontend/README.md)同步中英文，核对嵌入、独立打开和在线切换语言。前端更新后重新构建并安装 Workbench。
