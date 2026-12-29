# Retarget

## 选择配置与资产

从[身体求解预设](../../../../src/motion/retarget/README.md#身体求解预设)选匹配的入口 JSON。每种求解器在 `configs/robots/<robot>/retarget/` 下放一份入口，独立标定文件放入子目录。核对 `schema`、`robot`、`backend`、`input_source` 与 `reference_joint_names`。未指定 `input_source` 的求解配置可复用。标准 ROS 人体与文件输入须符合统一的 24 关节约定。

- GMR/IK 核对人体与机器人根节点、地面高度、身高比例、匹配表和坐标偏移。检查目标模型中每个关节与刚体名称。
- [UMR](../../../../src/motion/retarget/README.md#umr) 核对 Clarabel、身体模型和表面对应资产，构建 Reference 时加 `--with-umr`。
- [SMR](../../../../src/motion/retarget/README.md#smr) 使用 G1 窗口模型。校验下载文件，转换后核对 `smr.json` 指向的清单及两份 ONNX，并运行 Reference 仿真预检。
- 手部映射与身体后端分开，按[装配](hand.md)核对侧别、关节顺序和有效范围。缓存与发布频率见[输入](input.md)及 [Reference](reference.md)。

## 新增身体后端

按[插件示例](../../../../src/motion/retarget/README.md#接入独立-retarget-后端)实现 `Retargeter`。通过 `ROBOT_RETARGET_REGISTER_BACKEND` 和 `robot_retarget_register_backend` 注册相同 ID。用 `HEIGHT_MODE none|optional|required` 声明身高需求，未指定时默认可选。入口用 `sim2real_native_retarget_v1`，`artifact` 相对配置文件解析，随包安装并声明 `retarget_config`。

实现 `compute`、身高校准、种子和元数据接口。人体旋转用 XYZW，输出 `joint_pos` 为注册顺序的弧度角，`qpos` 按根 XYZ、WXYZ 和模型关节顺序组织。公共管线负责暂停与输入重置。

## 验证

1. 在 `scripts/reference.sh --describe` 查 `retarget` 和 `retarget_assets`。给 [Reference 检查](reference.md)加 `--initial-mode retarget --retarget-config "$retarget" --input-source "$source"`。
2. 用匹配的样本检查中立姿态、身高校准、左右动作、关节限位和根朝向。用错序关节或不兼容来源验证拒绝路径，再核对暂停和换流后首帧。
