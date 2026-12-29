# Reference Motion 与 Hybrid

从[机型入口示例](../../../../src/hardware/examples/demo_bot/reference.yaml)或[现有配置](../../../../configs/robots/g1/reference.yaml)选择 YAML。`schema_version: 1`，机型与装配匹配。按需引用 `retarget_config`、`planner_config`、`vla_config`，检查路径和初始姿态。当前 `publish_hz` 要求 50。使用 `retarget_hz` 设置人体求解频率，历史容量覆盖后端窗口，按切换要求设置 `transition_s`。

| 界面 | `initial_mode` | 关键依赖 |
| --- | --- | --- |
| Retarget | `retarget` | [人体输入](input.md)和[重定向](retarget.md) |
| Planner | `planner` | [规划器](planner.md)。独立规划限无手本体，用 `planner_only: true` 或 `--planner-only`，不加载人体管线，运行中不能切换 |
| Hybrid | `retarget+planner` | G1 关节参考、兼容的人体输入与规划器 |
| Inference | `vla` | [上层策略](inference.md)。独立推理可省略重定向，按机型提供站姿 |

在[可切换会话](../../../../src/motion/reference/README.md)中，先检查 `supported_modes` 和 `planner_error`。可选 Planner 初始化超时后，Retarget 可继续运行，规划和混合模式停用。显式预加载或以规划、混合模式启动时，超时会导致启动失败。

在统一 Reference 中，尚未收到人体首帧也可选择已配置且兼容的 Planner 或 Inference。Planner 使用自身初始姿态，并等待配置的命令源就绪。Inference 允许[服务器稍后上线](inference.md)。在 `reference_status` 中核对 `requested_mode`、`mode`、`holding`、`sequence`。首帧前来源会立即更新，实际交接完成以 `handover.phase` 为准。已有参考时，等新来源给出有效结果后再交接。

## 站姿与模型

在机型的 Reference YAML 中填写 `robot`。需要 Python 或 VLA 推理时，选 `standing_pose` 内联或 `standing_pose_file` 引用相对该 YAML 的独立文件。填写正的 `root_height`、完整的 `joint_pos` 弧度表和 `transition_s`（大于 0 且不超过 10 秒）。关节集合与顺序由身体描述确定，数值必须在对应 MJCF 限位内。复制配置到另一目录时同步修改相对路径。参见[内联示例](../../../../src/hardware/examples/demo_bot/reference.yaml)和[文件示例](../../../../configs/robots/g1/reference.yaml)。

## 离线检查

迁移实时遥操作时先对齐人体求解、参考发布和策略频率。策略消费 50 Hz 参考时，先用 `retarget_hz: 50` 实测。若必须降频，记录目标机性能依据、补帧方法和时延。只看 `/robot/reference` 发布率会漏掉重复使用上一帧的情况。

在独立 ROS 域绑定回环网卡，启动 Reference 的仿真目标，关闭预览和语音。仅重放原始人体话题，保留包间隔并重建时钟基准，不重发控制指令。预热后分别统计 `/robot/body` 更新率、`/robot/reference` 序号缺口、运动段关节向量重复次数及输入缓冲欠载。对照 `latest_frame` 和时间重采样时同时报告额外延迟。固定反馈下的策略复算用于比较控制目标，不能替代闭环步态验收。

```bash
scripts/reference.sh --describe
scripts/reference.sh --robot "$robot" --hand "$hand" --config "$reference" \
  --target "$target" --initial-mode "$mode" --no-viewer --no-voice-prompts --check
```

`mode` 取表中协议值。把模块页中的输入和覆盖参数加到同一次检查。省略 `--initial-mode` 可另验 YAML 默认值。独立 [Python worker](../../../../src/motion/reference/README.md#python-模型接口) 用 `--initial-mode python --python-worker "$worker"`，匹配 `python.endpoint`、历史和输出布局，单独验证模型进程。

## 切换与混合验收

- 查看 `--describe` 的 `hybrid_robots`、`hybrid_retarget` 和输入能力，逐项核实[参考姿态融合条件](../../../../src/motion/reference/README.md#retargetplanner-参考姿态融合)。Planner 需允许当前目标并声明 `allow_hybrid`，真机另需 `allow_hybrid_robot`。独立规划与混合模式互斥。
- 新来源走[后端接口](../../../../src/motion/reference/README.md#扩展接口)，由宿主管理历史和发布。仿真默认也使用 `/robot/reference`，隔离测试时使用独立域或 `--output-namespace /preview` 并同步消费者。每个最终话题只保留一个发布者。
- 对照 `/reference/status` 或 `/sim/reference/status` 的请求模式、实际模式、epoch、保持与错误。验证暂停、接管和恢复。按[融合回放测试](../../../../src/motion/reference/test/hybrid_cadence_test.py)覆盖腿部世界位姿、上身短时保持和整帧停止，检查名义规划历史与最终发布历史分离。正常 Planner 与 Hybrid 互切时，`planner.generation` 不变、`planner.nominal_sequence` 递增。从 Retarget 重新进入任一规划模式时检查站姿初始化和水平对齐。
