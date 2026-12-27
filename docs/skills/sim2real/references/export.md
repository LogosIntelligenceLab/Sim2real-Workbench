# 数据集转换与回放

## 核对输入和布局

- 从任务根目录读取 `collection.json` 的 `profile`、`episodes` 和 `export_task`。先按[录制指南](recorder.md)检查已关闭片段。转换要求采集进程已释放目录、至少一段已保存 MCAP、没有临时段，且身体状态只匹配真机或仿真一个来源。异常中断的任务还会逐段回读验证。
- 对照[布局绑定](../../../../src/data/dataset_tools/python/robot_dataset_tools/lerobot_layout.py)。共享模板使用 `compact_v1`。原生 LowState 按录制时保存的 `motor_ids` 取实际测点，允许不连续编号，不能重复。新布局写入 `native_compact_v1`，旧 G1 数据保留 `g1_compact_v1`。通用平台按记录的 `platform`、`joint_names` 和 `hand_joints` 绑定 `platform_compact_v1`，真机用 `/robot/state`，仿真用 `/sim/robot/state`。保留各侧实际顺序，检查同名关节前缀、缺侧和速度可用性。
- 新平台先用 `robot_dataset_tools.audit.inspect_bag(path, profile)` 审计。符合通用契约时复用布局，验证通过再在机型描述声明 `dataset_export`。新增消息格式需实现[适配器](../../../../src/data/dataset_tools/python/robot_dataset_tools/lerobot_adapters.py)并同步字段、维度和[测试](../../../../src/data/dataset_tools/test/lerobot_export_test.py)。

## 修改和验证配置

按录制任务的 `collection.json → profile.robot` 优先读取 `configs/local/<robot>/export.yaml`，缺省时使用机型模板。不要使用当前 Workbench 机型推断历史数据。仅缺机型字段的旧原生 G1 任务按 G1 处理。参考 [G1 示例](../../../../configs/robots/g1/export.yaml)，每个 `sources` 条目填写 `real/sim` 话题、内部 `output` 和 `adapter` 或分目标 `adapters`，两种目标字段需兼容，未提供的话题用 `null`。同步 `outputs` 的列顺序。检查 `selection.states` 和 `selection.pause_fields` 的过滤结果。默认导出依赖参考、控制状态和头部视频。

核对 `conversion_report.json` 的 `omitted_cameras` 和 `selection_audit[].segment_cameras`。可选相机仅在每个输出片段都有有效图像时保留。视角不同的片段可[分批导出](../../../../configs/README.md#转换配置)。

`fps` 取 1–1000 的整数，`max_age_s` 为正，`image_size` 用 `null` 保留原尺寸或填写正偶数 `[H,W]`。用[加载器](../../../../src/data/dataset_tools/python/robot_dataset_tools/lerobot_config.py)离线检查。

```bash
.venv/bin/python -c 'from scripts.robot import data_config_path; from robot_dataset_tools.lerobot_config import load_config; load_config(data_config_path(".", "g1", "export.yaml"))'
```

## 转换与验收

[转换入口](../../../../scripts/collection/export_workflow.py)读取已存任务名和指令。缺少 `export_task` 时传 `--dataset-name` 和 `--instruction`，按[命名规则](../../../../src/data/dataset_tools/python/robot_dataset_tools/lerobot_task.py)使用 `任务名_YYYYMMDD` 和非空指令。选择原始任务之外的已有可写父目录，检查空间和重名。

```bash
.venv/bin/python scripts/collection/convert.py --raw-root "$raw" --output-dir "$parent"
```

默认按采集顺序转换全部已保存片段。使用 `--episode episode_000001` 选择一段，重复该参数选择多段。
用 `--profile` 指定[转换配置](../../../../configs/README.md#转换配置)的 ID。
`--prompt` 仅替换导出指令，保留原始任务记录。改变选段、配置或指令时使用新的输出父目录。

自定义目录会得到数据集和同名 `.archive` 目录。对照 `conversion_report.json` 检查帧数、过滤原因、各视角、关节顺序和时间对齐。按[回放说明](../../../../src/data/dataset_tools/README.md)加载机型包。离线 Viewer 优先根据归档中的机型和手部装配查找已安装模型，核对资产和关节顺序。需要手工选择模型时传 `--robot-model`，必要时指定 `--archive`。保留原始采集。
