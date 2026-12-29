# 录制与 Episode

首次录制后检查 `collection.json` 的 `profile.robot`、`asset` 和 `joint_names`。原生机身原始数据还要核对 `motor_ids` 与关节逐项对应，允许跳号。装手时核对 `hand_id`、`hand_driver`、`hand_joints`。续录会比较这些字段和话题。缺少物理映射的旧任务只兼容从零连续排列的编号，缺少完整机型身份的旧模板只按默认机型处理。换机型、换手或重新排线后应新建任务。

## 选择模板和方案

1. Workbench 优先使用 `configs/local/<robot>/recorder.yaml`，缺省时使用机型模板。按[采集方案](../../../../configs/README.md#采集方案)初始化本机副本，设置 `schema_version: 2` 和注册 ID `robot`。对照 [G1](../../../../configs/robots/g1/recorder.yaml) 或[标准机器人](../../../../src/hardware/examples/demo_bot/configs/recorder.yaml)选择数据源。后者设置 `platform: true`，可用 `input_source: state`。转换映射由 `export.yaml` 独立控制。
2. 两端共用的话题写在顶层 `topics`，每条填写消息 `type`，默认必录且不保留历史。可设置 `required: false` 或 `retained: true`。用 `simulator` 指定仿真别名。仅一端使用的话题写入 `targets.robot.topics` 或 `targets.simulator.topics`，展开后不可重名。左右手共用的名字用 `{side}`，无手装配自动排除。按目标配置 `input_sources`、`input_requirements`，用话题的 `input_source` 字符串或列表限定来源，`required_for` 设置条件必录。核对发现时间、时效、QoS 和发布者。硬件组播及多发布者按[网络约定](runtime.md)分别设置。
3. 在同一文件的 `profiles` 节点下增加采集方案。例如排除相机可用下列配置，已有等价方案直接复用。

```yaml
without_images:
  label: 不录图像
  exclude_prefixes: [/camera/, /sim/camera/]
```

ID 匹配 `[a-z][a-z0-9_]{0,63}`，标签非空。`default` 保留完整模板，其他方案的前缀列表非空且每项以斜线开头和结尾。按目标、输入和装配展开后至少保留一个话题。Workbench 启动时读表，停止采集后才能切换方案。

## 采集与验收


独立录制读取双目标文件时必须指定 `--target robot` 或 `--target simulator`。先用以下命令仅展开话题，核对输入、必录条件和无手过滤。移除 `--body-only` 可查看双手模板。Workbench 还会按注册的实际装配绑定关节并应用所选方案。已展开的任务配置可直接读取。

```bash
source .env
recorder=$(.venv/bin/python -c 'from scripts.robot import data_config_path; print(data_config_path(".", "g1", "recorder.yaml"))')
ros2 run robot_recorder episode_recorder --config "$recorder" \
  --target simulator --input-source vr --body-only --print-profile
```

- `--print-profile` 只展开配置。换机或更新模板后，在隔离的 ROS 域使用展开后的配置和新临时目录启动采集器，确认能进入 `idle` 后停止，无需录制。即使是 `required: false` 的话题，创建订阅时也要加载消息类型支持库。遇到 `typesupport` 错误，核对当前接口定义和目标机安装的消息包（如里程计所需的 `nav_msgs`），从新模板移除退役接口，保留历史任务原配置。
- 先核对当前任务、真实保存路径和发布者。手部按[绑定检查](hand.md)逐侧验证。独立录制的参数见 `ros2 run robot_recorder episode_recorder --help`。续录前检查布局、类型、输入及手部兼容性。历史任务以 `collection.json` 的 `profile` 为准。
- 授权采集时录制短片段并保存。以下[只读检查](../../../../src/data/recorder/python/robot_recorder/verify_episode.py)使用实际采集根目录的绝对路径和 `episode_000001` 形式的目录名。

```bash
start_id=$(.venv/bin/python -c 'import json,sys; print(json.load(open(sys.argv[1]))["start_unix_ns"])' "$raw/episodes/$episode/session.json")
.venv/bin/python -m robot_recorder.verify_episode "$raw" "$episode" "$start_id"
```

命令正常退出只代表读回完成。验收要求 JSON 中 `passed` 为真，逐项核对 `missing_required`、`missing_optional`、`mismatched` 和 `counts`。可选新话题也要确认有实际消息。MCAP 结构通过后按[导出](export.md)验证内容与时序，特别核对被排除的相机是否为导出必需输入。

## 中断后恢复

采集进程已退出但清单仍为 `collecting` 时，可直接在 Workbench 转换已保存的任务。转换会独占目录并检查全部片段，保留原始清单。
如需将任务本身恢复为 `stopped`，执行下列命令。它只原子更新 `collection.json`，保留原指令、MCAP 和运行记录。

```bash
.venv/bin/python scripts/collection/convert.py --recover "$raw"
```

目录仍被占用、存在未收尾的 `.episode_*`、清单与目录不一致或回读失败时，命令会拒绝恢复。保留现场排查，避免手动修改状态或删除临时片段。
