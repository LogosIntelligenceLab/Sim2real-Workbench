# 给 Sim2Real 接入 Inference Server

这份指南面向模型服务开发者。客户端是 Sim2Real 的 C++ Reference，服务端可以用任何语言实现。双方约定使用 `sim2real_g1_vla_v1`、WebSocket 和 MessagePack。服务端不用安装 ROS，也不用直接给 WBC 发命令。

**首次接入建议先跑普通整段推理。** 使用默认 G1 输入输出时，复制本目录并替换 [server.py](server.py) 中的 `predict()`。模型的关节、相机或动作表示不同，再同步调整 [metadata.json](metadata.json) 和客户端 YAML 的 `io`。如果已有 HTTP、gRPC 等服务，可以在 `predict()` 里调用它。

## 1. 五分钟自测

将下表的三个文件放在同一目录就能跑通协议。示例用当前姿态生成占位动作，仅供本机联调和仿真，禁止用它控制真机。

| 文件 | 用途 |
| --- | --- |
| [metadata.json](metadata.json) | 完整握手内容，含有序关节名、布局和需精确匹配的 RTC 字符串 |
| [server.py](server.py) | 收发二进制消息、校验请求、调用模型、编码整段轨迹、保留 RTC 前缀 |
| [check.py](check.py) | 使用合成状态、灰色 JPEG 和历史帧，核对握手、维度、四元数、时间偏移和前缀 |

已有 Sim2Real 仿真环境时，在仓库根目录运行以下命令。

```bash
.venv/bin/python src/motion/reference/examples/inference_server/check.py
```

也可以把本目录复制到独立模型机，在该目录用 Python 3.10 和 uv 运行。无需下载模型权重。以下为独立示例的依赖版本，仓库内开发沿用根目录的 `pyproject.toml` 和 `uv.lock`。

```bash
uv venv --python 3.10
uv pip install numpy==2.2.6 msgpack==1.2.3 websockets==16.1.1 pillow==12.3.0
.venv/bin/python check.py
```

默认自测会临时监听本机空闲端口并自动退出。预期输出如下。

```text
PASS chunk (1, 30, 48)
PASS RTC delay=0 (1, 30, 48)
PASS RTC delay=6 (1, 30, 48)
```

要测自己的服务，在模型机上启动服务，再从同一台机器运行检查。以下命令均从示例目录运行，`python` 指向已激活的环境。检查脚本使用 Python 断言，请保留默认的断言检查。

```bash
# 终端 A。已有自己的服务时跳过这一行。
python server.py --port 10093

# 终端 B。显式给出端口后只连接本机现有服务。
python check.py --port 10093 --mode chunk
python check.py --port 10093 --mode rtc
```

`check.py` 针对默认 G1 的 88 维状态、48 维动作、10 帧历史以及默认 RTC 队列。自定义模型需同时修改检查脚本中的预期布局、测试数据和切片。检查通过只证明样本收发符合协议，实际模型的归一化、图像预处理和动作质量仍需用仿真检查。

## 2. 每次请求如何通信

客户端连接 `ws://<IP>:<port>/`。每条 WebSocket **二进制消息**包含一个 MessagePack map。JSON 文件用于展示和加载配置，线上使用 MessagePack。字符串用 UTF-8，JPEG 和浮点数组的数据使用 MessagePack BIN。Python 可用 `msgpack.packb(value, use_bin_type=True)` 和 `msgpack.unpackb(raw, raw=False)`。

一次成功预测的时序如下。

```text
Reference                              Server
    ├──── 新建 WebSocket，路径 / ──────→│
    ├──── metadata，payload={} ───────→│
    │←─── metadata，metadata={...} ────┤
    ├──── infer，payload={...} ───────→│
    │←─── inference_result，data={...} ┤
    └──── 关闭连接                      │
```

- 每次预测都会重新连接、重新握手。模型可在服务启动时加载一次。不要依赖上一次连接里的缓存来还原本次动作。
- 每个请求的 `request_id` 都是字符串，逐条原样返回。不同连接可能复用 ID。不要把它用作全局去重键。
- 等历史帧、配置不匹配、暂停或切换模式时，客户端可能在握手后直接断开。服务应允许仅握手的连接，并丢弃已断开连接的结果。
- 客户端单条响应上限为 16 MiB。客户端配置的 `timeout_s` 作用于网络操作，失败后约 1 秒重试。不要先发欢迎消息、日志或额外确认包。

下面用 Python 字典表示消息。变量 `meta` 是完整的 `metadata.json` 内容，`payload` 和 `data` 见后文。

```python
{"type": "metadata", "request_id": "1-metadata", "payload": {}}
{"type": "metadata", "request_id": "1-metadata", "ok": True, "metadata": meta}

{"type": "infer", "request_id": "1-infer", "payload": payload}
{"type": "inference_result", "request_id": "1-infer", "ok": True, "data": data}

# 失败时仍使用该请求对应的响应类型。握手失败用 metadata。
{"type": "inference_result", "request_id": "1-infer",
 "ok": False, "error": {"message": "unsupported input layout"}}
```

## 3. 握手与模型声明

客户端先根据本地 YAML 推导布局，再与服务端声明逐项比较。维度相同、名称不同或顺序不同也会被拒绝。下文 `S` 是状态宽度，`A` 是动作宽度，`F` 是模型预测帧数，`H` 是参考历史长度。批量大小固定为 1。

| metadata 字段 | 约定 |
| --- | --- |
| `protocol` | 固定为 `sim2real_g1_vla_v1` |
| `action_representation` | 与 `io.representation` 完全一致。默认值见示例文件 |
| `data_id`、`stat_key` | 整数和字符串。对应 `io.data_id` 和 `io.stat_key`，默认是 0 和 `0_<representation>` |
| `fps` | 采样频率 1 到 50 Hz。Reference 按自己的 50 Hz 时钟发布 |
| `state_dim`、`state_layout` | `S` 和有序状态字段名列表 |
| `action_shape`、`action_layout` | 普通模式为 `[1,F,A]`，1 ≤ F ≤ 4096。两种模式都要提供有序动作字段名列表 |
| `joint_names` | 模型中的完整身体关节名和顺序。默认取机型顺序，允许用 `io.body_joints` 重排 |
| `hand_joint_names` | `[左侧关节名列表, 右侧关节名列表]`，缺侧用 `[]`。模型完全无手可用 `[[],[]]` |
| `quaternion_order`、`position_units`、`joint_units`、`root_z_mode` | 分别为 `wxyz`、`m`、`rad`、`absolute` |
| `image_key`、`image_encoding`、`image_keys` | 使用图像时，前两项为首路键名和 `jpeg_rgb`。第三项为实际请求的有序相机键，省略时使用首路 |
| `reference_history_len` | 需要历史时声明，必须与 `io.history` 完全一致。无需历史可省略。默认配置下显式写 0 会与 10 冲突 |

只支持普通模式时，客户端设 `enable_rtc: false`，服务端可省略 RTC 专用字段。随仓库提供的 G1 配置默认打开 RTC。只实现普通模式却沿用默认开关，会在握手阶段失败。

## 4. 读取 infer.payload

请求中的数值张量是嵌套列表。服务端可以先用 `np.asarray(..., dtype=np.float32)` 转换，再逐项校验形状和有限性。客户端提供物理量，模型所需的标准化由服务端完成。

配置项 `io.instruction` 是布尔开关，实际指令由顶层的 `instruction` 或工作台提供。

| 键 | 形状或类型 | 含义 |
| --- | --- | --- |
| `state` | `[1,1,S]` | 最近一次机器人实测状态。批量和时间两个轴都要保留 |
| `instructions` | `[字符串]` | 指令可为空字符串。配置 `io.instruction: false` 时省略 |
| `data_id` | `[整数]` | 握手中为标量，请求中为单元素列表 |
| `stat_key`、`action_representation` | 字符串 | 用于选择统计量和动作解码方式 |
| `batch_image_keys`、`batch_images` | `[1,N]` | 逐路配对的键名和 JPEG 字节，无图像时两项均省略 |
| `reference_history` | `[1,H,A]` | 已发布的参考，按时间从旧到新排列，根姿态使用世界坐标 |
| `reference_history_timestamps_ns` | `[H]` | 对应的单调时钟纳秒时间戳，无批量轴 |
| `fps` | `[数值]` | 仅普通模式发送，值来自握手 |

**首帧和历史**

握手声明需要历史时，Reference 先积累连续发布的真实参考帧，再发出 `infer`。历史使用发布频率，模型 30 Hz 时也不能假定历史为 30 Hz。流切换、时间戳倒退或相邻间隔超过 30 ms 会清空积累。服务端省略 `reference_history_len` 时，客户端仍可能在历史攒满后附带这两个字段，无需历史的服务可以忽略它们。

**相机**

配置 `io.images` 按主相机、附加相机 1、附加相机 2 排列。服务端 `image_keys` 必须取该列表的连续前缀。图像为压缩数据，单张至多 8 MiB。解码示例为 `Image.open(io.BytesIO(payload["batch_images"][0][0])).convert("RGB")`。分辨率、双目拼接时选哪一侧、裁剪及缩放由模型方与采集方另外约定。只使用状态时将 `io.images` 设为 `[]`，并省略图像元数据。

### 默认 G1 输入切片

下表采用 Python 左闭右开切片。关节名可直接读取 `metadata.json`，不要按字母排序。

| `state[0,0]` | 布局名 | 物理含义 |
| --- | --- | --- |
| `0:29` | `q29` | 身体关节角，rad |
| `29:58` | `dq29` | 身体关节角速度，rad/s |
| `58:61` | `angular_velocity_b3` | 机体系角速度，rad/s |
| `61:64` | `projected_gravity_b3` | 机体系重力单位向量，直立时约为 `[0,0,-1]` |
| `64:70`、`70:76` | `left_q6`、`left_dq6` | 左手关节角和角速度 |
| `76:82`、`82:88` | `right_q6`、`right_dq6` | 右手关节角和角速度 |

对应的 YAML 输入字段依次为 `body.joint_pos`、`body.joint_vel`、`body.angular_velocity`、`body.projected_gravity`，然后是左右手各自的 `joint_pos` 和 `joint_vel`。

默认模型保留双手通道。客户端未装手且允许补零时，对应侧观测为零。协议没有额外的缺手标记，服务端不能靠全零判断是否安装了手。

## 5. 返回 inference_result.data

普通模式只要求 `data.actions`。**响应张量必须用下面的二进制结构**。不能直接发嵌套的 Python 列表、Base64、JSON 字符串或 `.npy` 文件。所有输出张量共用此格式。

```python
a = np.ascontiguousarray(actions, dtype="<f4")  # [1, F, A]
data = {"actions": {
    "__ndarray__": True,
    "dtype": "<f4",
    "shape": list(a.shape),
    "data": a.tobytes(order="C"),
}}
reply = {"type": "inference_result", "request_id": request["request_id"],
         "ok": True, "data": data}
ws.send(msgpack.packb(reply, use_bin_type=True))
```

动作使用小端 float32，字节数正好为 `4 × F × A`。例如形状 `[1,30,48]` 对应 5,760 字节。模型输出要先反归一化。客户端会对关节角按限位裁剪。非有限值、零四元数、错误形状或字节数会使整段结果失效，包括只出现在末帧的错误。

### 默认 G1 输出切片

| `actions[0,t]` | 布局名 | 模型返回的量 |
| --- | --- | --- |
| `0:29` | `q29` | 机器人身体的目标关节角，绝对值，rad |
| `29:32` | `heading_xy_absolute_z3` | 本次请求锚点朝向下的 XY 位移，以及绝对离地高度 Z，m |
| `32:36` | `yaw_relative_wxyz4` | 相对锚点偏航的根四元数，按 WXYZ 排列 |
| `36:42`、`42:48` | `left_q6`、`right_q6` | 左右手目标关节角，rad |

一整段动作共用请求时的参考锚点。设锚点水平位置为 `p0`，偏航为 `yaw0`。对每一帧，客户端用下式还原世界坐标。

```text
xy_world = p0 + Rz(yaw0) · xy_model
z_world  = z_model
q_world  = normalize(qz(yaw0) ⊗ normalize(q_model))
```

例如锚点在 `(1,2)`、朝向为 +90°，模型第 1、2 帧分别给出 `(0.10,0)` 和 `(0.20,0)`，还原结果为 `(1,2.10)` 和 `(1,2.20)`。切勿再累加上一帧位移。根高度 0.76 表示离地 0.76 m。配置 `io.root_frame: world` 时，位置和四元数直接使用世界坐标。

## 6. 支持连续推理 RTC

RTC 允许上一段尚有待执行的帧时发起下一次预测。请先对照 [metadata.json](metadata.json) 中从 `rtc` 到 `rtc_committed_prefix` 的字段。只有 `rtc: true` 不足以通过检查。

- `future_len=F`，`rtc_action_shape=[1,F,A]`，2 ≤ F ≤ 4096，1 ≤ `max_delay` < F。普通模式的 `action_shape` 可以有不同的帧数。
- `rtc_response_includes_prefix=true`，前缀字段、延迟字段、延迟单位和坐标系字符串须精确匹配。使用世界坐标时 `rtc_prefix_frame` 改为 `world`。自定义动作宽度时把 `rtc_committed_prefix` 中的 48 替换为实际宽度。
- 客户端配置 `P=rtc_prefix_steps`、`E=rtc_execution_steps`。必须满足 0 ≤ P ≤ `max_delay`、E ≥ 1、P + E ≤ F。默认 P=6、E=15。当前缀长度为 D 时，客户端最多接收 P + E − D 个新目标。

| 位置 | 字段 | 要求 |
| --- | --- | --- |
| 请求 | `rtc`、`delay` | `true` 和整数 D，单位为模型采样帧。RTC 请求没有 `fps` 键 |
| 请求 | `anchor_action` | `[1,1,A]`，当前参考身体和采样的手部状态，按本次请求坐标系编码 |
| 请求 | `actions_prefix` | D > 0 时为 `[1,D,A]`，D = 0 时省略。已转换到本次请求坐标系 |
| 响应 | `data.actions` | `[1,F,A]`，包括前 D 帧。前缀逐元素原样复制，绝对误差不超过 `1e-4` |
| 响应 | `data.fps`、`data.delay` | 标量，分别等于握手采样率与本次 D |
| 响应 | `data.time_offsets_s` | 形状 `[F]` 的小端 float32 数组，按第 5 节编码。第 i 项为 `(i+1)/fps`，从 i=0 计，误差不超过 `1e-6` 秒 |

首个请求通常为 D=0。后续模型应在已承诺的前缀上继续生成，保留前缀在响应中的位置。客户端只安装新目标，前缀不会被重复执行。前缀和锚点使用本次请求坐标系，`reference_history` 的根姿态始终使用世界坐标。返回太迟时即使报文正确，播放队列也可能丢弃结果。观察 `deadline_misses` 和 `latency_ms`。

## 7. 换成自己的输入输出

示例把默认 G1 改为只用 29 个身体关节位置的模型。下面是完整的仿真 YAML，保存到 Sim2Real 仓库的 `configs/local/g1/inference/body_world.yaml` 后即可选择。模型需按 36 维动作返回。示例服务的默认 `predict()`、`infer()` 和自测数据仍对应 88/48，换模型时要一并调整。

```yaml
schema_version: 1
robot: g1
protocol: sim2real_g1_vla_v1
allowed_targets: [simulator]
host: 127.0.0.1
port: 10093
timeout_s: 30
max_age_s: 0.3
max_skew_s: 0.2
state_format: robot_state
state_topic: /sim/robot/state
enable_rtc: false
io:
  representation: body_world_v1
  root_frame: world
  hands: none
  images: []
  instruction: false
  history: 0
  inputs: [body.joint_pos]
  outputs: [root.position, root.orientation, body.joint_pos]
```

服务端可从示例声明生成对应的普通模式 metadata。此例保留身体关节顺序，输出依次为世界位置、世界 WXYZ、目标关节角。在 `server.py` 中用下面的 `meta` 替换原有 `META` 内容，同时把 `infer` 换成下方的无图像版本。

```python
import json
from pathlib import Path

meta = json.loads(Path(__file__).with_name("metadata.json").read_text())
for key in list(meta):
    if key.startswith(("rtc", "image_")) or key in ("future_len", "max_delay", "reference_history_len"):
        del meta[key]
meta.update(action_representation="body_world_v1", stat_key="0_body_world_v1",
            state_dim=29, state_layout=["q29"], hand_joint_names=[[], []],
            action_shape=[1, 30, 36], action_layout=["world_xyz3", "world_wxyz4", "q29"])
```

以下函数沿用 `server.py` 的 `tensor()` 和 `array()`。和默认示例一样，它只用于仿真收发验证。

```python
META = meta

def infer(p):
    q = tensor(p, "state", (1, 1, 29))[0, 0]
    pose = np.concatenate(([0, 0, .7570216, 1, 0, 0, 0], q))
    return {"actions": array(np.tile(pose, (1, 30, 1)))}
```

### 自定义手和顺序

`io.hands` 用注册的手部 ID、`attached`、`none` 或显式关节列表。模型使用左侧两轴、右侧一轴时，以下片段可替换上例中的手部定义和输入输出列表。关节名必须与设备注册信息一致。

```yaml
  hands: {left: [spread, bend], right: [grip]}
  missing_hands: reject
  inputs: [body.joint_pos, right_hand.joint_pos, left_hand.joint_vel]
  outputs: [left_hand.joint_pos, root.position, body.joint_pos, right_hand.joint_pos, root.orientation]
```

对应 `hand_joint_names=[["spread","bend"],["grip"]]`、`state_dim=32`、`state_layout=["q29","right_q1","left_dq2"]`、`action_shape=[1,30,39]` 和 `action_layout=["left_q2","world_xyz3","q29","right_q1","world_wxyz4"]`。换模型也应更新表示名和统计量标识。

- `io.inputs` 和 `io.outputs` 的列表顺序就是线上顺序。字段名按第 4、5 节的布局名拼接实际维度，例如 `body.joint_vel` 对应 `dq29`，`left_hand.joint_vel` 对应 `left_dq2`。每个列表内部不可重复。输出必须包含完整身体关节、根位置和根四元数。
- 按名称重排需要同一侧关节集合完整且唯一。不同手型之间的抓取语义转换、降维或 IK 需要在模型适配代码中实现。单侧手只列实际需要的字段和关节，另一侧在 metadata 中写空列表。
- `missing_hands` 默认 `reject`。只有模型允许缺侧输入时才选 `zeros`，并指定明确的模型手部布局。已装侧数据过期时客户端仍等待有效观测。已装侧没有动作输出时保持采样位置。
- `io.body_joints` 是模型所需的完整身体顺序。顶层 `joint_names`、`asset`、`hand_id` 用于限制可用的硬件装配。省略整个 `io` 时旧配置会回退到已安装的默认模型布局。

## 8. 接回工作台

1. 在 Sim2Real 仓库根目录，先复制 `configs/robots/g1/inference/simulator.yaml` 到 `configs/local/g1/inference/my_model.yaml`，保留 `allowed_targets: [simulator]`。同名本机配置优先。用数字 IP 和独立端口，`host` 不含 `ws://`、路径或端口。示例服务仅监听本机回环，跨机部署需让客户端能访问模型服务地址。
2. 在工作台选仿真、G1 装配、Inference 和对应策略文件。核对并保存 IP、端口、RTC 开关和步数。工作台会按装配、目标和文件名保存设置，已保存值优先于 YAML 中的连接设置。首次联调建议关闭 RTC。
3. 确保仿真身体状态、模型需要的相机和实际安装的手部数据正在发布。默认配置中头部图像是必需输入，缺少图像时客户端不会发出第一个请求。默认最大观测年龄为 300 ms，时间差不超过 200 ms。
4. 启动仿真 Reference。查看工作台 `GET /api/status` 的 `reference_status.vla`。确认 `state_dim`、`action_dim`，连续观察 `requests`、`completed` 增长，检查 `error` 和实际发布的参考。再开启 RTC，检查非零 `delay` 和迟到计数。

以下命令在仓库根目录执行，检查已安装客户端和随仓库提供的普通模式配置。测试自己的配置时替换 `--vla-config` 路径。此命令不联网，也不发布参考。

```bash
scripts/reference.sh --target simulator --robot g1 --body-only \
  --initial-mode vla --retarget-config configs/robots/g1/retarget/gmr.json \
  --vla-config configs/robots/g1/inference/simulator.yaml \
  --vla-host 127.0.0.1 --vla-port 10093 --vla-rtc 0 \
  --no-viewer --no-voice-prompts --check
```

## 9. 常见故障

| 现象 | 优先排查 |
| --- | --- |
| `requests=0` | 检查是否已进入 Inference、是否暂停、身体与首路图像是否新鲜、手部话题是否齐全。仿真 `RobotState.source_kind` 应为 `simulator` |
| 有连接，只有 metadata | 查看客户端 `error`。首轮等待参考历史属正常现象。持续等待时检查声明长度、发布间隔、相机时间戳和服务端是否误把握手后断开当成错误 |
| `Missing server field` 或 `Incompatible VLA metadata` | 检查模式、`stat_key`、类型和单位。普通模式必须给出 `action_shape`，RTC 读取 `rtc_action_shape` |
| `VLA field order mismatch` | 比较四个有序列表，尤其注意左右手顺序、字段后缀维度和缺侧空列表 |
| `Unsupported VLA camera order` | 对照 `io.images`，按连续前缀声明 `image_keys` |
| `Unexpected float32 array shape or dtype` | 检查小端 `<f4`、批量轴、帧数及 MessagePack BIN 字节数 |
| `RTC server changed the committed prefix` | 从本次请求直接复制前 D 帧，检查所有通道，避免重复坐标转换和四元数变号 |
| 已完成推理但不连续 | 查看 `deadline_misses`、`queued`、`latency_ms`、采样率和前缀长度。普通模式会播完整段后再请求下一段 |

如需逐字段核对，配置解析见 `src/core/description/src/vla_layout.cpp`。在 `src/motion/reference/src/adapters/` 下，收发与握手对应 `vla_worker.cpp`，坐标转换对应 `vla_core.cpp`，RTC 队列对应 `vla_rtc.cpp`。
