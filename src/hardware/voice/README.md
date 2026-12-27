# 统一语音服务

一台工作站的当前用户运行一个 `sim2real-voice.service`，绑定服务环境的 `SIM2REAL_ROBOT`。
WBC、Reference、Retarget、Recorder 和温度监控只发事件。切换 Workbench 预览机型不会改动真机服务。
服务只处理匹配机型的消息。普通 Workbench 仿真和真机使用相同的语音接口。Reference、WBC 和 Recorder 默认共用当前语音服务，无需在机型描述中开启仿真播报。G1 的默认驱动通过机身扬声器播报。
显式 `--preset` 演示和 `SIM2REAL_SIM_PRESET=1` 继续静音。

在启动 Workbench 的环境或 `configs/local/<robot>/runtime.env` 设置 `SIM2REAL_SIM_VOICE_SOCKET`，重启 Workbench 后生效。
留空时沿用 `SIM2REAL_VOICE_SOCKET`，填 `off` 可将仿真静音，填绝对路径则只向指定的独立语音服务发送事件。该服务须使用相同的机型和语言文件，路径不可用时不会改用真机。
单独运行仿真 WBC 默认静音，使用 `scripts/simulator_wbc.sh --voice-prompts` 显式开启。

## 启用与检查

`./install.sh voice` 单独构建服务。`platform`、`unitree` 和 `full` 也包含它。驱动由其提供方安装。
加载外部驱动时，将安装前缀加入服务环境的 ament overlay。修改本机配置后重启语音服务即可。

```bash
scripts/init_local_configs.sh
scripts/services/install.sh --dry-run voice
scripts/services/install.sh voice
systemctl --user enable --now sim2real-voice.service
cat "${SIM2REAL_VOICE_SOCKET:-$XDG_RUNTIME_DIR/sim2real-voice.sock}.json"
journalctl --user -u sim2real-voice.service -n 30
```

- [启动脚本](../../../scripts/services/voice.sh)读取 `configs/local/<robot>/voice/voice.yaml`，初始化示例见 [voice.yaml](../../../configs/robots/g1/services/voice.yaml.example)。`driver: profile` 读取机型的 `voice_provider`。也可直接填写 `包名/程序名`，用于没有内置音频的机器人。
- `driver_config` 仅传给驱动。相对路径以服务配置所在目录为准。省略时先找同目录的 `voice-<程序名>.yaml`，再找提供方的 `share/<包名>/templates/voice-<程序名>.yaml.example`。两者都没有时不传 `--config`。
- [宇树模块](../unitree/services/voice/voice-unitree_voice.yaml.example)独立管理网卡、DDS 域、RPC 超时和中英文音色。[官方 G1 示例](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/audio/g1_audio_client_example.cpp#L99-L109)中中文使用 `0`，英文使用 `1`。旧设备配置按实际固件核对，更新模板不会覆盖本机文件。通用服务不加载任何厂商 SDK。
- 状态文件每半秒更新。`ready` 表示驱动握手成功，`sent` 表示驱动已确认提交。`last_sent` 记录最近一次确认的事件、语言、文本和单调时间，重启后清空。它们无法证明扬声器实际发声。`failures` 计入启动、应答超时和退出异常。`mono_ms` 是本机单调时钟，Workbench 忽略过期状态。
- Workbench 的 `GET /api/language` 和 `POST /api/language` 使用 `{"language":"zh-CN"}` 或 `{"language":"en"}`。服务在提交每条消息前读取 Workbench 状态目录中的 `language.json`。未选语言时默认中文。使用独立实例时，为两项服务设置一致的 `SIM2REAL_WORKBENCH_STATE_DIR`。

## 增加事件

```cpp
#include <common/voice.hpp>
robot::common::Voice voice(robot_id);
voice.notify("record.start", {{"count", 3}});
```

[公共客户端](../../core/common/include/common/voice.hpp)使用非阻塞 Unix 数据报。每条消息包含 `robot`、`event`、`args` 和单调时间戳 `mono_ms`，上限 2048 字节。
默认地址是 `$XDG_RUNTIME_DIR/sim2real-voice.sock`。测试和独立实例为所有进程设置同一 `SIM2REAL_VOICE_SOCKET`。
发送失败返回 false。服务恢复后原客户端可继续发送，无需重启业务进程。

在[事件表](events.yaml)配置中英文模板、数字参数、双语部件名、条件后缀、优先级与有效期。
同一组只保留最新状态，其他相同待播文本合并。队列满时先淘汰最低优先级的旧消息。
温度告警优先，解除事件取消待播告警。各监测模块负责阈值、传感器有效性和重复间隔。
已经交给设备的语音无法保证打断。驱动超时或退出后，服务重新拉起驱动，仅重试仍有效且未被替代的事件。

## 接入驱动

将程序安装到 `lib/<包名>/<程序名>`，接受 `--stream` 和可选的 `--config FILE`。
初始化后输出一行 `READY`。逐行读取 UTF-8 JSON，例如 `{"language":"en","text":"Episode saved."}`。
提交成功后输出一行 `OK`，每次响应均需刷新。诊断写标准错误。失败时退出，由服务接管恢复。
参考[离线文本驱动](../examples/demo_bot/demo_voice)和[服务测试](test/service_test.py)。
