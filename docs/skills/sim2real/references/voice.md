# 语音服务

## 配置语音

1. [统一语音服务](../../../../src/hardware/voice/README.md)按用户运行。[启动脚本](../../../../scripts/services/voice.sh)按 `SIM2REAL_ROBOT` 选择 `configs/local/<robot>/voice/voice.yaml`。仿真预设禁用该服务。按[模板](../../../../configs/robots/g1/services/voice.yaml.example)设置 `driver: profile` 使用机型的 `voice_provider`，或直接指定 `包名/可执行文件`。
2. 用 `python3 scripts/robot.py describe "$robot" --field voice_provider` 核对机型默认程序。显式驱动按服务的 `AMENT_PREFIX_PATH` 查 `lib/<包名>/<程序>`。`driver_config` 相对服务配置文件解析，省略时先查同目录 `voice-<程序>.yaml`，再查提供方安装模板。网络、音色等厂商参数留在驱动配置。
3. `queue_limit` 取 1–256 的整数。启动、应答超时及重试间隔以秒计，大于 0 且最多 120。核对 Workbench 状态目录中的 `language.json` 和服务使用的 `--language-file` 指向同一文件。

预检执行 `scripts/services/voice.sh --check`，核对返回的机型、程序、配置路径和语言。该检查不会连接设备。宇树驱动另可用 `ros2 run robot_unitree unitree_voice --check --config configs/local/g1/voice/voice-unitree_voice.yaml` 解析[驱动文件](../../../../src/hardware/unitree/services/voice/voice-unitree_voice.yaml.example)。`interface` 取 `runtime` 或网卡名，`domain_id` 与设备一致，`timeout_s` 控制 RPC 等待，`speakers` 按固件支持的音色 ID 分别设置。

## 仿真和真机输出

- 接入新机型时核对机型能力声明、语音驱动构建选项、安装产物和本机服务配置。普通 Workbench 的仿真与真机默认共用该机型的语音服务。G1 由机身发声。演示预设默认静音。
- 单独静音仿真时，在 `configs/local/<robot>/runtime.env` 设置 `SIM2REAL_SIM_VOICE_SOCKET=off`。使用另一驱动时，将此值设置为另一个服务的 Unix 套接字绝对路径，独立启动的服务须将 `SIM2REAL_VOICE_SOCKET` 指向该地址并读取相同的 `language.json`。更新后在空闲时重启 Workbench。
- G1 的 `configs/local/g1/voice/voice-unitree_voice.yaml` 对照[官方示例](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/audio/g1_audio_client_example.cpp#L99-L109)设置 `speakers: {zh-CN: 0, en: 1}`。旧配置需单独核对。预检后只重启 `sim2real-voice.service`。
- 听到异常发音时，对比状态中的 `language` 和 `last_sent.language`、`last_sent.text`。前者是当前选择，后两个字段对应最近一次驱动确认的文案。若文案正确，检查驱动音色、设备音量和固件。仿真测试可用独立套接字和[文本驱动](../../../../src/hardware/examples/demo_bot/demo_voice)验证，避免向机身发声。

## 扩展和验收

常规部署只检查握手、状态和只读音量。现场明确授权试听后，才可向语音队列提交一次 `voice.test`，核对 `last_sent.event`、`failures` 和实际听感。禁止用虚假的控制模式、采集或高温事件试音。

- 新驱动按 [voice_node](../../../../src/hardware/voice/voice_node) 的 `--stream` 协议工作，可接收 `--config`。就绪后输出 `READY`，逐行读取带 `language` 和 `text` 的 JSON，提交后输出 `OK` 并刷新。诊断写标准错误。
- 新播报由[公共客户端](../../../../src/core/common/include/common/voice.hpp)提交事件，在[事件表](../../../../src/hardware/voice/events.yaml)配置优先级、有效期、可选替换组及按 `zh-CN`、`en` 排列的文案。参数名与两种语言保持一致。多来源事件在组中设 `scope: source`，发送时带 `args.source`。清除事件也须带相同的来源 ID，避免取消其他来源的告警。
- `./install.sh voice` 构建服务，驱动单独安装。先参考[模拟测试](../../../../src/hardware/voice/test/service_test.py)验证双语、过期、队列和异常恢复。`ready` 表示握手成功，`sent` 表示驱动确认提交，扬声器实际出声需另验。上线后检查 `sim2real-voice.service` 日志及套接字同名 `.json` 的 `ready`、`language`、`sent`、`dropped` 和 `failures`。客户端与服务须共用 `SIM2REAL_VOICE_SOCKET` 或默认用户运行目录下的 `sim2real-voice.sock`。
