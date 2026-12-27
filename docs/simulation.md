# 仿真与录制

## 无权重预览

先按[环境准备](development.md#安装基础环境)安装 Ubuntu 22.04 上的系统依赖、ROS 2 Humble、Python 3.10、uv 和 Node.js 22。进入仓库根目录运行以下命令。

```bash
./install.sh preview
./scripts/services/workbench.sh --preset preview --host 127.0.0.1 --port 8090
```

打开 [工作台](http://127.0.0.1:8090)，点击 **运行 MuJoCo 仿真**，再点击 **运行 相机预览**。看到 G1 和仿真相机画面即表示预览成功。退出前先在网页停止模块，再回到终端按 Ctrl+C。

在同一端口切换预设前，先停止模块并关闭前一个工作台。以下命令从仓库根目录执行。

## 验证参考动作

```bash
./install.sh simulation
./scripts/services/workbench.sh --preset human-file --preflight --json
./scripts/services/workbench.sh --preset replay --preflight --json
```

移除 `--preflight --json` 即可进入对应工作台，在模块页单独启动动作参考。
`human-file` 使用人体站姿与 GMR，`replay` 直接读取具名机器人关节，二者均不需要策略权重。
[示例预设](../src/workbench/examples/g1/presets.json)只在显式选择时加载。普通 Workbench 使用[机型配置](../configs/README.md#选择模块)。

## 准备控制器

按[模型指南](../src/control/wbc/scripts/README.md)准备 Velocity 和 MimicLite。若使用其他策略，按配置核对输入和装配。以下录制示例使用 G1 本体、MimicLite 和 PICO。

## 录制第一段

完成 `simulation` 安装和模型准备后，在新终端预检。检查只读取配置和加载资源。

```bash
./scripts/services/workbench.sh --preset mimiclite --preflight --json
```

**没有头显时**，先用合成参考验证 WBC 与 MuJoCo。停止已运行的仿真流程，在上述终端执行下列命令。看到 `fixstand`、`velocity` 和 `mimiclite` 表示完成了站立、速度控制和动作跟踪切换。此测试不会保存采集片段。

```bash
source .env
.venv/bin/python src/control/wbc/test/native_sim_runtime.py --body-only --assert-upright --free-root \
  --wbc-config configs/robots/g1/wbc/mimiclite_v1_1.yaml --sonic-hold-s 3
```

**已有实时输入时**，先用 `./scripts/services/workbench.sh --preset teleop` 打开工作台。将 `SIM2REAL_SIM_DOMAIN_ID` 设为与本机仿真输入发布者一致的独立 ROS 域，预设只接收回环网卡上的本机输入。截图使用仿真与合成的 PICO 输入，任务日期和目录为示例。使用头显时先完成 [XR 接入](deployment.md#构建-pico-接收器)，确认工作台和接收服务使用同一 ROS 域及网卡。

1. 选择 **仿真 → G1**，核对 **Retarget → gmr.json（GMR）** 与 **WBC → mimiclite_v1_1.yaml**。点击 **启动流程**，填写任务名、指令和段数，等五个模块就绪。
2. 按工作台操作指南完成校准，在仿真中进入 **站立准备 → 速度控制 → 参考跟踪**。确认机器人在跟随动作后点 **开始本段**。
3. 点 **停止并保存 → 片段库 → 校验**。检查必需信号，完成后点 **停止流程**。关闭网页会保留运行中的模块。

**信号齐全也可能导出零帧。** [默认导出配置](../configs/robots/g1/export.yaml)会过滤阻尼、站立准备、速度控制和暂停区间。请录到有效的参考跟踪动作，导出后核对 `conversion_report.json` 中每段的 `selected_frames`。

[本地导出与回放 G1 仿真片段](operations.md#本地导出与回放-g1-仿真片段) · [采集与回读](../src/data/recorder/README.md)
