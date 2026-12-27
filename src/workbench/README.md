# Sim2real Workbench

工作台负责发现已安装模块、选择运行配置、管理任务和采集。动作求解由 [Reference](../motion/reference/README.md) 完成，控制状态与保护由 [WBC](../control/wbc/README.md) 负责。

从仓库根目录运行下列命令，在 [localhost:8090](http://127.0.0.1:8090) 打开网页。

```bash
./install.sh preview
./scripts/services/workbench.sh --preset preview --preflight --json
./scripts/services/workbench.sh --host 127.0.0.1 --port 8090 --preset preview
```

服务不提供登录验证。绑定其他网卡前，请确认访问范围受控。服务启动、设备排查和只读检查见[运行说明](../../docs/operations.md)。

默认状态目录为 `$XDG_STATE_HOME/sim2real/workbench`，未设置 `XDG_STATE_HOME` 时使用
`~/.local/state/sim2real/workbench`。多份安装共用同一账号时，可以在 `configs/local/runtime.env` 设置独立的
`SIM2REAL_WORKBENCH_STATE_DIR`，隔离任务记录、界面选择和服务锁。显式 `--state-dir` 优先。
这不会改变 WBC 禁用标记的路径。切换安装前先确认旧的分离任务已经退出。

## 仿真预设与预检

初次安装执行 `./install.sh preview`，需要原生算法时执行 `./install.sh simulation`。
`./scripts/services/workbench.sh --preset NAME` 从 [示例预设](examples/g1/presets.json) 选择初始组合。
缺少源码中的预设文件时，工作台读取安装包中的 `share/robot_workbench/examples/<robot>/presets.json`。
普通启动从 [robot.yaml](../../configs/robots/g1/robot.yaml) 读取输入和各模块默认值，合成文件与回放仅随示例加载。
每个预设的调整分别保存在 `<state-dir>/presets/<robot>/NAME`。预设固定为 G1 本体仿真，使用本机回环接口，默认 ROS 域为 37，忽略已有真机网卡与 ROS 域。可指定独立的 `SIM2REAL_SIM_DOMAIN_ID`（1 至 232）。
G1 默认只启用 PICO。接入[外部动捕设备](../motion/human_input/README.md#在工作台启用外部设备)时，在机型配置中启用 `body` 并重启工作台。工作台按来源能力启用网页控制。
生产实例保留原 `scripts/runtime.py`、装配和状态目录。不同实例仍需不同端口和 ROS 域。

| NAME | 默认来源 | `--preflight --json` 的检查范围 |
| --- | --- | --- |
| `preview` | MuJoCo 桌面场景 | 网页、仿真器、场景、相机预览 |
| `human-file` | 合成人体站姿 → GMR | 原生 Reference 与人体样例 |
| `replay` | 合成关节 → Planner | 原生 Reference 与回放文件，不加载 Retarget |
| `mimiclite` | 回放 → MimicLite | Reference、策略、模型校验及兼容性 |
| `teleop` | 本机 PICO → GMR → MimicLite | Reference、策略、模型校验及兼容性 |

未指定预设时默认检查完整采集配置。只提供仿真模型的外部机型可检查仿真资源。
未配置内置 Reference 的独立控制器可单独检查 WBC。此时动作参考需由外部提供。
外部机型只提供动作参考、未配置 WBC 时，预检报告的 `scope` 为 `reference`。
可用 `--reference-mode` 指定一次检查的来源。下例作用于已加载的机型，配置名来自可选文件列表。

```bash
./scripts/services/workbench.sh --preflight --json --target simulator --assembly demo_bot --reference-mode planner
./scripts/services/workbench.sh --preflight --json --target simulator --assembly demo_bot --reference-mode vla
```

命令行预检可用 `--actual-human-height 1.75` 指定身高，对应 `POST /api/preflight` 的 `height` 数值（米）。
还可加 `--planner-config <文件名>` 或 `--vla-config <文件名>` 指定配置。检查结果不覆盖网页的选择。
只读检查不启用硬件、不启动可控任务，也无法确认实时设备数据。
启动流程会在后台自动预检。通过后直接启动模块，失败时显示具体原因和处理建议，可展开查看 JSON 详情。
片段库默认显示任务名，展开任务名可查看完整保存路径。
`POST /api/preflight` 与 CLI 使用相同检查。进程发现来自安装目录，`GET /api/status` 提供
`capabilities`、`modules.*.reason`、`reference_backends`、`input_sources`、`input_capabilities`、`policy` 与 `catalog`。
`reference_node --describe` 报告可用的人体输入、重定向和规划后端，以及每种输入的就绪话题、控制方式和可选功能。
`wbc_node --describe` 报告已安装的控制后端和支持的机型。选择策略后，工作台读取带配置的报告，通过 `planner_backends` 核对规划器与跟踪策略是否兼容。
WBC 的 `--check --json` 返回版本、就绪状态、实时调度结果和结构化错误。
更换可选插件后重启 Workbench 以刷新已安装后端。
`--preset` 不能与单次检查的配置覆盖参数混用。

部署时保留 `install/`、`scripts/`、`configs/`、`.env`、原安装位置的 `.venv/` 和所需的本地模型。
预览可脱离 `src/` 和 `build/`。移动 Python 解释器路径后应在新位置重新安装。
工作台优先读取安装后的前端。自定义安装前缀可设置 `SIM2REAL_INSTALL_ROOT` 和 `SIM2REAL_WORKSPACE`。

## 添加外部机型

工作台与启动脚本使用同一个 `robot_description` 机型注册表。先加载工作区 `.env` 和可信机器人包的
`install/local_setup.bash`，再启动工作台。重启后可在顶栏选择新机型，修改装配前请停止活动模块。
顶栏的「机器人型号」只列出机型本身。手部菜单显示「无」和该机型所有[已安装装配](../core/description/README.md#身体与手部装配)。
切换手部会同步选择对应的参考资产、仿真模型与录制话题。装配各自保留配置，已有任务和旧存档继续使用原 ID。
驱动服务仍单独安装和启停。菜单列出的是装配声明，无法据此推断已连接设备。

`GET /api/status` 的 `robots` 返回机型 ID 与显示名称，`hand_options` 返回当前机型可选装配的 ID 和手部名称。
`assemblies` 继续提供完整装配表，`POST /api/target` 仍使用 `assembly` 字段。例如 G1 无手时为 `g1`，
带 Revo2 时为 `g1_revo2`，两者的 `robot` 都是 `g1`。
也可以发送 `{"target":"simulator","robot":"demo_bot","hand_id":"two_axis"}`，`hand_id` 为 `none` 时选择无手。
若同时传 `assembly` 必须一致。命令行预检对应 `--target simulator --robot demo_bot --hand two_axis --preflight`。
`assembly`、`asset`、`driver`、`hand_id`、`hand_driver`、`body_joint_count` 和 `capabilities` 描述当前选择。
`capabilities.wbc` 指有可用程序和兼容配置，`capabilities.hardware_control` 指所选控制器也能发现
匹配的硬件适配器且策略支持真机目标。[外部 WBC](../control/wbc/README.md#外部策略接入真机)须显式授权。两者都不能证明实际连接、控制权或设备状态正常。

外部包可提供 `simulation_model`、`reference_config`、`retarget_config`、`planner_config`、`vla_config`、`wbc_config` 和 `voice_provider`。
配置文件相对该包的共享目录解析。浏览器只发送文件名，不能指定任意路径。
工作台根据已安装模块和匹配的配置提供启动入口。没有内置重定向时，可以单独启动仿真或控制器，
用[本机或机型录制配置](../../configs/README.md#采集方案)的 `targets` 选择目标，按 `profiles` 选择采集方案。生成的录制配置包含机器人 ID、
资产与关节顺序，防止用不兼容的机型续采。

## 选择参考与策略

[四类配置](../../configs/README.md#新增策略配置)采用文件名作为选择标识。工作台刷新状态时扫描目录、核对模块能力，读取文件内的 `workbench` 展示字段。修改显示名或新增配置无需重新构建前端。文件名、机型和装配信息会在选择和启动时复核。

`GET /api/status` 中的 `wbc_configs`、`planner_configs`、`retarget_configs`、`vla_configs` 是当前可选文件。对应元数据在 `catalog.policies`、`catalog.planner`、`catalog.retarget`、`catalog.inference`，每个文件名对应一个对象。模型可加载性由预检确认。

「参考方式」列出 Retarget、Planner、Hybrid、Inference，分别对应 API 的
`retarget`、`planner`、`retarget+planner`、`vla`。机型、输入、运行目标、已安装后端和当前进程共同决定可选项。
先选参考方式，再选该方式下的配置。Reference 未运行时，切换到 Hybrid 会优先恢复上一次兼容的重定向配置，
再尝试当前配置，最后按工作台的配置排序选取首个兼容项。切回 Retarget 时恢复该输入原来的选择。
Reference 运行期间只能切换到已加载模型支持的方式，切换方式不会更换模型。

Retarget 和 Hybrid 按当前求解器的 `retarget_height_mode` 同步显示「启动身高」和「当前任务」里的身高字段。
`optional` 可留空自动估计，`required` 需填写 1.00–2.40 米。选择 `none`、Planner 或 Inference 时隐藏字段，预检和启动均不传身高。
运行中编辑身高会在下次启动 Retarget 时生效。

- 在「控制器」下选择「控制配置」。一份配置定义可用策略和模式切换，例如 Humaniom-WBC 包含速度控制和参考跟踪。
- G1 使用 [GMR 和 MimicLite](../../configs/README.md#g1-全身控制) 作为默认组合。SONIC 和 Anchor 1 都跟踪动作参考。
- Retarget 和 Hybrid 按装配、目标及模式筛选可用来源。仅有一个时自动使用该来源，多个时显示「人体输入」。重定向配置按输入协议筛选。文件样例仅用于 G1 本体仿真。
- 本地 Planner 只列出目标允许且后端已安装的配置。`planner_only` 回放由 Reference 运行，切换来源前先停止回放。Hybrid 需要关节参考、支持混合模式的人体输入和 G1 重定向后端及启用 `allow_hybrid` 的 Planner。真机还要显式启用 `allow_hybrid_robot`。
- Inference 的「上层策略」列出所有兼容的推理配置。内置客户端从所选文件读取地址、指令和 RTC 参数，保存时附带 `vla_config`，按装配、目标和文件名隔离设置。修改默认值后若已有保存值，以保存值为准。外部插件从自己的配置读取参数。
- 内置 `sim2real_g1_vla_v1` 通过模型 YAML 的 `io` 和当前硬件装配判断可用性。真机和仿真均支持无手装配。只有这个协议显示服务器和 RTC 设置。首次启用前按 [Reference 说明](../motion/reference/README.md)检查服务协议与观测话题。开发或自测服务端见 [Inference Server 接入指南](../motion/reference/examples/inference_server/README.md)。
- 内置推理指令可以留空，服务端会收到空字符串。保存推理配置、通过本机预检后即可启动流程，允许远端服务器稍后上线。Reference 收到有效观测后自行连接、校验并重试。未收到 PICO 首帧时也可切换到已配置的 Planner 或 Inference。
- 未提供 Retarget 的独立机型可以运行 Planner 或 VLA。Planner 使用 `--planner-only`，VLA 按机型包的 Reference 和推理配置运行。切换独立模式前先停止 Reference。
- 只注册本体时手部栏显示「无」。缺少匹配策略时「控制配置」栏显示「暂无可用配置」。工作台按机器人和目标分别保存选择。外部启动的任务仍由启动者管理。

更换模型、装配或输入前停止 Reference、WBC 和采集器。删除已保存的策略后需要重新选择，工作台不会自动改用另一个控制器。多个实例见[运行配置](../../configs/README.md#多机器人身体运行)。

### 选择预览画面

预览上方从左到右分别是单画面、画中画、双画中画、双画面、一主两副和四宫格。
双画中画把两个小窗叠在主画面上，一主两副将两个小窗放在独立区域。点副窗口的双箭头可与主画面互换。
单画面只显示主画面。点击画面标题可直接切换来源。手机默认单画面，点「展开配置」可更改参数。
浏览器按目标、机器人和场景记住画面来源、主副顺序和桌面布局。收起的窗口会释放连接。

桌面首次使用默认左右等宽分屏，已保存的布局优先。手机选择「双画面」时也会左右并排。
「MuJoCo」显示仿真实际状态，「Reference Motion」显示当前模式的参考动作。
预览控件由各个 Viewer 提供，窗口工具栏可重新载入画面或在新窗口打开。
多个窗口可以同时选择「相机预览」，只需运行一次相机预览模块。新窗口优先显示空闲视角，
也可以在画面左下角手动选择相同或不同的相机。浏览器按窗口记住选择，预览选择不会更改录制范围。
连接上限和名称配置见[多视角预览](../hardware/camera/README.md#多视角预览)。
新增相机时，让驱动在工作台相同的 ROS 2 域发布 `sensor_msgs/msg/CompressedImage`，
其中 `format` 含 JPEG 或 JPG，数据为 JPEG。无需编辑前端菜单。
仿真提供头部和跟随相机。已选话题停发时，手动选定的窗口会等待原相机恢复。

PICO SMPL 是独立的人体预览，所有机型都可以使用。安装查看器及人体网格后，可在预览窗口或模块菜单启动。它不发布控制命令，也不会随采集流程自动启动。

## 界面语言

右上角的语言菜单显示地球图标、当前语言和下拉箭头。点击可选择「简体中文」或「English」。首次打开时按浏览器语言偏好选择，
没有匹配项时使用简体中文。选择保存在当前浏览器和工作台状态目录的 `language.json` 中。
同一浏览器的标签页和独立预览窗口同步切换。新页面读取工作台上一次保存的语言。
多台电脑共用一台机器人时，[语音服务](../hardware/voice/README.md)跟随最近一次选择。

切换语言不重载相机、Reference Motion、MuJoCo 或 PICO SMPL 画面，也不发送机器人或采集命令。
任务指令、文件路径、ROS 话题、配置文件名与原始日志保持原文。第三方模块返回的未知消息保留原文。

## 从工作台采集

工作台右上角可选择机器人和运行目标。橙色标签表示真机。悬停、键盘聚焦或点按分组旁的信息图标可查看说明。锁图标解释配置锁定原因，点「保持」可查看参考输入状态。顶部圆点表示工作台连接状态。断线时操作按钮禁用，右栏不显示自动提醒。启动检查失败和运行错误显示在工作区上方。点画面下方的模块查看运行状态、日志或启停模块，右上角的网格按钮打开全部模块。

1. **选择配置**。先确认右上角目标和装配，再选择 WBC、参考方式、人体输入及仿真场景。
   在「数据采集 → 采集配置」选择[录制范围](../../configs/robots/g1/recorder.yaml)。默认采集沿用当前装配的录制模板。
   「不录相机」保留其他话题，适合只需原始运动数据的任务。当前 LeRobot 转换需要头部图像。
   配置按装配和目标记忆，采集器运行期间锁定。续采时需与原任务的有效录制配置兼容。
2. **启动模块**。点「当前任务」下的任务名可设置采集目录和目标段数。任务已设置时，点「启动流程」会校验目录并直接启动模块。尚未设置任务或设置需要修正时才会打开任务窗口。
   采集结束后再次启动会沿用原目录续采，达到目标段数时需先提高目标或新建任务。要新建任务，点任务名取消勾选「续采已有文件夹」，填写任务名和指令，核对「保存到」的完整路径。
   仿真先启动 MuJoCo，随后依次启动
   Reference、相机预览、WBC 和采集器。检查预览与 WBC 状态，按需要完成校准、站立和模式切换。
3. **分段录制**。底栏右侧固定显示流程控制，中间是录制控制。采集器就绪后点「开始本段」，完成后点「停止并保存」。点垃圾桶会立即丢弃正在录制的片段，无需二次确认。删除片段库中已保存的片段仍需确认。
   等待保存完成再录下一段。录制期间，「Reset 仿真」及预览中的「Reset sim」均不可用。
   运行中的模式接管仍通过参考方式选择器操作。
4. **结束采集**。点底栏「停止流程」，等待采集器收尾和本工作台启动的模块退出。只需停止采集器时，在「模块」中选择采集器并点停止。外部模块由原终端管理。
5. **检查片段**。右侧「数据采集」下方的「片段库」按从新到旧的顺序列出片段。在片段列表内独立滚动，上方配置和预览保持原位。窄屏可下滑到预览下方，点底栏「片段库」可回到最新片段。
   点片段行展开保存路径和校验详情。点行尾「⋯」可校验或删除单条片段，点「批量校验」可回读所有片段的 MCAP。
   「已保存」表示已落盘。「信号校验通过」表示消息计数与清单一致、话题类型和编码匹配、必需信号有消息。
   展开结果可查看路径、各话题消息数和缺项。缺少可选信号不影响通过。结果仅保留在当前列表，切换目录或刷新后可重新校验。
6. **转换数据**。安装[数据集工具](../data/dataset_tools/README.md)后，在「片段库」点「转换」，选择已结束且有已保存片段的任务。
   默认勾选全部已保存片段。按需取消勾选，或先取消全选再选个别片段。切换采集任务后重新全选。
   选择[转换配置](../../configs/README.md#转换配置)。Prompt 默认沿用任务指令，修改只影响本次数据集，留空恢复原指令。
   旧任务缺少采集指令时需要补充数据集名称和 Prompt。
   「目标目录」显示最终数据集位置，点「更改」选择或新建存放数据集的父目录。
   点「后台运行」关闭进度窗口，点片段库中的「正在转换」可再打开。进度按所选原始片段计算。
   每个原始片段可能按控制状态及有效信号分成多个训练片段，完成时显示实际导出片段数及帧数。
   更改选段、配置或 Prompt 再次转换时，请选择新的目标目录。
   使用自选目录时，数据集写入 `<目标目录>/<任务名>`，报告写入同级的 `<任务名>.archive/conversion_report.json`。
   沿用默认目录时，数据集和报告分别位于 `data/teleoperation_data/lerobot/<任务名>` 和
   `data/teleoperation_data/lerobot_archives/<任务名>`。原始数据保留，同名结果不会被覆盖。

启动中断时，页面标明失败模块。「查看日志」打开该模块的输出。处理原因后在当前页面点
「继续启动」，沿用已确认的任务设置，重新核对状态并跳过仍在运行的模块。
若请求结果未确认，先点「重试请求」确认原请求。更换目标或配置后需重新确认启动。

## 预检失败与日志

缺少模型时核对报告中的本机路径与[模型清单](../control/wbc/scripts/README.md)。若实际输入与配置不匹配，检查 `reference_backends`、`planner_configs`、`hybrid_retarget_configs`、`hybrid_planner_configs` 及 `policy.reference_state`。检查失败不会启动控制器。真机调度问题见[实时调度预检](../../docs/operations.md#真机实时调度预检)。

## 开发与验证

后端入口在 `src/workbench.cpp`。修改模块或工作流时可按以下职责定位。

| 功能 | 主要源码 |
| --- | --- |
| 读取模块报告、匹配配置、预检 | `discovery.cpp`、`profiles.cpp`、`preflight.cpp` |
| 组装任务参数、子进程与日志 | `tasks.cpp`、`runner.cpp` |
| 模式切换、控制命令与 ROS 就绪检查 | `motion.cpp`、`ros_links.cpp` |
| 采集、片段操作和导出 | `collections.cpp` |
| 状态快照、API 路由、HTTP 与查看器代理 | `status.cpp`、`server.cpp`、`http.cpp`、`viewer.cpp` |

如果只安装了 `./install.sh preview --tests`，可先运行以下测试。它们使用临时工作区和模拟模块，覆盖进程管理、预览归属、状态缓存、可选后端缺失、自定义输入与规划器、模型缺失和组件替换，无需连接设备。

```bash
source .env
ctest --test-dir build/robot_workbench --output-on-failure \
  -R '^workbench_(viewer_cache|module_capabilities|status_cache|runner)$'
```

前端在 `frontend/`。使用 Node.js 22 安装依赖并运行前端测试。更新后重新构建并安装 ROS 包，确保工作台读到新的前端文件。

界面用 `react-i18next` 按功能读取 `frontend/src/i18n/{zh-CN,en}/` 中的语言文件。
增加界面文字时，两种语言使用相同的键和插值参数。选择值、模块 ID 与控制命令始终使用原始标识。
模块状态优先通过 `reason_code`、`viewer_code` 查找 `backend.json`，同时保留原有的文字字段。
相机和 Viser 由 `i18n/viewers.ts` 对接，只翻译 `viewers.json` 中声明的界面文字和动态模板。
新增预览控件时，可用 `npm test -- language.spec.ts` 检查切换语言时的连接、输入和录制状态。

```bash
(cd src/workbench/frontend && npm ci && npm run build && npm test)
./install.sh simulation --tests
source .env
ctest --test-dir build/robot_workbench --output-on-failure
.venv/bin/python src/workbench/test/installed_preview_test.py
.venv/bin/python src/workbench/test/presets_test.py
```

需要模型和硬件包的完整集成测试请在独立工作区运行。端口、通信域和测试要求见[开发约定](../../docs/development.md)。
