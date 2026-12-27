# 项目级脚本

从仓库根目录执行命令。按需构建见[安装组合](../docs/development.md#按需安装)，设备参数见[本机初始化](../configs/README.md#本机初始化)。

| 用途 | 入口 |
| --- | --- |
| 初始化 | `init_local_configs.sh` 只补缺失的本机配置，`.env` 引用 `load_runtime_env.sh` |
| 工作台与服务 | [services/](services/README.md) 管理设备启动脚本和 systemd 服务 |
| 多机器人实例 | `runtime.py` 组合机器人、ROS 域、端口和模块，支持 `--dry-run` |
| 生成参考 | [reference.sh](reference.sh) 启动统一的 [Reference](../src/motion/reference/README.md) 进程 |
| 全身控制 | `simulator_wbc.sh` 只接仿真。真机入口 `wbc.sh` 的参数和保护见 [WBC](../src/control/wbc/README.md) |
| 导出及传输 | [collection/](collection/) 组织转换与传输，格式和查看工具由 [Dataset Tools](../src/data/dataset_tools/README.md) 提供 |
| 源码归档 | `python3 scripts/source_archive.py` 从提交生成压缩包和校验清单，发布前见[第三方清单](../THIRD_PARTY.md) |
| 验证 | [test/](test/) 包含安装组合、服务和环境加载测试 |

下列命令只检查装配和模型，均不启动控制。

```bash
.venv/bin/python scripts/runtime.py --config configs/robots/g1/robot.yaml --dry-run workbench
./scripts/reference.sh --target simulator --body-only --initial-mode retarget --retarget-config configs/robots/g1/retarget/gmr.json --check
./scripts/reference.sh --target simulator --body-only --initial-mode planner --planner-only --planner-config src/motion/planner/examples/g1/replay.yaml --check
```

新增算法、模型导入和设备专用工具放在所属模块。参考 [WBC 模型工具](../src/control/wbc/scripts/README.md)、[相机](../src/hardware/camera/README.md)和 [XR](../src/hardware/pico/xr_service/build.sh)。
