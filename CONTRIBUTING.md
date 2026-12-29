# 参与 Sim2Real 开发

先看[项目结构](docs/architecture.md)和[开发约定](docs/development.md)，选择覆盖改动的最小安装组合。
Python 环境在工作区 `.venv`。构建与测试都从仓库根目录执行。安装脚本不自动启动任何进程。

```bash
./install.sh planner --tests
export SIM2REAL_ROBOT_INTERFACE=lo ROS_DOMAIN_ID=195
source .env
.venv/bin/python scripts/test/install_profile_test.py planner
```

## 选择接入位置

| 贡献 | 修改入口 | 验证重点 |
| --- | --- | --- |
| 人体来源 | [HumanSample](src/motion/human_input/include/human_input/sample.hpp)、[文件输入样例](src/motion/reference/examples/g1/human_standing.json) | 24 个具名关节、世界系、米、四元数、流与时间戳。采集配置明确原始话题与可选信号 |
| Retarget | [Retargeter](src/motion/retarget/include/retarget/retargeter.hpp) 和 [工厂](src/motion/retarget/src/factory.cpp) | 离线姿态、复位、输入缺失、校准、关节顺序、接管条件 |
| Planner | [Planner](src/motion/planner/include/planner/planner.hpp)、[后端表](src/motion/planner/src/config.cpp) | 候选时间、历史提交、过期、允许的目标和模式切换。先用合成轨迹回放 |
| WBC | [策略描述](src/control/wbc/include/wbc/policy_catalog.hpp)、[插件例子](src/control/wbc/examples/demo_tracker/README.md) | 策略实例、角色、后端及状态分别定义。测试过渡、保护、重入及失流 |
| 机型或硬件 | [机器人布局](src/core/description/include/robot_description/body.hpp)、[RobotIO](src/control/wbc/include/wbc/core.hpp) | 资产 ID、具名关节、电机映射、限位、读写和健康状态。仿真验证先行 |
| 外部 ROS 消费者 | [RobotReference 消息](src/core/interfaces/msg/RobotReference.msg) | 在独立前缀里编译，核对接口版本和帧序号 |

同一算法的新权重通常只增加模型清单、校验值与运行配置。若新增实现，在对应的工厂或插件注册处声明能力，
并用 `--describe` 核对。Web 模块列表、启动命令和 CLI 预检必须一致。展示信息由各模块维护，默认组合放在
[机型入口](configs/robots/g1/robot.yaml)。版本变更要写明旧消息、旧配置和已录制数据的兼容范围。

## 提交前

- 更新受影响模块的 README，写明依赖、输入输出、最小启动和停止方法、错误行为、测试命令。
- 在独立 ROS 域和未占用的端口跑回归。记录测试机型、安装组合、命令和未验证项。需要设备或模型的用例注明原因。
- 运行 `git diff --check`。本机参数留在 `configs/local/`，模型和来源信息留在 `checkpoints/`，日志、截图和临时报告放在 `out/`。
- 发布前按[源码包检查](THIRD_PARTY.md#发布候选包)核对文件。问题报告和截图请隐去设备编号、网络地址、个人路径、真实任务名和可识别的现场画面。示例优先用模拟数据。
- 引入第三方内容时更新[来源清单](THIRD_PARTY.md)，附版本、许可文件、原始来源和可复核的摘要。新增公开预设同时检查归档规则。
- 变更说明中给出用户可见行为与验证结果。新增自有代码遵循根目录 [Apache-2.0](LICENSE)，保留已有的独立许可和第三方声明。
