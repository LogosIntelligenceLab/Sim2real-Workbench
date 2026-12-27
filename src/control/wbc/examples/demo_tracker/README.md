# 独立安装仿真跟踪策略

`demo_tracker` 演示从公共采样接口按当前机型的关节顺序采样目标，返回 PD 命令。它没有平衡或接触控制能力。本示例只开放仿真入口。自有策略接入真机需满足[真机准入条件](../../README.md#外部策略接入真机)。检查与运行会执行本地共享库中的原生代码，请仅在环境中加入可信包。

## 编译和验证

在已安装 `robot_wbc` 的工作区根目录运行。示例只依赖已安装的头文件和 CMake 目标，可复制到单独的 ament 工作区中构建。

```bash
source .env
cmake -S src/control/wbc/examples/demo_tracker -B out/demo_tracker/build \
  -DPython3_EXECUTABLE="$PWD/.venv/bin/python" \
  -DCMAKE_INSTALL_PREFIX="$PWD/out/demo_tracker/install"
cmake --build out/demo_tracker/build --target install
(cd out/demo_tracker/build && ctest --output-on-failure)
export AMENT_PREFIX_PATH="$PWD/out/demo_tracker/install:$AMENT_PREFIX_PATH"
scripts/simulator_wbc.sh --describe
```

`backends` 应包含 `demo_tracker`。退出这个 shell，或从 `AMENT_PREFIX_PATH` 移除该安装前缀，新启动的进程就不再发现该包。控制循环运行时不热插拔策略。

下面的集成测试使用全新的临时安装目录。无权重时覆盖动态加载、采样、切流、失流、卸载、配置发现与真机入口拒绝。有本地 Velocity 包时还通过实际节点运行离线策略预检，验证校验失败会阻止加载。

```bash
.venv/bin/python src/control/wbc/test/extension_test.py \
  --source src/control/wbc/examples/demo_tracker \
  --node "${SIM2REAL_INSTALL_ROOT:-$PWD/install}/robot_wbc/lib/robot_wbc/wbc_node"
```

## 使用配置

任意已注册机型都可以通过 `backend: demo_tracker` 选择此插件。测试使用 256 个关节的独立机型，检查实际加载和离线推理。

以下使用内置 G1 为例。在 `configs/robots/g1/wbc/` 下复制 `mimiclite_v1_1.yaml`。保留安全配置、启动流程和 Velocity。将 `policies.mimiclite` 替换为以下实例，设置 `flow.reference_policy: research_v1`，将 `flow.states.mimiclite` 重命名为 `follow`，并设置 `flow.states.follow.policy: research_v1`。同步将 `velocity.transitions` 中指向 `mimiclite` 的目标改为 `follow`。

```yaml
  research_v1:
    backend: demo_tracker
    role: tracking
    motion_backend: ros
    policy_config: ../../out/demo_tracker/install/share/demo_tracker/policy.yaml
```

使用 `scripts/simulator_wbc.sh --config FILE --check --json` 离线检查。完整的配置变换见 [extension_test.py](../../test/extension_test.py)。更改策略参数后在包内运行 `sha256sum policy.yaml > SHA256SUMS` 并重新安装。

## 实现自己的策略

- 使用宿主的 C++17 编译器、标准库和同一版本的 [SDK](../../include/wbc/policy_extension.hpp)。接口传递 C++ 对象，更新 SDK 后重新编译插件。包名就是后端 ID，使用小写字母、数字和下划线。通过 `ament_index_register_resource(robot_wbc_policy CONTENT "2")` 注册，将 `lib<包名>.so` 安装至 `lib/`。同名插件无法覆盖内置后端。
- 导出 `extern "C" wbc::Policy* sim2real_wbc_create_v2(const char*, wbc::ReferenceReader*, const wbc::PolicyLayout*)`。第一个参数是已校验的 YAML 路径，第二个参数是宿主管理的采样器，第三个参数提供机型 ID 和有序关节名。策略初始化时须拒绝与模型不兼容的布局，每个关节数组须显式使用该布局的尺寸。宿主先销毁返回的策略，再卸载动态库。额外模型文件及其校验由插件负责。
- `ReferenceReader::sample` 从当前时间减去 `delay_ms` 开始，以 20 ms 间隔填充调用方的世界坐标系帧数组。窗口不完整或缺帧间隔超过 100 ms 时返回失败。换流后 `generation` 改变，策略须清理历史或退出。样例拒绝在没有参考时切入，运行中失流通过 `abort_reason()` 请求公共状态机进入阻尼。
- 公共控制器使用 `default_position()`、`kp()`、`kd()` 进行站立和阻尼。每次 `step` 还应提供本次使用的参考根姿态 `safety_orientation()`，顺序为 wxyz。控制循环为 50 Hz，避免在回调内做磁盘或网络 I/O。仿真与实时性的实测仍需单独完成。
