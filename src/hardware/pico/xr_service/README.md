# PICO XR 接收服务

此服务通过 Qt、gRPC 和 ROS 2 接收 PICO 数据，发布 `/pico/body_raw` 和
`/pico/controllers`。仓库保留 ROS 桥、[补丁](patches/)、[许可和固定版本清单](vendor/)。
上游源码独立存放，构建过程按清单核对 SHA-256，只复制列出的源文件到构建目录。
设备发现线程每 500 ms 广播一次接收地址，网卡枚举与接收 PICO 数据的 TCP 事件循环独立。

TCP 线程收到完整设备状态帧后，直接记录主机时间并投递给 ROS 发布线程。原有 SDK 消息仍走 Qt 事件循环。
Linux 支持 `TCP_QUICKACK` 时每次读取后请求及时确认。接收队列按顺序保留手柄按钮事件，
最新人体帧由 Retarget 在求解前选择。诊断中的 `rx_gap_ms` 统计完整 TCP 状态帧的到达间隔，
`queue_wait_ms` 和 `decode_publish_ms` 分别表示等待发布线程和解码发布用时。

在工作区根目录执行。需要 ROS 2 Humble、C++17、CMake 3.20+、Qt 6
（Core、Network、Core5Compat）、gRPC、Protobuf 和 patch。
可通过 `XR_QT_PREFIX` 和 `XR_GRPC_PREFIX` 指定依赖前缀。

```bash
./install.sh minimal
source .env
export XR_TOOLKIT_ROOT="$PWD/out/deps/XRoboToolkit-PC-Service"
git clone --no-checkout https://github.com/XR-Robotics/XRoboToolkit-PC-Service.git "$XR_TOOLKIT_ROOT"
git -C "$XR_TOOLKIT_ROOT" checkout --detach d1b45d1f36a3b0f5edf4095e00397d9344c5bdc0
bash src/hardware/pico/xr_service/build.sh
python3 src/hardware/pico/xr_service/runtime.py check --match-source
bash scripts/services/xr.sh --check
```

已有上游源码时，设置 `XR_TOOLKIT_ROOT` 指向含 `RoboticsService/` 的目录即可跳过下载。
默认位置为 `out/deps/XRoboToolkit-PC-Service`。构建会在 `out/xr_service` 创建经过测试的本机版本。
运行中的服务保持原状态，启停与诊断见[服务说明](../../../../scripts/services/README.md)。

## 独立准备构建依赖

可从空目录准备一套独立前缀。建议在 ROS 和项目环境加载前执行。以下使用与接收器配套的 Qt 6.7.3 和 gRPC 1.66.0。上游 [gRPC C++](https://grpc.io/docs/languages/cpp/quickstart/) 需要其子模块，使用同一构建产生的 Protobuf 库、protoc 和 grpc_cpp_plugin。只有编译器和头文件的系统包可能缺少 `ProtobufConfig.cmake`。

如系统 CMake 较旧，用 `uv venv --python 3.10 out/deps/cmake-tools` 和 `uv pip install --python out/deps/cmake-tools/bin/python 'cmake>=3.24,<4'`，将 `$PWD/out/deps/cmake-tools/bin` 临时放到构建 PATH 最前。用 `command -v cmake` 确认。系统依赖由管理员安装。

```bash
sudo apt-get install ninja-build libssl-dev zlib1g-dev libpcre2-dev libdouble-conversion-dev \
  libglib2.0-dev libicu-dev libdbus-1-dev perl patch git curl xz-utils
deps="$PWD/out/deps"
mkdir -p "$deps"
export XR_QT_PREFIX="$deps/qt" XR_GRPC_PREFIX="$deps/grpc"
export CMAKE_BIN="$(command -v cmake)"
(
  set -eo pipefail
  cd "$deps"
  url=https://download.qt.io/archive/qt/6.7/6.7.3/submodules
  for module in qtbase qt5compat; do
    name=$module-everywhere-src-6.7.3
    curl -fsSLO "$url/$name.tar.xz"
    curl -fsSL "$url/$name.tar.xz.sha256" | sha256sum -c -
    tar -xf "$name.tar.xz"
    if [[ "$module" == qtbase ]]; then
      cmake -G Ninja -S "$name" -B "$module-build" -DCMAKE_INSTALL_PREFIX="$XR_QT_PREFIX" \
        -DCMAKE_BUILD_TYPE=Release -DQT_BUILD_TESTS=OFF -DQT_BUILD_EXAMPLES=OFF \
        -DFEATURE_gui=OFF -DFEATURE_widgets=OFF -DFEATURE_opengl=OFF
    else
      "$XR_QT_PREFIX/bin/qt-cmake" -G Ninja -S "$name" -B "$module-build" \
        -DCMAKE_BUILD_TYPE=Release -DQT_BUILD_TESTS=OFF -DQT_BUILD_EXAMPLES=OFF
    fi
    cmake --build "$module-build" --parallel 2
    cmake --install "$module-build"
  done
)
```

```bash
(
  set -e
  cd "$deps"
  git clone --depth 1 --branch v1.66.0 --recurse-submodules --shallow-submodules \
    https://github.com/grpc/grpc.git grpc-src
  test "$(git -C grpc-src rev-parse HEAD)" = 13cecab1c4f45902197a9f8fe4e787eb9c4d4db1
  cmake -G Ninja -S grpc-src -B grpc-build -DCMAKE_INSTALL_PREFIX="$XR_GRPC_PREFIX" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DgRPC_INSTALL=ON -DgRPC_BUILD_TESTS=OFF -DgRPC_SSL_PROVIDER=package -DgRPC_ZLIB_PROVIDER=package
  cmake --build grpc-build --parallel 2
  cmake --install grpc-build
)
```

重新打开构建终端时恢复 `XR_QT_PREFIX`、`XR_GRPC_PREFIX` 和 `CMAKE_BIN`。按本文开头的命令下载 XR 上游源码并运行构建测试。检查 `ldd out/xr_service/current/RoboticsServiceProcess` 没有缺库。独立 Qt 的 plugins 目录填入本机 `SIM2REAL_XR_QT_PLUGIN_PATH`。不要把工具链前缀添加到全局环境。

机器人侧无需 Unity 工程。头显侧使用已授权的兼容客户端。需要自己构建时先检查仓库的可选子模块地址及访问权限，再按客户端的 `Docs/generic-video_zh.md` 安装 APK。上线时分别核对 XR 输入和视频回传。
