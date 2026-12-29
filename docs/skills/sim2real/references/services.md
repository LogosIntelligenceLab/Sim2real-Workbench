# 常驻服务

首次安装或换机按[真机部署指南](../../../deployment.md)执行。更新单个设备时按下文核对归属和有效配置。

## 选择有效配置

用 `bash scripts/init_local_configs.sh camera hand` 只补相机和手部文件。可选 `runtime`、`camera`、`hand`、`video`、`voice`、`temperature`，始终保留已有参数。不带参数只补当前机型的所有声明项。新机型在 `configs/robots/<robot>/services/` 放入需要的服务模板，`drivers.json` 逐项列出相对于 `src/hardware/` 的驱动模板路径。参考 [G1 清单](../../../../configs/robots/g1/services/drivers.json)。使用 `--robot ID` 可指定初始化对象，切换系统服务需另外设置工作站选择。旧的平铺文件需连同相对路径引用的驱动文件放进对应服务目录，见[配置入口](../../../../configs/README.md#本机初始化)。

服务在加载 `.env` 后通过[公共选择器](../../../../scripts/services/config.sh)只读取 `configs/local/<robot>/<服务>/<名称>.yaml`。服务和文件名组合为 `camera/cameras`、`hand/hands`、`video/pico-video`、`voice/voice`、`temperature/temperature`。用[整机检查](bringup.md)的 `service_files` 核对命中的路径。切换工作站机型前逐项核对，避免误用旧机型的设备路径。切换工作台预览不会修改用户服务的环境。

## 确认归属

从[服务定义](../../../../scripts/services/systemd/)和 [Workbench](workbench.md) 的 `GET /api/status` 区分常驻进程、任务子进程和外部发布者。相机与手部用 `sim2real-camera@<ID>.service`、`sim2real-hand@<ID>.service`，其他单元按实际文件名。`module` 填安装脚本接受的模块名，`unit` 填完整单元名。

```bash
systemctl --user show "$unit" -p FragmentPath -p NeedDaemonReload -p UnitFileState -p ActiveState -p MainPID
readlink -f "$HOME/.local/libexec/sim2real/$module"
journalctl --user -u "$unit" -n 50 --no-pager
scripts/services/install.sh --dry-run "$module"
```

用户日志为空时，可用 `journalctl "_SYSTEMD_USER_UNIT=$unit" -n 50 --no-pager` 查有权读取的系统日志。
核对运行进程的实际安装前缀、所占端口、设备与启动链接。记录原启用及运行状态，避免与其他工作区、同一设备或话题的已有发布者冲突。

## 修改与应用

- 只改参数时进入所属模块检查。[相机](camera.md)、[手部](hand.md)按实例验证，[视频](video.md)、[XR](input.md)、[工作台](workbench.md)分别预检。[温度](temperature.md)和[语音](voice.md)按服务环境中的机型选提供方。
- 新服务按[安装约定](../../../../scripts/services/README.md)增加 `scripts/services/<模块>.sh`、用户单元和 `checks/<模块>.conf` 只读检查声明。安装和预检从单元定义发现服务。启动脚本按真实路径定位仓库，加载所需环境。实例用 `%i` 传入配置键。补充[安装测试](../../../../scripts/test/install_services_test.py)，覆盖重复安装和链接切换。
- 部署单元时执行 `scripts/services/install.sh "$module"` 更新链接并重载定义。已授权启动用 `systemctl --user start "$unit"`，确认需登录自动启动时再 `enable`。刷新在用实例前核对控制和采集依赖，`try-restart` 可避免启动原本停止的单元。
- 部署后检查 `systemctl --user status "$unit"`、日志、数据新鲜度及下游消费。失败时还原本次修改的配置、安装链接和原运行状态。
