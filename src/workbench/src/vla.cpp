#include <robot_description/vla_layout.hpp>
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <thread>
#include "runner.hpp"
#include "workbench.hpp"

namespace wb {

std::string Workbench::selected_vla_config() const {
  if (overrides_.contains("vla_config")) return overrides_.at("vla_config").get<std::string>();
  return read_json(reference_selection_file()).value("vla_config", configured_profile("vla").filename().string());
}
std::string Workbench::vla_protocol(const std::string& name) const {
  const auto& layout = runtime_layout();
  if (!layout.vla) throw std::runtime_error("当前机型未配置 VLA");
  const auto path = checked_profile("vla", name);
  const auto cfg = YAML::LoadFile(path.string());
  const auto info = reference_info();
  const auto endpoint = info.value("vla_endpoint", Json::object());
  const auto client = endpoint.value("protocol", "");
  const auto protocol = cfg["protocol"].as<std::string>(client);
  const auto ids = info.value("vla_backends", Json::array());
  // The installed client declares the supported layout. Profiles can only narrow it.
  const auto hand_id = body_only() ? std::string{} : layout.hand_id;
  if ((cfg["robot"] && cfg["robot"].as<std::string>() != layout.robot) ||
      (cfg["asset"] && cfg["asset"].as<std::string>() != layout.reference_asset(!body_only())) ||
      (cfg["joint_names"] && cfg["joint_names"].as<std::vector<std::string>>() != layout.joints) ||
      (cfg["hand_id"] && cfg["hand_id"].as<std::string>() != hand_id))
    throw std::runtime_error("VLA 机型、关节顺序或手部不匹配");
  if (!client.empty() && protocol == client) {
    const auto target = sim_target() ? "simulator" : "robot";
    if (endpoint.value("configurable_io", false)) {
      robot::description::read_vla_layout(cfg, layout, body_only() ? nullptr : &robot::description::hand_layout(layout), target);
    } else {
      const auto hands = endpoint.at("hands");
      if (!hands.contains(target) || hands.at(target) != hand_id)
        throw std::runtime_error("已安装的 Reference 不支持当前装配");
    }
    const auto host = cfg["host"].as<std::string>("");
    const auto prefix = cfg["rtc_prefix_steps"].as<int>(6);
    const auto execution = cfg["rtc_execution_steps"].as<int>(15);
    in_addr ipv4{};
    in6_addr ipv6{};
    if ((inet_pton(AF_INET, host.c_str(), &ipv4) != 1 && inet_pton(AF_INET6, host.c_str(), &ipv6) != 1) ||
        prefix < 0 || prefix > 4095 || execution < 1 || execution > 4096 - prefix ||
        cfg["instruction"].as<std::string>("").size() > 4096)
      throw std::runtime_error("Invalid inference profile settings");
    if (cfg["enable_rtc"]) (void)cfg["enable_rtc"].as<bool>();
    if (!includes_value(ids, protocol) || endpoint.at("robot") != layout.robot ||
        !cfg["port"].as<unsigned short>(0))
      throw std::runtime_error("内置 VLA 不支持当前装配或运行目标");
  } else if (protocol.empty() || !includes_value(ids, protocol) || cfg["schema_version"].as<int>() != 1 ||
             cfg["enable_rtc"].as<bool>(false) || !cfg["robot"] || !cfg["joint_names"] ||
             !cfg["allowed_targets"] || (!hand_id.empty() && !cfg["hand_id"])) {
    throw std::runtime_error("外部 VLA 后端未安装或配置不完整");
  }
  return protocol;
}
bool Workbench::vla_target_supported() const {
  if (!runtime_layout().vla) return false;
  try {
    vla_protocol(selected_vla_config());
    return true;
  } catch (const std::exception&) {
    return false;
  }
}
bool Workbench::builtin_vla() const {
  if (!runtime_layout().vla) return false;
  try {
    return vla_protocol(selected_vla_config()) == reference_info().at("vla_endpoint").at("protocol");
  } catch (const std::exception&) {
    return false;
  }
}
fs::path Workbench::vla_settings_file() const {
  return state_ / "inference" / runtime_assembly().id / (sim_target() ? "simulator" : "robot") /
         (selected_vla_config() + ".json");
}
Json Workbench::vla_settings() const {
  if (!builtin_vla()) return Json::object();
  const auto cfg = YAML::LoadFile(checked_profile("vla", selected_vla_config()).string());
  Json settings = {{"host", cfg["host"].as<std::string>()}, {"port", cfg["port"].as<unsigned short>()},
                   {"instruction", cfg["instruction"].as<std::string>("")},
                   {"enable_rtc", cfg["enable_rtc"].as<bool>(false)},
                   {"execution_steps", cfg["rtc_execution_steps"].as<int>(15)},
                   {"prefix_steps", cfg["rtc_prefix_steps"].as<int>(6)}};
  const auto saved = read_json(vla_settings_file());
  for (auto it = settings.begin(); it != settings.end(); ++it)
    if (saved.contains(it.key())) it.value() = saved.at(it.key());
  return settings;
}
// Probe only the saved built-in endpoint. Never wait for the network under the control lock.
Json Workbench::vla_connection() const {
  Json settings;
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (reference_mode() != "vla" || module("retarget").value("active", false) ||
        module("planner").value("active", false)) return Json::object();
    settings = vla_settings();
  }
  if (settings.empty()) return Json::object();
  const auto host = settings.at("host").get<std::string>();
  const auto port = settings.at("port").get<int>();
  Json result = {{"host", host}, {"port", port}, {"reachable", false}};
  if (port < 1 || port > 65535) return result;
  sockaddr_in v4{};
  sockaddr_in6 v6{};
  v4.sin_family = AF_INET;
  v6.sin6_family = AF_INET6;
  v4.sin_port = v6.sin6_port = htons(port);
  const bool ipv6 = inet_pton(AF_INET6, host.c_str(), &v6.sin6_addr) == 1;
  if (!ipv6 && inet_pton(AF_INET, host.c_str(), &v4.sin_addr) != 1) return result;
  const auto* address = ipv6 ? reinterpret_cast<const sockaddr*>(&v6) : reinterpret_cast<const sockaddr*>(&v4);
  const int fd = socket(address->sa_family, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  if (fd < 0) return result;
  bool reachable = connect(fd, address, ipv6 ? sizeof(v6) : sizeof(v4)) == 0;
  if (!reachable && errno == EINPROGRESS) {
    pollfd pending{fd, POLLOUT, 0};
    int error = 0;
    socklen_t size = sizeof(error);
    reachable = poll(&pending, 1, 500) > 0 && (pending.revents & POLLOUT) &&
                getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &size) == 0 && error == 0;
  }
  close(fd);
  result["reachable"] = reachable;
  return result;
}

Json Workbench::reset_vla(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("运行目标已变化，请刷新");
  const auto status = reference_link()->state(sim_target());
  if (!status.value("vla_reset_supported", false) || !status.value("vla_reset_ready", false))
    throw std::runtime_error("重置接口未就绪；旧版 Reference 需停止后重新启动");
  if (status.value("mode", "") != "vla" || status.value("requested_mode", "") != "vla" ||
      body.at("stream_id") != status.at("stream_id"))
    throw std::runtime_error("Reference 实例或模式已变化，请刷新");
  const auto id = body.at("request_id").get<std::string>();
  if (id.empty() || id.size() > 128) throw std::runtime_error("无效的重置请求 ID");
  if (status.value("vla_reset_request_id", "") == id) return {{"ok", true}};
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count();
  reference_link()->command(sim_target(), {{"reset_vla", true},
                                          {"request_id", id},
                                          {"stream_id", status.at("stream_id")},
                                          {"expires_ns", ns + 1000000000LL}});
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
  while (std::chrono::steady_clock::now() < deadline) {
    const auto current = reference_link()->state(sim_target());
    if (current.value("stream_id", "") != status.at("stream_id")) break;
    if (current.value("vla_reset_request_id", "") == id && current.value("paused", false))
      return {{"ok", true}};
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  throw std::runtime_error("未收到重置确认，请检查 Reference 状态");
}
Json Workbench::change_vla_settings(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("运行目标已变化，请刷新页面");
  if (body.contains("vla_config") && body.at("vla_config") != selected_vla_config())
    throw std::runtime_error("VLA 配置已变化，请刷新页面");
  if (!builtin_vla())
    throw std::runtime_error("当前推理协议不支持在线服务器与 RTC 设置");
  const auto host = body.at("host").get<std::string>(),
             instruction = body.at("instruction").get<std::string>();
  if (!body.at("port").is_number_integer()) throw std::runtime_error("端口必须是整数");
  const auto port = body.at("port").get<int>();
  in_addr ipv4{};
  in6_addr ipv6{};
  if (inet_pton(AF_INET, host.c_str(), &ipv4) != 1 && inet_pton(AF_INET6, host.c_str(), &ipv6) != 1)
    throw std::runtime_error("Server 地址请输入 IP，不含 ws:// 或端口");
  if (port < 1 || port > 65535) throw std::runtime_error("端口范围为 1–65535");
  if (instruction.size() > 4096)
    throw std::runtime_error("Instruction 不能超过 4096 字节");
  const auto old = vla_settings();
  const auto rtc = body.value("enable_rtc", old.value("enable_rtc", true));
  for (const auto* key : {"execution_steps", "prefix_steps"})
    if (body.contains(key) && !body.at(key).is_number_integer())
      throw std::runtime_error("RTC 步数必须为整数");
  const int execution = body.value("execution_steps", old.value("execution_steps", 15)),
            prefix = body.value("prefix_steps", old.value("prefix_steps", 6));
  // The model horizon is checked against server metadata by VlaWorker.
  if (execution < 1 || prefix < 0 || prefix > 4095 || execution > 4096 - prefix)
    throw std::runtime_error(
        "RTC 前缀需为 0–4095 步，执行步数至少 1；合计需在协议上限 4096 内，实际长度由服务器校验");
  const bool active = module("retarget").value("active", false) || module("planner").value("active", false);
  if (active && (host != old.at("host") || port != old.at("port") || rtc != old.at("enable_rtc") ||
                 execution != old.at("execution_steps") || prefix != old.at("prefix_steps")))
    throw std::runtime_error("请先停止 Reference 再修改 Server 地址、端口或 RTC 参数");
  const auto status = reference_link()->state(sim_target());
  const bool apply = active && status.value("requested_mode", status.value("mode", "")) == "vla";
  if (apply && instruction != old.at("instruction"))
    reference_link()->command(sim_target(), {{"instruction", instruction}});
  Json settings = {{"host", host},
                   {"port", port},
                   {"instruction", instruction},
                   {"enable_rtc", rtc},
                   {"execution_steps", execution},
                   {"prefix_steps", prefix}};
  atomic_json(vla_settings_file(), settings);
  return {{"ok", true}, {"vla_settings", settings}, {"applied", apply}};
}

}  // namespace wb
