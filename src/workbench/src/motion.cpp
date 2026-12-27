#include <arpa/inet.h>
#include <algorithm>
#include <thread>
#include "runner.hpp"
#include "workbench.hpp"

namespace wb {

Json Workbench::change_input_source(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("目标已变化，请刷新");
  const auto source = body.at("source").get<std::string>();
  if (!input_sources().contains(source)) throw std::runtime_error("当前装配不支持该人体输入");
  const auto mode = reference_mode();
  if ((mode == "retarget+planner" &&
       !includes_value(hybrid_retarget_configs(source), selected_retarget_config())) ||
      (input_spec(source).value("retarget_only", false) && mode != "retarget"))
    throw std::runtime_error("请先切换至 Retarget 模式");
  for (const auto* task : {"retarget", "planner", "wbc", "collection"})
    if (module(task).value("active", false))
      throw std::runtime_error("请先停止 Reference、控制器和采集器再切换动作来源");
  atomic_json(input_selection_file(), {{"source", source}});
  return {{"ok", true}, {"input_source", source}};
}
Json Workbench::reference_control(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  if (body.value("target", "") != target_config().at("target")) throw std::runtime_error("目标已变化");
  if (!module("retarget").value("active", false)) throw std::runtime_error("Reference 未运行");
  const auto action = body.at("action").get<std::string>();
  Json command;
  if (action == "pause" || action == "resume")
    command["paused"] = action == "pause";
  else if (action == "reset" || action == "ground")
    command[action] = true;
  else
    throw std::runtime_error("Unknown reference action");
  reference_link()->command(sim_target(), command);
  return {{"ok", true}};
}

Json Workbench::change_retarget_config(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("运行目标或机器人型号已变化，请刷新页面");
  for (const auto* task : {"retarget", "planner", "wbc", "collection"})
    if (module(task).value("active", false))
      throw std::runtime_error("请先停止参考源、控制器和采集器再切换配置");
  const auto name = body.at("config").get<std::string>();
  retarget_config_path(name);
  if (reference_mode() == "retarget+planner") {
    check_hybrid_config(selected_planner_config(), name);
    auto selection = read_json(reference_selection_file());
    selection["source"] = "retarget+planner";
    selection["hybrid_retarget_config"] = name;
    atomic_json(reference_selection_file(), selection);
  } else {
    if (!includes_value(retarget_configs(), name))
      throw std::runtime_error("当前 Reference 未安装指定 Retarget 后端");
    atomic_json(retarget_selection_file(), {{"config", name}});
  }
  return {{"ok", true}, {"retarget_config", name}};
}
std::string Workbench::reference_mode() const {
  if (overrides_.contains("reference_mode")) return overrides_.at("reference_mode").get<std::string>();
  if (!runtime_layout().planner && !runtime_layout().vla) return "retarget";
  const auto saved_mode = [&]() {
    std::string fallback = "retarget";
    if (selected_retarget_config().empty()) {
      if (runtime_layout().planner && !planner_configs().empty()) fallback = "planner";
      else if (runtime_layout().vla) fallback = "vla";
    }
    return read_json(reference_selection_file()).value("source", preset_.value("reference_mode", fallback));
  };
  if (!wbc_link_) return saved_mode();  // CLI preflight has no ROS links.
  const auto state = reference_link()->state(sim_target());
  const auto mode = state.value("mode", "");
  if (mode == "retarget" || mode == "planner" || mode == "retarget+planner" || mode == "vla") {
    const auto owner = stored("retarget");
    const auto phase = owner.value("status", "");
    if ((alive(owner) && (phase == "running" || phase == "starting" || phase == "stopping")) ||
        external_pid("retarget", sim_target()) || external_pid("planner", sim_target()))
      return mode;
  }
  return saved_mode();
}
// Existing task IDs remain aliases for the single Reference process.
std::string Workbench::reference_source() const {
  const auto mode = reference_mode();
  return mode == "planner" ? "planner" : "retarget";
}
Json Workbench::drive_reference(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("运行目标已变化，请刷新页面");
  const auto current = reference_link()->state(sim_target());
  if (!module("retarget").value("active", false) || !current.value("keyboard_velocity", false) ||
      current.value("mode", "") != "retarget+planner" ||
      current.value("requested_mode", "") != "retarget+planner" || current.value("paused", true) ||
      body.at("stream_id") != current.at("stream_id") || body.at("epoch") != current.at("epoch"))
    throw std::runtime_error("组合模式尚未就绪，请检查 Reference 状态");
  const int forward = body.at("forward").get<int>(), left = body.at("left").get<int>(),
            yaw = body.at("yaw").get<int>();
  if (forward < -1 || forward > 1 || left < -1 || left > 1 || yaw < -1 || yaw > 1)
    throw std::runtime_error("无效的键盘速度输入");
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count();
  reference_link()->command(sim_target(), {{"kind", "velocity"},
                                          {"stream_id", current.at("stream_id")},
                                          {"epoch", current.at("epoch")},
                                          {"sequence", body.at("sequence").get<uint64_t>()},
                                          {"forward", forward},
                                          {"left", left},
                                          {"yaw", yaw},
                                          {"expires_ns", ns + 250000000LL}});
  return {{"ok", true}};
}
Json Workbench::drive_wbc(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("运行目标已变化，请刷新页面");
  if (!module("wbc").value("active", false)) throw std::runtime_error("请先启动控制器");
  return wbc_link_->velocity(sim_target(), body);
}
Json Workbench::change_wbc_mode(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("运行目标已变化，请刷新页面");
  if (!module("wbc").value("active", false)) throw std::runtime_error("请先启动控制器");
  return wbc_link_->request(sim_target(), body);
}
Json Workbench::handover_reference(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("运行目标已变化，请刷新页面");
  if (!builtin_vla() || sim_target())
    throw std::runtime_error("当前推理协议或装配不支持人工接管");
  const auto status = reference_link()->state(false);
  if (!status.value("handover_supported", false) || !status.value("handover_ready", false))
    throw std::runtime_error("接管接口未就绪；请在停止任务后启动新版 Reference");
  const auto id = body.at("request_id").get<std::string>(),
             destination = body.at("source").get<std::string>();
  if (id.empty() || id.size() > 128 || (destination != "vla" && destination != "retarget"))
    throw std::runtime_error("无效的接管请求");
  if (destination == "vla" && !input_capabilities(input_source()).value("controller", false) &&
      !status.value("independent_human_input", false))
    throw std::runtime_error("请先停止并重新启动 Reference，以使用独立于人体输入的 VLA");
  if (body.at("stream_id") != status.at("stream_id"))
    throw std::runtime_error("Reference 实例已变化，请刷新页面");
  const auto previous = status.value("handover", Json::object());
  if (previous.value("request_id", "") == id) {
    if (previous.at("to") != destination) throw std::runtime_error("接管请求 ID 重复使用");
    return {{"ok", true}, {"handover", previous}};
  }
  if (status.value("paused", false)) throw std::runtime_error("请先恢复 Reference，再请求接管或交还");
  if (body.at("expected_epoch") != status.at("epoch") || body.at("expected_mode") != status.at("mode"))
    throw std::runtime_error("参考来源已变化，请刷新后重试");
  if (status.at("mode") != "vla" && status.at("mode") != "retarget")
    throw std::runtime_error("仅支持 VLA 与 Retarget 之间交接");
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count();
  reference_link()->command(false, {{"handover", destination},
                                   {"request_id", id},
                                   {"stream_id", status.at("stream_id")},
                                   {"expected_epoch", status.at("epoch")},
                                   {"expected_mode", status.at("mode")},
                                   {"expires_ns", ns + 1000000000LL}});
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
  while (std::chrono::steady_clock::now() < deadline) {
    const auto current = reference_link()->state(false);
    if (current.value("stream_id", "") != status.at("stream_id")) break;
    const auto result = current.value("handover", Json::object());
    if (result.value("request_id", "") == id) return {{"ok", true}, {"handover", result}};
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  throw std::runtime_error("未收到 Reference 接管确认，请查看实际状态后重试");
}
Json Workbench::change_reference(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("运行目标已变化，请刷新页面");
  const auto source = body.value("source", "");
  auto config = body.value("config", selected_planner_config());
  const auto vla = body.value("vla_config", selected_vla_config());
  if (source != "retarget" && source != "planner" && source != "retarget+planner" && source != "vla")
    throw std::runtime_error("Unknown reference source");
  if ((source == "planner" || source == "retarget+planner") && !runtime_layout().planner)
    throw std::runtime_error("当前机器人尚未配置 Planner");
  if (source != "retarget" && input_spec(input_source()).value("retarget_only", false))
    throw std::runtime_error("该输入仅支持 Retarget 模式");
  const auto reference = module("retarget");
  const bool active = reference.value("active", false) || module("planner").value("active", false);
  auto selection = read_json(reference_selection_file());
  const bool hybrid = source == "retarget+planner";
  if (!active && !body.contains("config") && (source == "planner" || hybrid)) {
    const auto plans = planner_configs(hybrid);
    if (!plans.empty() && !includes_value(plans, config)) config = plans.front().get<std::string>();
  }
  if (hybrid) {
    auto retarget = loaded_retarget_config(reference);
    if (!active) {
      const auto choices = hybrid_retarget_configs(input_source());
      const auto previous = selection.value("hybrid_retarget_config", "");
      if (includes_value(choices, previous)) retarget = previous;
      else if (!choices.empty() && !includes_value(choices, retarget))
        retarget = choices.front().get<std::string>();
    }
    check_hybrid_config(config, retarget);
    selection["hybrid_retarget_config"] = retarget;
  } else if (source == "planner" || (!config.empty() && config != selected_planner_config())) {
    planner_profile(config);
  }
  if (source == "vla" || vla != selected_vla_config()) vla_protocol(vla);
  if (source == "retarget" && selected_retarget_config().empty())
    throw std::runtime_error("当前机型未配置 Retarget");
  if (active) {
    const auto owner = stored("retarget");
    const auto args = owner.value("command", std::vector<std::string>{});
    if (selected_retarget_config().empty() && source != reference_mode())
      throw std::runtime_error("独立参考进程需要停止后切换模式");
    if (source != "planner" && std::find(args.begin(), args.end(), "--planner-only") != args.end())
      throw std::runtime_error("独立 Planner 仅支持规划模式，请停止后切换");
    if (!input_capabilities(input_source()).value("controller", false) &&
        (source == "planner" || source == "vla") &&
        !reference_link()->state(sim_target()).value("independent_human_input", false))
      throw std::runtime_error("请先停止并重新启动 Reference，以使用独立于人体输入的 Planner/VLA");
    if (config != selected_planner_config() || vla != selected_vla_config())
      throw std::runtime_error("请先停止 Reference、控制器和采集器再更换模型配置");
    if (source == "planner" || source == "retarget+planner") {
      check_planner_target();
      if (module("wbc").value("active", false)) check_planner_wbc();
    }
    if (source == "vla" && builtin_vla())
      reference_link()->command(sim_target(),
                               {{"mode", source}, {"instruction", vla_settings().at("instruction")}});
    else
      reference_link()->mode(sim_target(), source);
  } else {
    for (const auto* task : {"wbc", "collection"})
      if (module(task).value("active", false))
        throw std::runtime_error("请先停止控制器和采集器再更换 Reference 启动配置");
  }
  selection.update({{"source", source}, {"config", config}, {"vla_config", vla}});
  atomic_json(reference_selection_file(), selection);
  return {{"ok", true}};
}

Json Workbench::change_target(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto requested = body.value("target", "");
  if (requested != "robot" && requested != "simulator") throw std::runtime_error("unknown target");
  auto assembly = body.value("assembly", runtime_assembly().id);
  if (body.contains("robot") || body.contains("hand_id")) {
    const auto robot = body.value("robot", runtime_layout().robot);
    const auto selected = assembly_id(robot, body.value("hand_id", std::string{}));
    if (body.contains("assembly") && assembly != selected)
      throw std::invalid_argument("装配与机型或手部不一致");
    assembly = selected;
  }
  if (!preset_.empty() && (requested != "simulator" || assembly != preset_.at("assembly")))
    throw std::runtime_error("示例预设仅支持指定装配的仿真");
  const auto& profile = assembly_profile(assembly);
  const auto scene = !robot::description::hand_layout(profile.layout).scene_model.empty()
                         ? body.value("scene", target_config().value("scene", "empty"))
                         : std::string("empty");
  if (scene != "empty" && scene != "scene_001") throw std::runtime_error("unknown scene");
  const auto current = target_config();
  if (current.value("target", "") != requested || current.value("scene", "") != scene ||
      current.value("assembly", "") != assembly)
    for (const auto& task : {"retarget", "planner", "camera", "smpl", "collection", "wbc", "simulator", "export"}) {
      const auto entry = module(task);
      if (entry.value("active", false)) throw std::runtime_error("请先停止运行模块再切换目标或场景");
    }
  atomic_json(state_ / "target.json", {{"target", requested}, {"scene", scene}, {"assembly", assembly}});
  return {{"ok", true}, {"target", requested}, {"scene", scene}, {"assembly", assembly}};
}
Json Workbench::change_wbc_config(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("运行目标或机器人型号已变化，请刷新页面");
  if (module("wbc").value("active", false)) throw std::runtime_error("请先停止控制器再切换配置");
  const auto name = body.at("config").get<std::string>();
  const auto path = wbc_config_path(name);
  const bool collecting = module("collection").value("active", false);
  if (collecting || module("retarget").value("active", false) || module("planner").value("active", false)) {
    const auto current = policy_info();
    const auto next = wbc_info_.describe(root_, executable("robot_wbc", "wbc_node"), path,
                                         runtime_assembly().asset);
    if (!current.value("ready", false) || !next.value("ready", false))
      throw std::runtime_error(collecting ? "请先停止采集器再切换控制输入" : "请先停止 Reference 再切换控制输入");
  }
  atomic_json(wbc_selection_file(), {{"config", name}});
  return {{"ok", true}, {"wbc_config", name}};
}

}  // namespace wb
