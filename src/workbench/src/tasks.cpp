#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include "http.hpp"
#include "runner.hpp"
#include "workbench.hpp"

namespace wb {

void Workbench::append_retarget_height(std::vector<std::string>& command, const Json& body) const {
  const auto source = reference_mode();
  if (source != "retarget" && source != "retarget+planner") return;
  const auto mode = retarget_height_mode(selected_retarget_config());
  if (mode == "none") return;
  if (!body.contains("height") || body.at("height").is_null()) {
    if (mode == "required") throw std::runtime_error("当前 Retarget 需要填写启动身高");
    return;
  }
  const auto& value = body.at("height");
  if (!value.is_number() || !(value >= 1.0 && value <= 2.4))
    throw std::runtime_error("请输入 1.00–2.40 米之间的启动身高");
  command.insert(command.end(), {"--actual-human-height", std::to_string(value.get<double>())});
}


Json Workbench::stored(const std::string& task) const {
  return read_json(state_file(task));
}

fs::path Workbench::task_state_dir() const {
  if (const auto old = legacy_task_dir()) return *old;
  return state_ / runtime_assembly().id / (sim_target() ? "simulator" : "robot");
}

std::string Workbench::reference_owner() const {
  const auto dir = task_state_dir();
  for (const auto* key : {"retarget", "planner"}) {
    const auto old = read_json(dir / (std::string(key) + ".json"));
    if (alive(old)) return key;
  }
  return "reference";
}
fs::path Workbench::state_file(const std::string& task) const {
  return task_state_dir() /
         (((task == "retarget" || task == "planner") ? reference_owner() : task) + ".json");
}

std::string Workbench::env_port(const char* key, const char* fallback) {
  const char* v = std::getenv(key);
  return v && *v ? v : fallback;
}
int Workbench::viewer_port(const std::string& task) const {
  if (task == "retarget" || task == "planner") return reference_viewer_port_;
  if (task == "camera") return std::stoi(env_port("SIM2REAL_CAMERA_VIEWER_PORT", "8082"));
  if (task == "smpl") return smpl_viewer_port_;
  if (task == "simulator") return std::stoi(env_port("SIM2REAL_SIM_VIEWER_PORT", "8080"));
  throw std::runtime_error("unsupported viewer");
}
std::vector<std::string> Workbench::default_command(const std::string& task, bool checking) const {
  if (!module_supported(task)) return {};
  const auto ros = root_.string() + "/.venv/bin/ros2";
  if (task == "simulator") {
    std::vector<std::string> cmd = {ros,
                                    "run",
                                    "robot_simulator",
                                    "simulator_node",
                                    "--scene",
                                    target_config().value("scene", "empty"),
                                    "--viewer-port",
                                    env_port("SIM2REAL_SIM_VIEWER_PORT", "8080"),
                                    "--state-port",
                                    env_port("SIM2REAL_SIM_STATE_PORT", "15590"),
                                    "--command-port",
                                    env_port("SIM2REAL_SIM_COMMAND_PORT", "15591"),
                                    "--control-port",
                                    env_port("SIM2REAL_SIM_CONTROL_PORT", "15592")};
    if (body_only()) cmd.push_back("--body-only");
    else cmd.insert(cmd.end(), {"--hand", runtime_layout().hand_id});
    cmd.insert(cmd.end(), {"--robot", runtime_layout().robot});
    if (localized_root_selected()) cmd.push_back("--root-state");
    return cmd;
  }
  if (task == "planner" || task == "retarget") {
    const auto mode = reference_mode();
    const auto initial = (mode == "vla" || mode == "retarget+planner") ? mode : task;
    std::vector<std::string> cmd = {(root_ / "scripts/reference.sh").string(),
                                    "--initial-mode", initial, "--target", sim_target() ? "simulator" : "robot",
                                    "--config", reference_config().string(), "--robot", runtime_layout().robot};
    if (voice_socket_path().empty()) cmd.push_back("--no-voice-prompts");
    if (initial == "planner" && standalone_planner()) {
      cmd.insert(cmd.end(), {"--planner-only", "--body-only",
                             "--planner-config", profile_path("planner", selected_planner_config()).string(),
                             "--viewer-port", std::to_string(reference_viewer_port_)});
      return cmd;
    }
    const auto retarget = selected_retarget_config();
    if (!retarget.empty()) cmd.insert(cmd.end(), {"--retarget-config", profile_path("retarget", retarget).string()});
    const auto input = input_spec(input_source());
    if (input.contains("clip"))
      cmd.insert(cmd.end(), {"--human-file",
                             (root_ / "src/motion/reference/examples" / runtime_layout().robot / input.at("clip").get<std::string>()).string()});
    // Reference checks optional Planner availability before advertising mode switches.
    const auto planner = selected_planner_config();
    if (!planner.empty() && !input.value("retarget_only", false))
      cmd.insert(cmd.end(), {"--planner-config", profile_path("planner", planner).string()});
    if (vla_target_supported())
      cmd.insert(cmd.end(), {"--vla-config", checked_profile("vla", selected_vla_config()).string()});
    if (builtin_vla()) {
      const auto vla = vla_settings();
      cmd.insert(cmd.end(), {"--vla-host", vla.at("host").get<std::string>(), "--vla-port",
                             std::to_string(vla.at("port").get<int>()), "--instruction",
                             vla.at("instruction").get<std::string>()});
      cmd.insert(cmd.end(), {"--vla-rtc", vla.at("enable_rtc").get<bool>() ? "1" : "0",
                             "--vla-execution-steps", std::to_string(vla.at("execution_steps").get<int>()),
                             "--vla-prefix-steps", std::to_string(vla.at("prefix_steps").get<int>())});
    }
    if (body_only()) cmd.push_back("--body-only");
    else cmd.insert(cmd.end(), {"--hand", runtime_layout().hand_id});
    cmd.insert(cmd.end(), {"--input-source", input_source()});
    if (reference_viewer_port_ != 8081) {
      cmd.push_back("--viewer-port");
      cmd.push_back(std::to_string(reference_viewer_port_));
    }
    return cmd;
  }
  if (task == "smpl")
    return {ros, "run", "robot_human_input", "smpl_viewer", "--port", std::to_string(smpl_viewer_port_)};
  if (task == "camera") {
    std::vector<std::string> cmd = {
        ros,      "run",       "robot_camera", "camera_viewer", "--robot", runtime_layout().robot,
        "--host", "127.0.0.1", "--port",       env_port("SIM2REAL_CAMERA_VIEWER_PORT", "8082")};
    if (sim_target()) cmd.insert(cmd.end(), {"--target", "simulator"});
    return cmd;
  }
  if (task == "wbc") {
    const auto script = root_ / "scripts" / (sim_target() ? "simulator_wbc.sh" : "wbc.sh");
    std::vector<std::string> cmd = {script.string()};
    if (body_only()) cmd.push_back("--body-only");
    else cmd.insert(cmd.end(), {"--hand", runtime_layout().hand_id});
    if (!checking && !sim_target()) cmd.push_back("--run");
    if (!checking && sim_target() && !voice_socket_path().empty()) cmd.push_back("--voice-prompts");
    cmd.insert(cmd.end(), {"--config", profile_path("wbc", selected_wbc_config()).string(),
                           "--input-source", sim_target() && standalone_planner() ? "replay" : input_source()});
    return cmd;
  }
  if (task == "collection") {
    if (!recording_presets().contains(recording_preset())) return {};
    return recording_command(recorder_profile_path(), "<采集目录>", "<目标段数>");
  }
  if (task == "export")
    return {export_python().string(),
            (root_ / "scripts/collection/convert.py").string(),
            "--raw-root",
            "<已结束的采集目录>",
            "--dataset-name",
            "<task_YYYYMMDD>",
            "--instruction",
            "<必填任务指令>"};
  return {};
}
Json Workbench::module(const std::string& task) const {
  if (task == "simulator" && !sim_target())
    return {{"status", "unavailable"}, {"active", false}, {"owned", false}};
  // Removing a backend must not hide an active runner or a legacy process.
  auto s = stored(task);
  Json m = {{"status", s.value("status", "idle")}, {"active", false}, {"owned", false}};
  const auto now =
      std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch())
          .count();
  const bool launching = s.value("status", "") == "starting" && now - s.value("started_unix_s", 0LL) < 15;
  const bool current = alive(s) || launching;
  m["command"] = s.contains("command") && (task != "collection" || current)
                     ? s["command"] : Json(default_command(task));
  if (current &&
      (s.value("status", "") == "running" || s.value("status", "") == "starting" ||
       s.value("status", "") == "stopping")) {
    m["active"] = true;
    m["owned"] = true;
    m["pid"] = s.value("child_pid", 0);
    m["instance_id"] = s.value("instance_id", "");
  } else if (auto pid = external_pid(task, sim_target())) {
    m["active"] = true;
    m["status"] = "external";
    m["pid"] = *pid;
  } else if (!module_supported(task)) {
    // Keep the original text for CLI users and older Workbench clients.
    const auto [code, reason] = [&]() -> std::pair<const char*, const char*> {
      if (task == "smpl") return {"smplMissing", "需安装 SMPL 网格和查看器"};
      if (task == "collection") return {"recorderMissing", "缺少采集器，请安装 recording"};
      if (task == "export") return {"exportUnavailable", "当前机型或已安装的数据集工具不支持导出"};
      if (task == "wbc") return {"controllerMissing", "缺少控制器程序或机型配置，请检查 simulation 安装"};
      if (task == "planner" || task == "retarget")
        return {"referenceMissing", "缺少适配当前机型的 Reference，请检查 simulation 安装"};
      if (task == "camera" || task == "simulator")
        return {"previewMissing", "请检查 preview 安装和仿真场景"};
      return {"moduleMissing", "当前组合未提供该模块"};
    }();
    return {{"status", "unavailable"},
            {"reason_code", code},
            {"reason", reason},
            {"active", false},
            {"owned", false},
            {"command", Json::array()}};
  } else if (m["status"] == "running" || m["status"] == "starting") {
    m["status"] = "lost";
  }
  if (s.contains("exit_code")) m["exit_code"] = s["exit_code"];
  if (task == "export" && s.contains("export_job")) {
    auto result = read_json(fs::path(s["export_job"].get<std::string>()) / "status.json");
    m["result"] = std::move(result);
  }
  if ((task == "retarget" || task == "planner" || task == "camera" || task == "smpl" ||
       task == "simulator") &&
      m["active"] == true) {
    const bool reference = task == "retarget" || task == "planner";
    const int port = viewer_port(task);
    if (viewer_ownership_.owned(m.value("pid", 0), port))
      m["viewer_proxy_url"] = "/viewers/" + (reference ? std::string("reference") : task) + "/";
    else {
      m["viewer_code"] = "viewerPort";
      m["viewer_message"] = "未找到该模块持有的 Viewer 端口";
    }
  }
  return m;
}

void Workbench::probe_publishers(const std::vector<std::string>& topics) const {
  std::vector<std::string> command = {
      root_.string() + "/.venv/bin/python",
      (install_root(root_) / "robot_workbench/lib/robot_workbench/check_topics.py").string()};
  command.insert(command.end(), topics.begin(), topics.end());
  auto output = run_child_command(root_, command, 6);
  const auto json_start = output.rfind('{');
  if (json_start == std::string::npos)
    throw std::runtime_error("ROS publisher discovery returned no result");
  auto counts = Json::parse(output.substr(json_start));
  for (const auto& topic : topics)
    if (counts.value(topic, 0) > 0) throw std::runtime_error("已有 ROS 发布者，不能重复启动: " + topic);
}
Json Workbench::start_task(const std::string& task, const Json& body) {
  if (!module_supported(task))
    throw std::runtime_error(module(task).value("reason", "当前机器人尚未配置该模块"));
  if (task != "retarget" && task != "planner" && task != "camera" && task != "smpl" &&
      task != "collection" && task != "wbc" && task != "simulator" && task != "export")
    throw std::runtime_error("unknown task");
  const auto id = body.value("request_id", "");
  if (id.empty() || id.size() > 96) throw std::runtime_error("request_id required");
  std::lock_guard<std::mutex> lock(mutex_);
  const bool sim = sim_target();
  if (body.value("target", sim ? "simulator" : "robot") != (sim ? "simulator" : "robot"))
    throw std::runtime_error("运行目标已变化，请刷新页面");
  if (body.value("assembly", runtime_assembly().id) != runtime_assembly().id)
    throw std::runtime_error("机器人型号已变化，请刷新页面");
  if (body.value("scene", target_config().value("scene", "empty")) !=
      target_config().value("scene", "empty"))
    throw std::runtime_error("场景已变化，请刷新页面");
  if (body.value("input_source", input_source()) != input_source())
    throw std::runtime_error("动作来源已变化，请刷新");
  if ((task == "retarget" || task == "planner" || task == "wbc") &&
      !standalone_planner() && !selected_retarget_config().empty()) {
    if (input_spec(input_source()).value("simulator", false) && !sim)
      throw std::runtime_error("此输入仅支持仿真");
    if ((task != "wbc" || module_supported("retarget")) && !input_sources().contains(input_source()))
      throw std::runtime_error("当前装配不支持所选人体输入");
    if (input_spec(input_source()).value("retarget_only", false) && reference_mode() != "retarget")
      throw std::runtime_error("该输入仅支持 Retarget");
  }
  if (task == "simulator" && !sim) throw std::runtime_error("module unavailable for selected target");
  if (task == "wbc" && sim &&
      (!module("simulator").value("active", false) || !module("simulator").value("owned", false)))
    throw std::runtime_error("start simulator from Workbench before WBC");
  auto previous = stored(task);
  if (previous.value("request_id", "") == id) return module(task);
  if (module(task).value("active", false))
    throw std::runtime_error("module already running; refresh status");
  if (task == "wbc") {
    if (body.value("wbc_config", selected_wbc_config()) != selected_wbc_config())
      throw std::runtime_error("控制配置已变化，请刷新页面");
    wbc_config_path(selected_wbc_config());
    const auto policy = policy_info();
    if (!policy.value("ready", false) || (!sim && policy.value("simulation_only", true)) ||
        (sim && !policy.value("simulation_supported", true)))
      throw std::runtime_error("控制配置无效或不支持当前运行目标，请先执行配置检查");
  }
  if (task == "planner" || task == "retarget") {
    if (task == "retarget" && (reference_mode() != "vla" || !selected_retarget_config().empty())) {
      if (body.value("retarget_config", selected_retarget_config()) != selected_retarget_config())
        throw std::runtime_error("Retarget 配置已变化，请刷新页面");
      retarget_config_path(selected_retarget_config());
    }
    if ((task == "planner" || reference_mode() == "retarget+planner") &&
        body.value("planner_config", selected_planner_config()) != selected_planner_config())
      throw std::runtime_error("Planner 配置已变化，请刷新页面");
    if (reference_mode() == "retarget+planner" && (task == "retarget" || task == "planner"))
      check_hybrid_config(selected_planner_config(), selected_retarget_config());
    if (reference_mode() == "vla") {
      if (body.value("vla_config", selected_vla_config()) != selected_vla_config())
        throw std::runtime_error("VLA 配置已变化，请刷新页面");
      vla_protocol(selected_vla_config());
    }
    if (reference_source() != task) throw std::runtime_error("请先选择对应的参考来源");
    if (module(task == "planner" ? "retarget" : "planner").value("active", false))
      throw std::runtime_error("参考发布者已运行，请先停止");
  }
  if ((reference_source() == "planner" || reference_mode() == "retarget+planner") &&
      (task == "planner" || task == "retarget" || task == "wbc"))
    check_planner_target();
  if ((reference_source() == "planner" || reference_mode() == "retarget+planner") && task == "wbc")
    check_planner_wbc();
  if (task == "planner" || (task == "retarget" && selected_retarget_config().empty()))
    probe_publishers({"/robot/reference"});
  else if (task == "retarget") probe_publishers({"/robot/body", "/robot/reference"});
  if (!sim && !body_only() && task == "wbc") {
    run_child_command(root_, {executable("robot_workbench", "check_hands").string(),
                              runtime_layout().robot, runtime_layout().hand_id, task}, 6);
  }
  if (task == "wbc")
    probe_publishers(
        {sim ? "/sim/robot/action" : "/robot/action", sim ? "/sim/control/status" : "/control/status"});
  if (task == "simulator") {
    std::vector<std::string> topics = {"/sim/robot/state"};
    const auto& sides = robot::description::hand_layout(runtime_layout()).sides;
    if (!sides[0].joints.empty()) topics.emplace_back("/sim/hand/left/state");
    if (!sides[1].joints.empty()) topics.emplace_back("/sim/hand/right/state");
    probe_publishers(topics);
  }
  std::vector<std::string> cmd;
  std::string output, export_job;
  if (task == "simulator" || task == "planner")
    cmd = default_command(task);
  else if (task == "wbc") {
    const auto launcher = root_ / "scripts" / (sim ? "simulator_wbc.sh" : "wbc.sh");
    if (!fs::is_regular_file(launcher)) throw std::runtime_error("WBC launcher unavailable");
    cmd = default_command(task);
  } else if (task == "retarget") {
    cmd = default_command(task);
    append_retarget_height(cmd, body);
  } else if (task == "camera" || task == "smpl")
    cmd = default_command(task);
  else if (task == "export")
    cmd = prepare_export(body, export_job);
  else
    cmd = prepare_recording(body, output);
  const auto instance = random_id(), token = random_id();
  Json state = {{"instance_id", instance},
                {"request_id", id},
                {"status", "starting"},
                {"token", token},
                {"command", cmd},
                {"output", output},
                {"runner_task", task},
                {"started_unix_s", std::chrono::duration_cast<std::chrono::seconds>(
                                       std::chrono::system_clock::now().time_since_epoch())
                                       .count()}};
  if (task == "export") state["export_job"] = export_job;
  const auto dir = task_state_dir();
  Json spec = {{"root", root_.string()},
               {"robot", runtime_layout().robot},
               {"hand_id", body_only() ? "none" : runtime_layout().hand_id},
               {"task", task},
               {"command", cmd},
               {"state", state},
               {"state_path", state_file(task).string()},
               {"log_path", (dir / (task + "-log.json")).string()},
               {"socket_path", (dir / (task + "-" + instance + ".sock")).string()},
               {"lock_path", (dir / (task + ".lock")).string()}};
  if (sim_target() && (task == "planner" || task == "retarget" || task == "wbc" || task == "collection")) {
    const auto socket = voice_socket_path();
    if (!socket.empty()) spec["voice_socket"] = socket;
  }
  if (task == "simulator") spec["collection_state"] = fs::absolute(state_file("collection")).string();
  const auto path = dir / (task + "-" + instance + ".json");
  atomic_json(path, spec);
  atomic_json(state_file(task), state);
  atomic_json(dir / (task + "-log.json"), Json::array());
  launch_runner(path);
  return {{"status", "starting"}, {"active", true}, {"owned", true}, {"instance_id", instance}};
}

Json Workbench::control(const std::string& task, const Json& body, const std::string& action) {
  auto s = stored(task);
  if (!alive(s) || s.value("instance_id", "") != body.value("instance_id", ""))
    throw std::runtime_error("task instance changed; refresh page");
  Json request = {
      {"token", s.value("token", "")}, {"request_id", body.value("request_id", "")}, {"action", action}};
  if (body.contains("episode_index")) request["episode_index"] = body["episode_index"];
  if (body.contains("attempt_id")) request["attempt_id"] = body["attempt_id"];
  return unix_request(
      task_state_dir() / (s.value("runner_task", task) + "-" + s.value("instance_id", "") + ".sock"),
      request);
}

Json Workbench::reset_simulator(const Json& body) {
  const auto id = body.value("request_id", "");
  if (id.empty() || id.size() > 96 ||
      id.find_first_not_of("0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ-_") !=
          std::string::npos)
    throw std::runtime_error("valid request_id required");
  if (!sim_target() || !module("simulator").value("owned", false) ||
      !module("simulator").value("active", false))
    throw std::runtime_error("owned simulator is not running");
  if (!viewer_port_owned(module("simulator").value("pid", 0),
                         std::stoi(env_port("SIM2REAL_SIM_VIEWER_PORT", "8080"))))
    throw std::runtime_error("simulator does not own reset port");
  if (stored("collection").value("collection_status", Json::object()).value("state", "") != "idle" &&
      module("collection").value("active", false))
    throw std::runtime_error("save or discard the current episode before resetting simulator");
  int fd = tcp_connect(std::stoi(env_port("SIM2REAL_SIM_CONTROL_PORT", "15592")));
  timeval timeout{7, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  const auto request = "POST /reset?request_id=" + id +
                       " HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
  if (!send_all(fd, request)) {
    close(fd);
    throw std::runtime_error("simulator reset request failed");
  }
  std::string response;
  char buffer[4096];
  ssize_t count;
  while ((count = recv(fd, buffer, sizeof(buffer), 0)) > 0) response.append(buffer, count);
  close(fd);
  if (response.rfind("HTTP/1.1 200", 0) != 0) throw std::runtime_error("simulator reset failed");
  const auto boundary = response.find("\r\n\r\n");
  if (boundary == std::string::npos) throw std::runtime_error("simulator reset response incomplete");
  return Json::parse(response.substr(boundary + 4));
}

}  // namespace wb
