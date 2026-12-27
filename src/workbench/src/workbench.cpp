#include <robot_description/defaults.hpp>
#include "workbench.hpp"
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#include <csignal>
#include <iostream>
#include <regex>
#include "runner.hpp"

namespace wb {

Workbench::Workbench(fs::path root, fs::path state, fs::path collections, int reference_viewer_port,
                     int smpl_viewer_port, Json preset)
    : reference_viewer_port_(reference_viewer_port),
      smpl_viewer_port_(smpl_viewer_port),
      root_(fs::canonical(root)),
      state_(fs::absolute(state)),
      collections_(fs::absolute(collections)),
      preset_(std::move(preset)) {
  fs::create_directories(state_);
  fs::create_directories(collections_);
  fs::permissions(state_, fs::perms::owner_all, fs::perm_options::replace);
  const auto lock = state_ / "server.lock";
  lock_fd_ = open(lock.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
  if (lock_fd_ < 0 || flock(lock_fd_, LOCK_EX | LOCK_NB))
    throw std::runtime_error("another Workbench uses this state directory");
  load_robot_configs();
  migrate_legacy_tasks();
  wbc_link_ = open_wbc_link();
  web_ = install_root(root_) / "robot_workbench/share/robot_workbench/web";
  if (!fs::exists(web_ / "index.html")) web_ = root_ / "src/workbench/frontend/dist";
}
// Reference has its own ROS context and executor. Only create them on use.
std::shared_ptr<ReferenceLink> Workbench::reference_link() const {
  std::lock_guard<std::mutex> guard(reference_mutex_);
  if (!reference_link_) reference_link_ = open_reference_link();
  return reference_link_;
}
void Workbench::load_robot_configs() {
  for (const auto& id : robot::description::body_ids()) {
    catalogs_.emplace(id, load_catalog(root_, id, !preset_.empty()));
    recorder_catalogs_.emplace(id, load_recording_presets(id));
  }
}
const Json& Workbench::catalog() const { return catalogs_.at(runtime_layout().robot); }
const Json& Workbench::recording_presets() const { return recorder_catalogs_.at(runtime_layout().robot); }

Workbench::Workbench(fs::path root, fs::path state, Json overrides, Json preset)
    : root_(fs::canonical(root)),
      state_(fs::absolute(state)),
      overrides_(std::move(overrides)),
      preset_(std::move(preset)) { load_robot_configs(); }
Workbench::~Workbench() {
  if (lock_fd_ >= 0) close(lock_fd_);
}

}  // namespace wb

int main(int argc, char** argv) {
  using namespace wb;
  try {
    signal(SIGPIPE, SIG_IGN);
    if (argc == 3 && std::string(argv[1]) == "--runner") return run_task(argv[2]);
    fs::path root = workspace_root();
    fs::path state = (std::getenv("XDG_STATE_HOME") ? fs::path(std::getenv("XDG_STATE_HOME"))
                                                    : fs::path(std::getenv("HOME")) / ".local/state") /
                     "sim2real/workbench";
    fs::path collections = root / "data/teleoperation_data/raw";
    std::string host = "127.0.0.1";
    int port = 8090, reference_viewer_port = 8081, smpl_viewer_port = 8083;
    bool preflight = false, json = false;
    Json overrides = Json::object(), launch_options = Json::object();
    std::string preset_name;
    for (int i = 1; i < argc; ++i) {
      std::string arg = argv[i];
      if (arg == "--preflight") {
        preflight = true;
        continue;
      }
      if (arg == "--json") {
        json = true;
        continue;
      }
      if (i + 1 >= argc) throw std::runtime_error("missing value for " + arg);
      std::string value = argv[++i];
      if (arg == "--host")
        host = value;
      else if (arg == "--port")
        port = std::stoi(value);
      else if (arg == "--reference-viewer-port")
        reference_viewer_port = std::stoi(value);
      else if (arg == "--smpl-viewer-port")
        smpl_viewer_port = std::stoi(value);
      else if (arg == "--preset")
        preset_name = value;
      else if (arg == "--target")
        overrides["target"] = value;
      else if (arg == "--robot")
        overrides["robot"] = value;
      else if (arg == "--hand")
        overrides["hand_id"] = value;
      else if (arg == "--assembly")
        overrides["assembly"] = value;
      else if (arg == "--wbc-config")
        overrides["wbc_config"] = value;
      else if (arg == "--reference-mode")
        overrides["reference_mode"] = value;
      else if (arg == "--vla-config")
        overrides["vla_config"] = value;
      else if (arg == "--planner-config")
        overrides["planner_config"] = value;
      else if (arg == "--retarget-config")
        overrides["retarget_config"] = value;
      else if (arg == "--actual-human-height") {
        size_t length = 0;
        const double height = std::stod(value, &length);
        if (length != value.size()) throw std::runtime_error("expected --actual-human-height METRES");
        launch_options["height"] = height;
      } else if (arg == "--state-dir")
        state = value;
      else if (arg == "--collections-dir")
        collections = value;
      else
        throw std::runtime_error("unknown argument " + arg);
    }
    if (port < 0 || port > 65535) throw std::runtime_error("invalid port");
    if (reference_viewer_port <= 0 || reference_viewer_port > 65535)
      throw std::runtime_error("invalid reference viewer port");
    if (smpl_viewer_port <= 0 || smpl_viewer_port > 65535)
      throw std::runtime_error("invalid SMPL viewer port");
    Json preset = Json::object();
    if (!preset_name.empty()) {
      // Also isolate direct binary invocations after sourcing a hardware overlay.
      const char* requested = std::getenv("SIM2REAL_SIM_DOMAIN_ID");
      const std::string domain = requested && *requested ? requested : "37";
      if (!std::regex_match(domain, std::regex("[1-9][0-9]{0,2}")) || std::stoi(domain) > 232)
        throw std::invalid_argument("SIM2REAL_SIM_DOMAIN_ID requires a dedicated domain in 1..232");
      setenv("SIM2REAL_SIM_PRESET", "1", 1);
      setenv("SIM2REAL_ROBOT_INTERFACE", "lo", 1);
      setenv("ROS_DOMAIN_ID", domain.c_str(), 1);
      setenv("ROS_LOCALHOST_ONLY", "0", 1);
      setenv("CYCLONEDDS_URI",
             "<CycloneDDS><Domain><General><Interfaces><NetworkInterface "
             "name=\"lo\"/></Interfaces></General></Domain></CycloneDDS>",
             1);
      const char* env_robot = std::getenv("SIM2REAL_ROBOT");
      const std::string id = overrides.value("robot", std::string(env_robot && *env_robot ? env_robot : robot::description::legacy_robot));
      robot::description::body_layout(id);
      const auto catalog = load_catalog(root, id, true);
      overrides.erase("robot");
      if (!catalog.at("presets").contains(preset_name) || !overrides.empty())
        throw std::runtime_error("invalid --preset or incompatible configuration overrides");
      preset = catalog.at("presets").at(preset_name);
      const auto& assembly = assembly_profile(preset.at("assembly").get<std::string>());
      if (assembly.layout.robot != id) throw std::invalid_argument("Preset belongs to another robot");
      setenv("SIM2REAL_PRESET_ROBOT", assembly.layout.robot.c_str(), 1);
      setenv("SIM2REAL_ROBOT", assembly.layout.robot.c_str(), 1);
      setenv("SIM2REAL_HAND", assembly.hands ? assembly.layout.hand_id.c_str() : "none", 1);
      preset["name"] = preset_name;
      state = state / "presets" / id / preset_name;
    }
    if (overrides.contains("robot") || overrides.contains("hand_id")) {
      const char* env = std::getenv("SIM2REAL_ROBOT");
      const auto robot = overrides.value("robot", std::string(env && *env ? env : robot::description::legacy_robot));
      const auto id = assembly_id(robot, overrides.value("hand_id", std::string{}));
      if (overrides.contains("assembly") && overrides.at("assembly") != id)
        throw std::invalid_argument("--assembly conflicts with --robot or --hand");
      overrides["assembly"] = id;
    }
    if (preflight) {
      const auto target = overrides.value("target", "robot");
      const auto mode = overrides.value("reference_mode", "retarget");
      if (mode != "retarget" && mode != "planner" && mode != "retarget+planner" && mode != "vla")
        throw std::runtime_error("unknown Reference mode");
      if (target != "robot" && target != "simulator")
        throw std::runtime_error("expected --target robot|simulator");
      if (overrides.contains("assembly")) assembly_profile(overrides.at("assembly").get<std::string>());
      const auto result = Workbench(root, state, overrides, preset).preflight(launch_options);
      if (json)
        std::cout << result.dump() << '\n';
      else {
        std::cout << (result.at("ready").get<bool>() ? "配置检查通过" : "配置检查未通过") << " · "
                  << result.value("target", "") << " · " << result.value("robot", "") << " · "
                  << result.value("assembly", "") << " · " << result.value("asset", "") << '\n'
                  << "Reference " << result.value("reference_mode", "") << " · "
                  << result.value("input_source", "") << " · " << result.value("retarget_config", "")
                  << '\n'
                  << "Recorder " << result.value("recorder_config", "") << '\n'
                  << "WBC " << result.value("wbc_config", "") << " · "
                  << result.value("reference_policy", "—") << '\n';
        if (result.value("target", "") == "robot")
          std::cout << "实时调度 " << result.at("realtime").get<std::string>() << '\n';
        if (result.value("reference_mode", "").find("planner") != std::string::npos)
          std::cout << "Planner " << result.value("planner_config", "") << '\n';
        for (const auto& p : result.at("policies"))
          std::cout << "  " << p.value("name", "") << " (" << p.value("type", "") << ") "
                    << p.value("policy_config", "") << '\n';
        for (const auto& i : result.at("issues"))
          std::cout << "[" << i.value("code", "") << "] " << i.value("message", "") << '\n'
                    << "  " << i.value("fix", "") << " · " << i.value("path", "") << '\n';
      }
      return result.at("ready").get<bool>() ? 0 : 1;
    }
    if (json || !overrides.empty() || !launch_options.empty()) throw std::runtime_error("check options require --preflight");

    Workbench server(root, state, collections, reference_viewer_port, smpl_viewer_port, preset);
    server.run(host, port);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "workbench: " << e.what() << '\n';
    return 1;
  }
}
