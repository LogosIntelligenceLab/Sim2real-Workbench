#include <robot_description/defaults.hpp>
#include <unistd.h>
#include <algorithm>
#include <common/voice.hpp>
#include "runner.hpp"
#include "workbench.hpp"

namespace wb {

const Assembly& Workbench::runtime_assembly() const {
  return assembly_profile(target_config().at("assembly").get<std::string>());
}
const robot::description::BodyLayout& Workbench::runtime_layout() const {
  return runtime_assembly().layout;
}
bool Workbench::startup_robot_selected() const {
  const char* name = std::getenv("SIM2REAL_ROBOT");
  const auto& layout = runtime_layout();
  const char* hand = std::getenv("SIM2REAL_HAND");
  if (hand && *hand && layout.hand_id != (std::string(hand) == "none" ? "" : hand)) return false;
  return layout.robot == robot::description::body_layout(name && *name ? name : robot::description::legacy_robot).robot;
}
fs::path Workbench::profile_directory(const std::string& group) const {
  const auto dir = robot_config_dir(root_, runtime_layout().robot);
  if (group == "reference") return dir;
  return dir / (group == "vla" ? "inference" : group);
}

fs::path Workbench::local_inference_dir() const {
  return root_ / "configs/local" / runtime_layout().robot / "inference";
}
Json Workbench::profile_metadata(const std::string& group, const std::string& name) const {
  return metadata_.read(profile_path(group, name), sim_target() ? "simulator" : "robot");
}

fs::path Workbench::configured_profile(const std::string& group) const {
  const auto& layout = runtime_layout();
  if (startup_robot_selected() && preset_.empty()) {
    const char* key = group == "planner" ? "SIM2REAL_PLANNER_CONFIG" :
                      group == "vla" ? "SIM2REAL_VLA_CONFIG" :
                      group == "wbc" ? "SIM2REAL_WBC_CONFIG" :
                      group == "retarget" ? "SIM2REAL_RETARGET_CONFIG" : "SIM2REAL_REFERENCE_CONFIG";
    if (const char* path = std::getenv(key); path && *path) {
      const fs::path file(path);
      if (file.filename() == file) return profile_directory(group) / file;
      return file.is_absolute() ? file : root_ / file;
    }
  }
  if (group == "planner") return layout.planner_config;
  if (group == "vla") {
    if (!layout.vla || !layout.vla_config.empty()) return layout.vla_config;
    const auto reference = reference_config();
    if (!fs::is_regular_file(reference)) return {};
    try {
      const auto modified = fs::last_write_time(reference);
      if (reference_defaults_.file != reference || reference_defaults_.modified != modified) {
        const auto config = YAML::LoadFile(reference.string());
        const auto resolve = [&](const char* target) {
          const auto common = config["vla_config"].as<std::string>("");
          if (!common.empty() || !config["vla_configs"]) return common;
          return config["vla_configs"][target].as<std::string>("");
        };
        reference_defaults_ = {reference, modified, resolve("robot"), resolve("simulator")};
      }
      const auto& selected = sim_target() ? reference_defaults_.simulator : reference_defaults_.robot;
      if (selected.empty()) return {};
      const auto file = (reference.parent_path() / selected).lexically_normal();
      const auto local = local_inference_dir() / file.filename();
      return fs::is_regular_file(local) ? local : file;
    } catch (const YAML::Exception&) { return {}; }
  }
  if (group == "wbc") return layout.wbc_config;
  if (group == "retarget") return layout.retarget_config;
  return layout.reference_config;
}
// Clients select filenames only. A trusted startup profile or installed body
// can additionally expose exactly one file per group outside configs/.
fs::path Workbench::profile_path(const std::string& group, const std::string& name) const {
  const auto selected = configured_profile(group);
  if (!selected.empty() && selected.filename() == name) return selected;
  if (group == "vla" && fs::is_regular_file(local_inference_dir() / name))
    return local_inference_dir() / name;
  const auto file = profile_directory(group) / name;
  if (group == "planner" && sim_target() && !fs::exists(file)) {
    const auto example = catalog().at("presets").value("replay", Json::object());
    if (example.value("assembly", "") == runtime_assembly().id && example.value("planner_config", "") == name)
      return root_ / "src/motion/planner/examples" / runtime_layout().robot / name;
  }
  return file;
}
fs::path Workbench::checked_profile(const std::string& group, const std::string& name) const {
  const fs::path file(name);
  const bool extension = group == "retarget" ? file.extension() == ".json" :
                         file.extension() == ".yaml" || file.extension() == ".yml";
  if (name.empty() || file.filename() != file || !extension || name.find('\0') != std::string::npos)
    throw std::runtime_error("无效的 " + group + " 配置名称");
  const auto path = profile_path(group, name);
  if (!fs::is_regular_file(path) ||
      ((path.parent_path() == profile_directory(group) || (group == "vla" && path.parent_path() == local_inference_dir()) ||
        path != configured_profile(group)) &&
       fs::canonical(path).parent_path() != fs::canonical(path.parent_path())))
    throw std::runtime_error("找不到已注册的 " + group + " 配置 " + name);
  metadata_.read(path, sim_target() ? "simulator" : "robot");
  return path;
}
fs::path Workbench::reference_config() const {
  const auto path = configured_profile("reference");
  return path.empty() ? profile_directory("reference") / "reference.yaml" : path;
}
fs::path Workbench::executable(const std::string& package, const std::string& name) const {
  return install_root(root_) / package / "lib" / package / name;
}
bool Workbench::installed(const std::string& package, const std::string& name) const {
  return access(executable(package, name).c_str(), X_OK) == 0;
}
std::string Workbench::voice_socket_path() const {
  if (sim_target()) {
    // Isolated demos never forward events to a deployed speaker.
    const auto* preset = std::getenv("SIM2REAL_SIM_PRESET");
    if (!preset_.empty() || (preset && std::string(preset) == "1"))
      return {};
    if (const auto* dest = std::getenv("SIM2REAL_SIM_VOICE_SOCKET"); dest && *dest)
      return fs::path(dest).is_absolute() ? dest : std::string{};
  }
  return robot::common::voice_socket();
}

bool Workbench::voice_available() const {
  using namespace std::chrono;
  const auto path = voice_socket_path();
  if (path.empty()) return false;
  try {
    if (!fs::is_socket(path)) return false;
    const auto status = read_json(path + ".json");
    const auto age = duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count() -
                     status.at("mono_ms").get<int64_t>();
    return age >= 0 && age < 3000 && status.at("ready") == true &&
           status.at("robot") == runtime_layout().robot;
  } catch (const std::exception&) { return false; }
}
bool Workbench::module_supported(const std::string& task) const {
  if (task == "planner" || task == "retarget") {
    if (!installed("robot_reference", "reference_node") || !fs::is_regular_file(reference_config()))
      return false;
    // VLA shares the Reference process and task ID with Retarget.
    if (task == "planner") return runtime_layout().planner;
    return !selected_retarget_config().empty() || vla_target_supported();
  }
  if (task == "smpl") {
    const auto data = install_root(root_) / "robot_human_input/share/robot_human_input/data";
    // PICO preview reads raw body samples independently of robot policy inputs.
    return installed("robot_human_input", "smpl_viewer") &&
           fs::is_regular_file(data / "smplh_viewer/manifest.json");
  }
  if (task == "camera") return installed("robot_camera", "camera_viewer");
  if (task == "collection")
    return installed("robot_recorder", "episode_recorder") && fs::is_regular_file(recorder_base_profile()) && !recording_presets().empty();
  if (task == "export")
    return runtime_layout().dataset_export && fs::is_regular_file(robot_data_config(root_, runtime_layout().robot, "export.yaml")) &&
           fs::is_regular_file(install_root(root_) /
                               "robot_dataset_tools/share/robot_dataset_tools/python/robot_dataset_tools/"
                               "lerobot_convert.py") &&
           fs::is_regular_file(root_ / "scripts/collection/convert.py");
  if (task == "wbc") return installed("robot_wbc", "wbc_node") && !wbc_configs().empty();
  if (task == "simulator")
    return installed("robot_simulator", "simulator_node") &&
           fs::is_regular_file(runtime_layout().simulation_model);
  return false;
}
Json Workbench::policy_info() const {
  if (!installed("robot_wbc", "wbc_node")) return Json::object();
  try {
    const auto path = wbc_config_path(selected_wbc_config());
    const auto& asset = runtime_assembly().asset;
    return wbc_info_.describe(root_, executable("robot_wbc", "wbc_node"), path, asset);
  } catch (const std::exception& e) {
    return {{"ready", false}, {"error", e.what()}};
  }
}
Json Workbench::reference_info() const {
  if (!installed("robot_reference", "reference_node")) return Json::object();
  return reference_info_.describe(root_, executable("robot_reference", "reference_node"));
}
Json Workbench::input_spec(const std::string& id) const {
  const auto& inputs = catalog().at("inputs");
  if (!inputs.contains(id)) throw std::runtime_error("人体输入未注册");
  return inputs.at(id);
}
Json Workbench::input_capabilities(const std::string& id) const {
  const auto sources = reference_info().value("input_capabilities", Json::object());
  auto caps = sources.value(id, Json::object());
  if (input_spec(id).contains("clip")) caps["clip"] = true;
  return caps;
}
Json Workbench::input_sources() const {
  Json result = Json::object();
  const auto ids = reference_info().value("input_sources", std::vector<std::string>{});
  for (const auto& id : ids) {
    if (!catalog().at("inputs").contains(id)) continue;
    const auto spec = input_spec(id);
    if (spec.value("simulator", false) && !sim_target()) continue;
    if (spec.contains("assemblies") &&
        !includes_value(spec.at("assemblies"), target_config().at("assembly")))
      continue;
    result[id] = spec.at("label");
  }
  return result;
}
bool Workbench::standalone_planner() const {
  if (reference_mode() != "planner") return false;
  if (selected_retarget_config().empty()) return true;
  try {
    const auto plan = YAML::LoadFile(planner_config_path(selected_planner_config()).string());
    return plan["planner_only"].as<bool>(false);
  } catch (const std::exception&) {
    return false;
  }
}
Json Workbench::target_config() const {
  auto value = read_json(state_ / "target.json");
  if (!preset_.empty()) {
    value["target"] = "simulator";
    value["assembly"] = preset_.at("assembly");
    if (!value.contains("scene")) value["scene"] = "scene_001";
  }
  for (const auto* key : {"target", "assembly"})
    if (overrides_.contains(key)) value[key] = overrides_.at(key);
  const char* name = std::getenv("SIM2REAL_ROBOT");
  const auto& initial = robot::description::body_layout(name && *name ? name : robot::description::legacy_robot);
  const char* hand = std::getenv("SIM2REAL_HAND");
  const auto assembly = value.contains("assembly") ? value.at("assembly").get<std::string>()
      : assembly_id(initial.robot, hand && *hand ? hand : initial.hand_id);
  const auto& profile = assembly_profile(assembly);
  if (value.value("target", "") != "simulator")
    return {{"target", "robot"}, {"scene", "empty"}, {"assembly", assembly}};
  const auto scene = value.value("scene", "empty");
  return {{"target", "simulator"},
          {"scene", !robot::description::hand_layout(profile.layout).scene_model.empty() && scene == "scene_001" ? scene : "empty"},
          {"assembly", assembly}};
}
bool Workbench::sim_target() const {
  return target_config().value("target", "") == "simulator";
}
bool Workbench::body_only() const {
  return !runtime_assembly().hands;
}
fs::path Workbench::wbc_selection_file() const {
  const auto target = target_config();
  return state_ / ("wbc-config-" + target.at("target").get<std::string>() + "-" +
                   target.at("assembly").get<std::string>() + ".json");
}
std::string Workbench::selected_wbc_config() const {
  if (overrides_.contains("wbc_config")) return overrides_.at("wbc_config").get<std::string>();
  auto fallback = configured_profile("wbc").filename().string();
  if (fallback.empty())
    fallback = catalog().value("wbc_default", "");
  return read_json(wbc_selection_file()).value("config", preset_.value("wbc_config", fallback));
}
fs::path Workbench::wbc_config_path(const std::string& name) const {
  const auto path = checked_profile("wbc", name);
  wbc_profiles_.validate(root_, executable("robot_wbc", "wbc_node"), path, runtime_layout().robot,
                         sim_target() ? "simulator" : "robot");
  return path;
}
fs::path Workbench::reference_selection_file() const {
  const auto target = target_config();
  return state_ / ("reference-" + target.at("target").get<std::string>() + "-" +
                   target.at("assembly").get<std::string>() + ".json");
}
fs::path Workbench::retarget_selection_file() const {
  const auto target = target_config();
  return state_ / ("retarget-config-" + target.at("target").get<std::string>() + "-" +
                   target.at("assembly").get<std::string>() +
                   (input_source() == catalog().at("default_input") ? "" : "-" + input_source()) + ".json");
}
fs::path Workbench::input_selection_file() const {
  const auto t = target_config();
  return state_ / ("input-source-" + t.at("target").get<std::string>() + "-" +
                   t.at("assembly").get<std::string>() + ".json");
}
std::string Workbench::input_source() const {
  const auto fallback = catalog().at("default_input").get<std::string>();
  const auto id = read_json(input_selection_file()).value("source", preset_.value("input_source", fallback));
  const auto& inputs = catalog().at("inputs");
  // A target or assembly filter may leave only one choice, even for a multi-input robot.
  if (inputs.size() > 1) {
    const auto available = input_sources();
    if (available.size() == 1) return available.begin().key();
  }
  return inputs.contains(id) ? id : fallback;
}

std::string Workbench::selected_retarget_config() const {
  if (overrides_.contains("retarget_config")) return overrides_.at("retarget_config").get<std::string>();
  const auto selection = read_json(reference_selection_file());
  if (selection.value("source", "") == "retarget+planner" && selection.contains("hybrid_retarget_config"))
    return selection.at("hybrid_retarget_config").get<std::string>();
  auto fallback = configured_profile("retarget").filename().string();
  if (fallback.empty()) {
    const auto name = catalog().value("retarget_default", "");
    if (fs::is_regular_file(profile_directory("retarget") / name)) fallback = name;
  }
  return read_json(retarget_selection_file())
      .value("config",
             input_spec(input_source()).value("config", preset_.value("retarget_config", fallback)));
}
std::string Workbench::loaded_retarget_config(const Json& module) const {
  // A live mode switch does not replace the solver already loaded by Reference.
  if (module.value("active", false) && module.value("owned", false)) {
    const auto args = module.value("command", std::vector<std::string>{});
    const auto flag = std::find(args.begin(), args.end(), "--retarget-config");
    if (flag != args.end() && std::next(flag) != args.end())
      return fs::path(*std::next(flag)).filename().string();
  }
  return selected_retarget_config();
}
std::string Workbench::retarget_height_mode(const std::string& name) const {
  if (name.empty()) return "none";
  // Keep status readable when a selected profile is missing. Its normal
  // validation still runs before both preflight and launch.
  std::string backend;
  try {
    backend = read_json(checked_profile("retarget", name)).value("backend", "ik");
  } catch (const std::exception&) {
    return "none";
  }
  const auto modes = reference_info().value("retarget_height_modes", Json::object());
  return modes.value(backend, "optional");
}
fs::path Workbench::retarget_config_path(const std::string& name, const std::string& input) const {
  const auto path = checked_profile("retarget", name);
  const auto config = read_json(path);
  if (config.value("schema", "") != "sim2real_native_retarget_v1" ||
      config.value("robot", "") != runtime_layout().robot)
    throw std::runtime_error("请选择当前机器人的 Retarget 配置，而非 IK 标定参数文件");
  const auto source = input.empty() ? input_source() : input;
  const auto spec = input_spec(source);
  if (spec.contains("backends") && !includes_value(spec.at("backends"), config.value("backend", "ik")))
    throw std::runtime_error("人体输入不支持该 Retarget 后端");
  if (config.contains("input_source") && config.at("input_source") != source)
    throw std::runtime_error("Retarget 配置与动作来源不匹配");
  return path;
}
std::vector<std::string> Workbench::profile_names(const std::string& group, const std::string& input) const {
  std::vector<std::string> names;
  const auto directory = profile_directory(group);
  std::map<std::string, int> order;
  const auto add = [&](const std::string& name) {
    if (order.count(name)) return;
    try {
      if (group == "retarget") {
        const auto profile = read_json(retarget_config_path(name, input));
        if (!includes_value(reference_info().value("retarget", Json::array()), profile.value("backend", "ik")))
          return;
      } else if (group == "planner") planner_profile(name);
      else if (group == "vla") vla_protocol(name);
      else wbc_config_path(name);
      order[name] = profile_metadata(group, name).value("order", 1000);
      names.push_back(name);
    } catch (const std::exception&) {
      // Selections outside the active module catalog are not launchable.
    }
  };
  const auto scan = [&](const fs::path& dir) {
    std::error_code ec;
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
      add(it->path().filename().string());
  };
  scan(directory);
  if (group == "vla") scan(local_inference_dir());
  if (group == "planner" && sim_target()) {
    const auto example = catalog().at("presets").value("replay", Json::object());
    const auto name = example.value("planner_config", "");
    if (example.value("assembly", "") == runtime_assembly().id && !name.empty() &&
        std::find(names.begin(), names.end(), name) == names.end()) add(name);
  }
  const auto selected = configured_profile(group).filename().string();
  if (!selected.empty() && std::find(names.begin(), names.end(), selected) == names.end()) add(selected);
  std::sort(names.begin(), names.end(), [&](const auto& left, const auto& right) {
    return std::tie(order.at(left), left) < std::tie(order.at(right), right);
  });
  return names;
}
Json Workbench::retarget_configs(const std::string& input) const {
  return profile_names("retarget", input);
}

Json Workbench::hybrid_retarget_configs(const std::string& input) const {
  Json choices = Json::array();
  if (!runtime_layout().planner || input_spec(input).value("retarget_only", false) ||
      !input_capabilities(input).value("supports_hybrid", false))
    return choices;
  const auto info = reference_info();
  const auto backends = info.value("hybrid_retarget", Json::array());
  const auto robots = info.value("hybrid_robots", Json::object());
  for (const auto& item : retarget_configs(input)) {
    const auto name = item.get<std::string>();
    if (overrides_.contains("retarget_config") && overrides_.at("retarget_config") != name) continue;
    const auto backend = read_json(profile_path("retarget", name)).value("backend", "ik");
    if (includes_value(backends, backend) &&
        (!robots.contains(backend) || includes_value(robots.at(backend), runtime_layout().robot)))
      choices.push_back(name);
  }
  return choices;
}

std::string Workbench::selected_planner_config() const {
  if (overrides_.contains("planner_config")) return overrides_.at("planner_config").get<std::string>();
  if (!runtime_layout().planner) return "";
  auto fallback = configured_profile("planner").filename().string();
  if (fallback.empty() && sim_target()) {
    const auto replay = catalog().at("presets").value("replay", Json::object());
    if (replay.value("assembly", "") == runtime_assembly().id)
      fallback = replay.value("planner_config", "");
  }
  auto selected = read_json(reference_selection_file()).value("config", preset_.value("planner_config", fallback));
  if (!selected.empty() || !preset_.empty()) return selected;
  const auto name = catalog().value("planner_default", "");
  if (!name.empty() && includes_value(planner_configs(), name)) return name;
  return "";
}
fs::path Workbench::planner_config_path(const std::string& name) const {
  return checked_profile("planner", name);
}
YAML::Node Workbench::planner_profile(const std::string& name) const {
  const auto profile = YAML::LoadFile(planner_config_path(name).string());
  // Legacy profiles omitted the robot. Never infer an external layout for them.
  if (profile["robot"].as<std::string>(robot::description::legacy_robot) != runtime_layout().robot)
    throw std::runtime_error("Planner 配置与当前机型不匹配");
  const auto targets =
      profile["allowed_targets"].as<std::vector<std::string>>(std::vector<std::string>{"simulator"});
  const std::string target = sim_target() ? "simulator" : "robot";
  if (std::find(targets.begin(), targets.end(), target) == targets.end())
    throw std::runtime_error("当前 Planner 配置不允许运行目标 " + target + "，请检查 allowed_targets");
  if ((profile["planner_only"].as<bool>(false) || selected_retarget_config().empty()) && !body_only())
    throw std::runtime_error("独立 Planner 需要无手部装配的机型");
  const auto backends = reference_info().value("planner", Json::array());
  if (!includes_value(backends, profile["backend"].as<std::string>()))
    throw std::runtime_error("当前 Reference 未安装指定 Planner 后端");
  return profile;
}
bool Workbench::hybrid_allowed(const YAML::Node& profile) const {
  return (sim_target() || profile["allow_hybrid_robot"].as<bool>(false)) &&
         !profile["planner_only"].as<bool>(false) && profile["allow_hybrid"].as<bool>(false);
}
Json Workbench::planner_configs(bool hybrid) const {
  if (!runtime_layout().planner || input_spec(input_source()).value("retarget_only", false))
    return Json::array();
  auto names = profile_names("planner");
  if (hybrid)
    names.erase(std::remove_if(names.begin(), names.end(), [&](const auto& name) {
      try {
        return !hybrid_allowed(planner_profile(name));
      } catch (const std::exception&) {
        return true;
      }
    }), names.end());
  return names;
}
void Workbench::check_planner_wbc() const {
  const auto info = policy_info();
  const auto planner = YAML::LoadFile(planner_config_path(selected_planner_config()).string());
  if (supports_planner(info, planner["backend"].as<std::string>())) return;
  throw std::runtime_error("Planner 与所选控制器参考类型不兼容，请选择支持该输入的跟踪策略");
}
void Workbench::check_planner_target() const {
  planner_profile(selected_planner_config());
}
void Workbench::check_hybrid_config(const std::string& planner, const std::string& retarget) const {
  if (!hybrid_allowed(planner_profile(planner)) ||
      !includes_value(hybrid_retarget_configs(input_source()), retarget))
    throw std::runtime_error(
        "联合 IK 需要兼容的人体输入、重定向后端、关节参考和允许当前目标使用 Hybrid 的 Planner");
}

bool Workbench::localized_root_selected() const {
  return policy_info().value("localized_root", false);
}
Json Workbench::wbc_configs() const {
  if (!installed("robot_wbc", "wbc_node")) return Json::array();
  return profile_names("wbc");
}

}  // namespace wb
