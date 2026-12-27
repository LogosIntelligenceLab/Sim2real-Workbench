#include "discovery.hpp"
#include <ament_index_cpp/get_resource.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cstdlib>
#include <regex>
#include <sstream>
#include "runner.hpp"

namespace wb {

Json yaml_document(const YAML::Node& node) {
  if (node.IsMap()) {
    Json value = Json::object();
    for (const auto& item : node) value[item.first.as<std::string>()] = yaml_document(item.second);
    return value;
  }
  if (node.IsSequence()) {
    Json value = Json::array();
    for (const auto& item : node) value.push_back(yaml_document(item));
    return value;
  }
  if (node.IsNull()) return nullptr;
  const auto scalar = node.as<std::string>();
  if (scalar == "true") return true;
  if (scalar == "false") return false;
  if (std::regex_match(scalar, std::regex("-?[0-9]+"))) return std::stoll(scalar);
  if (std::regex_match(scalar, std::regex("-?[0-9]+\\.[0-9]+"))) return std::stod(scalar);
  return scalar;
}

// A workspace deployment owns its complete configuration. Independently
// registered bodies can ship the same files in their package share.
fs::path robot_config_dir(const fs::path& root, const std::string& robot) {
  const auto dir = root / "configs/robots" / robot;
  if (fs::is_directory(dir)) return dir;
  std::string package, prefix;
  if (ament_index_cpp::get_resource("robot_bodies", robot, package, &prefix)) {
    package = package.substr(0, package.find_first_of("\r\n"));
    if (!std::regex_match(package, std::regex("[a-zA-Z][a-zA-Z0-9_-]*")))
      throw std::runtime_error("Invalid robot package: " + robot);
    return fs::path(prefix) / "share" / package / "configs";
  }
  return dir;
}

fs::path robot_data_config(const fs::path& root, const std::string& robot, const std::string& filename) {
  const auto local = root / "configs/local" / robot / filename;
  if (fs::exists(local) || fs::is_symlink(local)) return local;
  return robot_config_dir(root, robot) / filename;
}

// Launch defaults come from robot.yaml. Display metadata cannot select an
// executable or add a backend that wasn't discovered in the installed modules.
Json load_catalog(const fs::path& root, const std::string& robot, bool examples) {
  const auto path = robot_config_dir(root, robot) / "robot.yaml";
  Json catalog = {{"schema_version", 1}, {"robot", robot}, {"default_input", "vr"},
                  {"inputs", {{"vr", {{"label", "VR"}}}}}, {"presets", Json::object()},
                  {"planner", Json::object()}, {"policies", Json::object()}, {"retarget", Json::object()},
                  {"inference", Json::object()}};
  if (fs::exists(path)) {
    const auto config = YAML::LoadFile(path.string());
    if (config["schema_version"].as<int>(0) != 1 || config["robot"].as<std::string>("") != robot)
      throw std::runtime_error("Invalid robot configuration: " + path.string());
    const auto ui = config["workbench"];
    if (ui) {
      if (!ui.IsMap()) throw std::runtime_error("Expected workbench settings in " + path.string());
      for (auto key : {"default_input", "inputs", "presets"})
        if (ui[key]) catalog[key] = yaml_document(ui[key]);
    }
    for (const std::string group : {"wbc", "planner", "retarget"}) {
      const auto entry = config[group + "_config"];
      if (entry) catalog[group + "_default"] = fs::path(entry.as<std::string>()).filename().string();
    }
  }
  auto demo = root / "src/workbench/examples" / robot / "presets.json";
  if (examples && !fs::exists(demo))
    demo = install_root(root) / "robot_workbench/share/robot_workbench/examples" / robot / "presets.json";
  if (examples && fs::is_regular_file(demo)) {
    const auto presets = read_json(demo);
    for (auto key : {"presets", "inputs"}) catalog[key].update(presets.at(key));
  }
  if (catalog.value("schema_version", 0) != 1 || catalog.at("robot") != robot ||
      !catalog.at("inputs").contains(catalog.value("default_input", "")))
    throw std::runtime_error("Invalid Workbench catalog: " + path.string());
  for (const auto* section : {"presets", "inputs"}) {
    for (auto it = catalog.at(section).begin(); it != catalog.at(section).end(); ++it) {
      if (!std::regex_match(it.key(), std::regex("[a-z][a-z0-9_-]*")))
        throw std::runtime_error("Invalid catalog identifier");
      for (const auto* field : {"config", "clip", "wbc_config", "retarget_config", "planner_config"}) {
        if (!it->contains(field)) continue;
        const auto name = it->at(field).get<std::string>();
        if (name.empty() || name == "." || name == ".." || fs::path(name).filename() != name)
          throw std::runtime_error("Expected a catalog filename");
      }
    }
  }
  return catalog;
}

Json ProfileMetadata::read(const fs::path& path, const std::string& target) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto modified = fs::last_write_time(path);
  auto cached = cache_.find(path);
  if (cached == cache_.end() || cached->second.modified != modified) {
    const auto document = YAML::LoadFile(path.string());
    if (!document.IsMap()) throw std::runtime_error("Expected a profile mapping");
    Entry entry;
    entry.modified = modified;
    if (document["allowed_targets"]) {
      entry.targets = document["allowed_targets"].as<std::vector<std::string>>();
      for (const auto& value : *entry.targets)
        if (value != "robot" && value != "simulator") throw std::runtime_error("Invalid profile target");
    }
    if (const auto ui = document["workbench"]) {
      if (!ui.IsMap()) throw std::runtime_error("Expected workbench profile metadata");
      for (const auto key : {"label", "label_en", "description", "description_en", "url"}) {
        if (!ui[key]) continue;
        const auto text = ui[key].as<std::string>();
        if (std::string(key) == "url" && text.rfind("https://", 0) != 0 && text.rfind("http://", 0) != 0)
          continue;
        entry.display[key] = text;
      }
      if (ui["order"]) entry.display["order"] = ui["order"].as<int>();
    }
    cached = cache_.insert_or_assign(path, std::move(entry)).first;
  }
  const auto& allowed = cached->second.targets;
  if (allowed && std::find(allowed->begin(), allowed->end(), target) == allowed->end())
    throw std::runtime_error("Profile does not support target " + target);
  return cached->second.display;
}

// Body profiles are discovered once per process. Asset aliases are not
// assembly IDs and must never be accepted as state directory names.
const std::vector<Assembly>& assemblies() {
  static const auto registered = [] {
    std::vector<Assembly> result;
    for (const auto& id : robot::description::body_ids()) {
      const auto& layout = robot::description::assembly_layout(id, "");
      result.push_back({id, layout.label, layout.asset, layout, false});
      for (const auto& hand : robot::description::hand_ids(id)) {
        const auto& selected = robot::description::assembly_layout(id, hand);
        result.push_back({id + "_" + hand, layout.label + " + " + selected.hand_label,
                          selected.hand_asset, selected, true});
      }
    }
    return result;
  }();
  return registered;
}

std::string assembly_id(const std::string& robot, const std::string& hand) {
  const auto& selected = robot::description::assembly_layout(robot, hand);
  return selected.hand_assembly ? robot + "_" + selected.hand_id : robot;
}
const Assembly& assembly_profile(const std::string& id) {
  for (const auto& profile : assemblies())
    if (profile.id == id) return profile;
  throw std::runtime_error("未知机器人装配 " + id + "，请检查机器人描述包和工作台状态目录");
}
bool includes_value(const Json& values, const Json& item) {
  return std::find(values.begin(), values.end(), item) != values.end();
}

// Native tools can log to stderr. Accept only a single versioned JSON record
// and reject disagreement between process status and the readiness field.
Json probe_json(const fs::path& root, const std::vector<std::string>& cmd, int timeout) {
  int status = -1;
  const auto output = run_child_command(root, cmd, timeout, &status);
  std::istringstream lines(output);
  std::string line;
  Json result;
  while (std::getline(lines, line)) {
    const auto value = Json::parse(line, nullptr, false);
    if (!value.is_object() || value.value("schema_version", 0) != 1) continue;
    if (!result.is_null()) throw std::runtime_error("Multiple component reports");
    result = value;
  }
  if (!result.is_object() || status < 0 || result.value("ready", true) != (status == 0))
    throw std::runtime_error("Invalid component report: " + output.substr(0, 360));
  return result;
}

Json DescriptorCache::describe(const fs::path& root, const fs::path& binary, const fs::path& config,
                               const std::string& asset) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::vector<std::string> key = {binary.string(), config.string(), asset};
  if (key == key_ && !files_.empty() && std::all_of(files_.begin(), files_.end(), [](const auto& file) {
        return stamp(file.first) == file.second;
      }))
    return value_;
  files_.clear();
  key_ = key;
  files_[binary] = stamp(binary);
  try {
    std::vector<std::string> cmd = {binary.string(), "--describe"};
    if (!config.empty()) {
      files_[config] = stamp(config);
      const auto profile = YAML::LoadFile(config.string());
      for (const auto& entry : profile["policies"]) {
        if (!entry.second["policy_config"]) continue;
        const auto path = config.parent_path() / entry.second["policy_config"].as<std::string>();
        files_[path] = stamp(path);
      }
      cmd.insert(cmd.end(), {"--config", config.string(), "--motion-ros-asset", asset});
    }
    value_ = probe_json(root, cmd, 5);
  } catch (const std::exception& e) {
    value_ = {{"ready", false}, {"error", e.what()}};
  }
  return value_;
}

// Modules own the list of artifacts and compatibility rules. Only the selected
// profile is allowed to supply a custom path, relative to its own directory.
std::optional<fs::path> retarget_asset(const fs::path& root, const fs::path& config,
                                      const Json& profile, const Json& info) {
  const auto backend = profile.value("backend", "ik");
  const auto assets = info.value("retarget_assets", Json::object());
  if (!assets.contains(backend)) return {};
  const auto requested = profile.at(backend).at("assets").get<std::string>();
  if (!requested.empty() && requested.rfind("${", 0) != 0) return config.parent_path() / requested;
  const auto& spec = assets.at(backend);
  if (spec.contains("robot") && profile.contains("robot") && spec.at("robot") != profile.at("robot"))
    throw std::runtime_error("请为当前机型提供匹配的模型清单");
  const auto env = spec.at("env").get<std::string>();
  if (const char* value = std::getenv(env.c_str()); value && *value) return root / value;
  return root / "checkpoints" / spec.at("default").get<std::string>();
}

bool supports_planner(const Json& policy, const std::string& backend) {
  const auto ids = policy.value("planner_backends", Json::array());
  return policy.value("ready", false) && ids.is_array() &&
         (includes_value(ids, "*") || includes_value(ids, backend));
}

void WbcProfiles::validate(const fs::path& root, const fs::path& binary, const fs::path& path,
                           const std::string& robot, const std::string& target) const {
  const auto catalog = catalog_.describe(root, binary);
  if (!catalog.value("ready", false) || !catalog.contains("backends") || !catalog.at("backends").is_array())
    throw std::runtime_error("无法读取已安装的控制器后端");
  const auto& backends = catalog.at("backends");
  std::lock_guard<std::mutex> lock(mutex_);
  const auto modified = fs::last_write_time(path);
  auto found = profiles_.find(path);
  if (found == profiles_.end() || found->second.modified != modified) {
    const auto config = YAML::LoadFile(path.string());
    Profile entry{modified, config["robot"].as<std::string>(), {}, {}};
    const auto policies = config["policies"];
    if (!policies.IsMap() || !policies.size()) throw std::runtime_error("控制配置缺少策略");
    // Legacy "type" aliases are resolved by the selected WBC's native probe.
    for (const auto& policy : policies) {
      if (policy.second["backend"]) entry.backends.push_back(policy.second["backend"].as<std::string>());
      if (policy.second["allowed_targets"])
        entry.policy_targets.push_back(policy.second["allowed_targets"].as<std::vector<std::string>>());
    }
    found = profiles_.insert_or_assign(path, std::move(entry)).first;
  }
  const auto& profile = found->second;
  if (profile.robot != robot) throw std::runtime_error("控制配置与机器人型号不匹配");
  for (const auto& allowed : profile.policy_targets)
    if (std::find(allowed.begin(), allowed.end(), target) == allowed.end())
      throw std::runtime_error("WBC policy does not support target " + target);
  for (const auto& id : profile.backends) {
    const auto supports = [&](const Json& backend) {
      return backend.value("id", "") == id &&
             (!backend.contains("robots") || includes_value(backend.at("robots"), robot));
    };
    if (std::none_of(backends.begin(), backends.end(), supports))
      throw std::runtime_error("当前控制器未安装兼容的策略后端 " + id);
  }
}

}  // namespace wb
