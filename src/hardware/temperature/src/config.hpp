#pragma once
#include <robot_hardware/temperature_driver.hpp>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <set>

namespace temperature {
namespace api = robot_hardware::temperature;
namespace fs = std::filesystem;

struct SourceConfig {
  std::string id, driver, file, zh, en;
  double timeout;
  bool required;
  api::Monitor::Groups limits;
};
struct Config {
  std::string robot;
  double hz, startup, repeat, log_hz;
  bool alarms, voice, logging;
  std::vector<SourceConfig> sources;
};

inline void keys(const YAML::Node& node, std::set<std::string> allowed) {
  if (!node.IsMap()) throw std::invalid_argument("expected settings map");
  for (const auto& entry : node) {
    const auto k = entry.first.as<std::string>();
    if (!allowed.erase(k)) throw std::invalid_argument("unknown or duplicate setting: " + k);
  }
}
template<class T>
T option(const YAML::Node& node, const char* key, T fallback) {
  return node[key] ? node[key].as<T>() : fallback;
}
inline double positive(const YAML::Node& node, const char* key, double fallback) {
  const double value = option(node, key, fallback);
  if (!std::isfinite(value) || value <= 0) throw std::invalid_argument(std::string("invalid ") + key);
  return value;
}
inline bool identifier(const std::string& id) {
  return !id.empty() && id.size() <= 64 && id.front() >= 'a' && id.front() <= 'z' &&
         id.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") == std::string::npos;
}
inline Config load_config(const fs::path& path, const std::string& robot, const std::string& provider) {
  const auto y = YAML::LoadFile(path.string());
  keys(y, {"check_hz","state_timeout_s","startup_timeout_s","alarm","logging","sources"});
  if (!identifier(robot)) throw std::invalid_argument("invalid robot ID");
  Config c;
  c.robot = robot;
  c.hz = positive(y, "check_hz", 10);
  if (c.hz < 1 || c.hz > 100) throw std::invalid_argument("check_hz outside 1..100");
  c.startup = positive(y, "startup_timeout_s", 60);
  const double timeout = positive(y, "state_timeout_s", 1);
  const auto alarm = y["alarm"], logging = y["logging"];
  keys(alarm, {"enabled","voice","repeat_s"});
  keys(logging, {"enabled","frequency_hz"});
  c.alarms = option(alarm, "enabled", true);
  c.voice = option(alarm, "voice", true);
  c.repeat = positive(alarm, "repeat_s", 10);
  c.logging = option(logging, "enabled", true);
  c.log_hz = positive(logging, "frequency_hz", 1);
  const auto sources = y["sources"];
  if (!sources.IsMap() || !sources.size()) throw std::invalid_argument("expected temperature sources");
  std::set<std::string> ids;
  for (const auto& item : sources) {
    SourceConfig s;
    s.id = item.first.as<std::string>();
    if (!identifier(s.id) || !ids.insert(s.id).second) throw std::invalid_argument("invalid or duplicate source " + s.id);
    const auto settings = item.second;
    keys(settings, {"driver","driver_config","required","label","state_timeout_s","thresholds","observe_only"});
    s.driver = settings["driver"].as<std::string>();
    if (s.driver == "profile") s.driver = provider;
    if (!identifier(s.driver)) throw std::invalid_argument("missing or invalid driver for " + s.id);
    const auto file = settings["driver_config"].as<std::string>("temperature-" + s.driver + ".yaml");
    if (file.empty()) throw std::invalid_argument("empty driver_config for " + s.id);
    const auto resolved = path.parent_path() / file;
    if (settings["driver_config"] || fs::exists(resolved)) s.file = resolved.string();
    s.required = option(settings, "required", true);
    s.timeout = positive(settings, "state_timeout_s", timeout);
    if (s.timeout < 1 / c.hz) throw std::invalid_argument("timeout shorter than sampling interval");
    auto label = settings["label"];
    if (label) keys(label, {"zh-CN","en"});
    s.zh = label ? label["zh-CN"].as<std::string>() : s.id;
    s.en = label ? label["en"].as<std::string>() : s.id;
    if (s.zh.empty() || s.en.empty()) throw std::invalid_argument("empty label for " + s.id);
    const auto groups = settings["thresholds"];
    const bool observe = option(settings, "observe_only", false);
    if (observe == bool(groups) || (!observe && (!groups.IsMap() || !groups.size())))
      throw std::invalid_argument(s.id + " requires either thresholds or observe_only: true");
    if (groups) for (const auto& entry : groups) {
      const auto group = entry.first.as<std::string>();
      keys(entry.second, {"warn_above_c","clear_below_c"});
      api::Limits limits{entry.second["warn_above_c"].as<double>(), entry.second["clear_below_c"].as<double>()};
      limits.validate();
      if (!identifier(group) || !s.limits.emplace(group, limits).second)
        throw std::invalid_argument("invalid or duplicate threshold group: " + group);
    }
    c.sources.push_back(std::move(s));
  }
  return c;
}
}  // namespace temperature
