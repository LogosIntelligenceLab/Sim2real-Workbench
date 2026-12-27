#pragma once
#include "hand_core.hpp"
#include <cstdlib>
#include <filesystem>
#include <regex>

namespace hand {
struct Settings {
  hand::Config bridge;
  YAML::Node options;
};

inline void check_map(const YAML::Node& map) {
  if (!map.IsMap()) throw std::invalid_argument("invalid hand configuration: expected a mapping");
  std::set<std::string> keys;
  for (const auto& pair : map) {
    if (!keys.insert(pair.first.as<std::string>()).second)
      throw std::invalid_argument("duplicate hand configuration field");
    if (pair.second.IsMap()) check_map(pair.second);
  }
}

// Per-installation limits may only narrow the registered working range.
// The normal device range check still runs on every connection.
inline void restrict_positions(robot::description::HandSide& side, const YAML::Node& limits) {
  if (!limits.IsMap() || !limits.size()) throw std::invalid_argument("expected position_limits_rad mapping");
  for (const auto& pair : limits) {
    const auto name = pair.first.as<std::string>();
    const auto found = std::find(side.joints.begin(), side.joints.end(), name);
    const auto& bounds = pair.second;
    if (found == side.joints.end() || !bounds.IsSequence() || bounds.size() != 2)
      throw std::invalid_argument("invalid hand limit entry: " + name);
    const size_t i = found - side.joints.begin();
    const auto low = bounds[0].as<float>(), high = bounds[1].as<float>();
    if (!std::isfinite(low) || !std::isfinite(high) || low >= high ||
        low < side.lower[i] || high > side.upper[i] || low > side.rest[i] || high < side.rest[i])
      throw std::invalid_argument("hand limits must stay inside assembly and include rest: " + name);
    side.lower[i] = low;
    side.upper[i] = high;
  }
}

inline Settings load(const std::string& path, std::string hand_id, const std::string& instance) {
  auto y = YAML::LoadFile(path);
  check_map(y);
  if (!instance.empty()) {
    if (!y[instance]) throw std::invalid_argument("unknown hand instance: " + instance);
    y.reset(y[instance]);
    check_map(y);
    if (y["name"] && y["name"].as<std::string>() != instance)
      throw std::invalid_argument("hand configuration name does not match service instance");
    y["name"] = instance;
  }
  std::set<std::string> expected{"robot", "namespace", "name", "rate_hz", "command_timeout_s",
                                 "driver", "driver_config"};
  for (const auto* key : {"side", "control_mode", "position_limits_rad"})
    if (y[key]) expected.insert(key);
  if (y["hand_id"]) {
    expected.insert("hand_id");
    const auto id = y["hand_id"].as<std::string>();
    if (!y["hand_id"].IsScalar() || id.empty() || (!hand_id.empty() && hand_id != id))
      throw std::invalid_argument("invalid or conflicting hand_id and --hand");
    hand_id = id;
  }
  for (const auto& pair : y)
    if (!expected.erase(pair.first.as<std::string>()))
      throw std::invalid_argument("invalid hand configuration fields");
  if (!expected.empty()) throw std::invalid_argument("invalid hand configuration: missing " + *expected.begin());
  auto options = y["driver_config"];
  if (options.IsScalar()) {
    auto file = std::filesystem::path(path).parent_path() / options.as<std::string>();
    options.reset(YAML::LoadFile(file.string()));
  }
  check_map(options);
  hand::Config c;
  c.robot = y["robot"].as<std::string>();
  c.name = y["name"].as<std::string>();
  c.rate = y["rate_hz"].as<double>();
  c.timeout = y["command_timeout_s"].as<double>();
  c.ns = y["namespace"].as<std::string>();
  const auto first = c.ns.find_first_not_of('/');
  c.ns =
      first == std::string::npos ? "" : "/" + c.ns.substr(first, c.ns.find_last_not_of('/') - first + 1);
  if (const char* expected_name = std::getenv("SIM2REAL_HAND_INSTANCE");
      expected_name && c.name != expected_name)
    throw std::invalid_argument("hand configuration name does not match service instance");
  if (const char* robot = std::getenv("SIM2REAL_ROBOT");
      std::getenv("SIM2REAL_HAND_INSTANCE") && robot && *robot && c.robot != robot)
    throw std::invalid_argument("hand robot does not match the service robot");
  const std::regex identifier("[A-Za-z_][A-Za-z0-9_]*");
  if (!std::regex_match(c.robot, identifier) || !std::regex_match(c.name, identifier) ||
      c.name == "left" || c.name == "right" || !std::isfinite(c.rate) || c.rate < 0 ||
      !std::isfinite(c.timeout) || c.timeout <= 0 ||
      (!c.ns.empty() && !std::regex_match(c.ns, std::regex("(/[A-Za-z_][A-Za-z_0-9]*)+"))))
    throw std::invalid_argument("invalid hand configuration");
  const auto driver = y["driver"].as<std::string>();
  const std::string canonical = c.name == "left_hand" ? "left" : c.name == "right_hand" ? "right" : "";
  c.side = y["side"].as<std::string>(canonical);
  if ((!canonical.empty() && canonical != c.side) ||
      (!c.side.empty() && c.side != "left" && c.side != "right"))
    throw std::invalid_argument("invalid or conflicting hand side");
  c.mode = hand::parse_mode(y["control_mode"].as<std::string>("position"));
  c.hand_id = hand_id;
  c.driver = driver;
  if (!hand_id.empty()) {
    const auto& layout = robot::description::assembly_layout(c.robot, hand_id);
    if (!layout.hand_assembly) throw std::invalid_argument("selected assembly has no hand");
    const auto& hands = robot::description::hand_layout(layout);
    if (hands.driver.empty() || hands.driver != driver)
      throw std::invalid_argument("hand driver does not match selected assembly " + hand_id);
    if (c.name != "left_hand" && c.name != "right_hand")
      throw std::invalid_argument("selected assembly requires name left_hand or right_hand");
    const auto& side = hands.sides[c.name == "left_hand" ? 0 : 1];
    if (side.joints.empty())
      throw std::invalid_argument("selected assembly has no " + c.name);
    c.assembly = side;
  }
  if (y["position_limits_rad"]) {
    if (!c.assembly) throw std::invalid_argument("position_limits_rad requires hand_id");
    restrict_positions(*c.assembly, y["position_limits_rad"]);
  }
  return {std::move(c), options};
}

}  // namespace hand
