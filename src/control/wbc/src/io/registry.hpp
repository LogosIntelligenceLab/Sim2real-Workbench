#pragma once
#include <robot_description/body.hpp>
#include <ament_index_cpp/get_resource.hpp>
#include <nlohmann/json.hpp>
#include "wbc/driver_session.hpp"
#include "native.hpp"
#include <robot_description/defaults.hpp>

namespace wbc {
using IoLayout = robot::description::BodyLayout;
inline bool builtin_io(const IoLayout& layout) {
  return !robot::description::startup_driver(layout.robot).empty();
}

inline void discover_io(nlohmann::json& report) {
  using Json = nlohmann::json;
  auto& installed = report["hardware_models"] = Json::array();
  auto& native = report["native_drivers"] = Json::object();
  for (const auto& [driver, adapter] : native_adapters()) {
    native[driver] = adapter.models;
    // Legacy capability keys for existing clients.
    report[driver + "_models"] = adapter.models;
    report[driver] = !adapter.models.empty();
    for (const auto& id : adapter.models)
      if (robot::description::startup_driver(id) == driver) installed.push_back(id);
  }
  const auto* prefixes=std::getenv("AMENT_PREFIX_PATH");
  auto drivers=prefixes && *prefixes ? robot_hardware::list_drivers("robot_wbc") :
                                      std::vector<std::string>{};
  // Match the loader's ABI check without loading driver code during discovery.
  const auto abi=std::to_string(wbc::DriverSession::abi);
  drivers.erase(std::remove_if(drivers.begin(),drivers.end(),[&](const std::string& id) {
    std::string version;
    return !ament_index_cpp::get_resource("robot_wbc_drivers",id,version) ||
           (version!=abi && version!=abi+"\n");
  }),drivers.end());
  report["robot_drivers"]=drivers;
  for (const auto& id : robot::description::body_ids()) {
    const auto& layout=robot::description::body_layout(id);
    const auto& driver=layout.driver;
    if (!driver.empty() && !builtin_io(layout) &&
        std::find(drivers.begin(),drivers.end(),driver)!=drivers.end()) installed.push_back(id);
  }
  report["hardware"]=!installed.empty();
  report["simulation_only"]=installed.empty();
}

inline bool describe_io(nlohmann::json& report, const IoLayout& layout) {
  const auto& installed = report.at("hardware_models");
  const bool available = std::find(installed.begin(), installed.end(), layout.robot) != installed.end();
  for (const auto& entry : native_adapters())
    report[entry.first] = available && builtin_io(layout) && entry.first == layout.driver;
  return available;
}

[[noreturn]] inline void missing_io(const IoLayout& layout) {
  throw std::runtime_error("No RobotIO adapter installed for " + layout.robot + " (" + layout.driver + ")");
}

inline std::unique_ptr<RobotIO> open_builtin_io(const IoLayout& layout, const std::string& interface,
                                                pid_t& command_tid) {
  const auto adapter = native_adapters().find(layout.driver);
  if (!builtin_io(layout) || adapter == native_adapters().end() || !adapter->second.open)
    missing_io(layout);
  return adapter->second.open(layout.robot, interface, command_tid);
}
}  // namespace wbc
