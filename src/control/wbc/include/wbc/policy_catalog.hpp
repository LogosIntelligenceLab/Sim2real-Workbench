#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

namespace wbc {

// An external policy author declares each supported hardware assembly.
struct HardwareLayout {
  std::string robot, asset;
  std::vector<std::string> joint_names;
};

// Metadata required by config validation. This type is independent of inference,
// so an SDK consumer can inspect the built-in catalog without loading any model.
struct Backend {
  std::string role;
  std::string planner = "none";  // Legacy label for existing --describe consumers.
  bool body_robots = false;
  std::string fixed_robot;  // Empty without body_robots accepts no layout.
  bool motion_override = false;
  std::string library;  // Non-empty only for independently installed policies.
  std::vector<HardwareLayout> hardware;
  std::vector<std::string> planner_backends;
  bool live_reference_guard = false;
  bool feedback_selection = false;

  Backend(std::string role, std::string planner = "none", bool body = false,
          bool motion = false, std::string library = {})
      : role(std::move(role)), planner(std::move(planner)), body_robots(body),
        motion_override(motion), library(std::move(library)) {
    if (this->planner == "any") planner_backends = {"*"};
  }
};

using PolicyCatalog = std::map<std::string, Backend>;
const PolicyCatalog& builtin_policies();

}  // namespace wbc
