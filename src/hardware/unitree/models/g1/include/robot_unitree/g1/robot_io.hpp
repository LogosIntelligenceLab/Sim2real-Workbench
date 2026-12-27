#pragma once

#include "robot_unitree/g1/types.hpp"

#include <memory>
#include <string>

namespace robot_unitree::g1 {

// Native Unitree HG low-level transport. The high-level motion service must
// be released before construction, by the separate unitree_release_motion process.
class G1RobotIO final {
public:
  explicit G1RobotIO(const std::string& interface, int domain_id = 0);
  ~G1RobotIO();
  G1RobotIO(const G1RobotIO&) = delete;
  G1RobotIO& operator=(const G1RobotIO&) = delete;
  std::optional<RobotState> read_state();
  void write_command(const Command& command);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robot_unitree::g1
