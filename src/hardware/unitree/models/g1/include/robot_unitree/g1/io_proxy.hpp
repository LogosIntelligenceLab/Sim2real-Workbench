#pragma once

#include "robot_unitree/g1/types.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <sys/types.h>

namespace robot_unitree::g1 {

// The ROS controller never loads the Unitree SDK. Its child owns the native
// DDS participant and stops sending commands if this socket closes.
class G1RobotIOProxy final {
public:
  explicit G1RobotIOProxy(const std::string& interface,
                          const std::string& helper = "", bool self_test = false,
                          bool dds_probe = false);
  ~G1RobotIOProxy();
  G1RobotIOProxy(const G1RobotIOProxy&) = delete;
  G1RobotIOProxy& operator=(const G1RobotIOProxy&) = delete;
  std::optional<RobotState> read_state();
  void write_command(const Command& command);
  // The initialized sidecar's main thread owns the 2 ms command loop.
  pid_t command_thread_id() const { return child_; }

private:
  void accept_state(const RobotState& state, std::uint64_t observed_ns);
  int socket_ = -1;
  pid_t child_ = -1;
  std::optional<RobotState> latest_;
  std::chrono::steady_clock::time_point last_state_{};
  std::uint64_t command_sequence_ = 0;
};

}  // namespace robot_unitree::g1
