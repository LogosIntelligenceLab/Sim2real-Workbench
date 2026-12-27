#pragma once

#include "robot_unitree/transport/hg_types.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <sys/types.h>

namespace robot_unitree::hg {

// The ROS controller never loads the Unitree SDK. Its child owns the native
// DDS participant and stops sending commands if this socket closes.
class HgRobotIOProxy final {
public:
  explicit HgRobotIOProxy(const std::string& interface,
                          const std::string& helper, bool self_test,
                          bool dds_probe, const std::string& robot);
  ~HgRobotIOProxy();
  HgRobotIOProxy(const HgRobotIOProxy&) = delete;
  HgRobotIOProxy& operator=(const HgRobotIOProxy&) = delete;
  std::optional<RobotState> read_state();
  void write_command(const Command& command);
  // The initialized sidecar's main thread owns the 2 ms command loop.
  pid_t command_thread_id() const { return child_; }

private:
  void accept_state(const RobotState& state, std::uint64_t observed_ns);
  std::string robot_;
  std::size_t joint_count_=0;
  int socket_ = -1;
  pid_t child_ = -1;
  std::optional<RobotState> latest_;
  std::chrono::steady_clock::time_point last_state_{};
  std::uint64_t command_sequence_ = 0;
};

}  // namespace robot_unitree::hg
