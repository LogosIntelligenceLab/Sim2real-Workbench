#pragma once

#include "wbc/core.hpp"
#include <common/joint_packets.hpp>

#include <cstdint>
#include <string>

namespace wbc {

// LowState/LowCmd transport shared with robot_simulator. The sockets are
// created once; a control tick only samples the newest state and sends a
// single command.
class ZmqRobotIO final : public RobotIO {
public:
  ZmqRobotIO(const std::string& state_host = "127.0.0.1",
             std::uint16_t state_port = 15590,
             const std::string& command_bind = "127.0.0.1",
             std::uint16_t command_port = 15591, std::size_t joint_count = kG1Joints);
  ~ZmqRobotIO() override;
  ZmqRobotIO(const ZmqRobotIO&) = delete;
  ZmqRobotIO& operator=(const ZmqRobotIO&) = delete;

  std::optional<RobotState> read_state() override;
  void write_command(const Command& command) override;

private:
  std::size_t joint_count_;
  robot::common::JointPackets packets_;
  std::vector<unsigned char> state_bytes_, command_bytes_;
  RobotState candidate_;
  void* context_ = nullptr;
  void* state_socket_ = nullptr;
  void* command_socket_ = nullptr;
  std::optional<RobotState> latest_;
  std::uint64_t sequence_ = 0;
};

}  // namespace wbc
