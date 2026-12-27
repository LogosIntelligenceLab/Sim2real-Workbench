#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace robot_unitree::g1 {

constexpr std::size_t kG1Joints = 29;
using Joints = std::array<float, kG1Joints>;

struct Command {
  Joints q_target{};
  Joints dq_target{};
  Joints tau_ff{};
  Joints kp{};
  Joints kd{};
};

struct RobotState {
  Joints joint_pos{};
  Joints joint_vel{};
  std::array<float, 4> root_quat_wxyz{1, 0, 0, 0};
  std::array<float, 3> base_ang_vel_b{};
  std::uint64_t tick = 0;
  bool source_tick_valid = false;
};

}  // namespace robot_unitree::g1
