#pragma once

#include <array>
#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <cstdint>
#include <optional>

namespace robot_unitree::hg {

// The Unitree HG LowState/LowCmd wire format has exactly 35 motor slots.
// Keep IPC packets pointer-free even when the host uses dynamic joint arrays.
class Joints {
 public:
  void resize(std::size_t count) {
    if (!count || count > values_.size()) throw std::invalid_argument("Invalid HG motor count");
    if (count > count_) std::fill(values_.begin() + count_, values_.begin() + count, 0.f);
    count_ = static_cast<std::uint32_t>(count);
  }
  std::size_t size() const { return count_; }
  bool valid() const { return count_ && count_ <= values_.size(); }
  float* begin() { return values_.data(); }
  const float* begin() const { return values_.data(); }
  float* end() { return begin() + count_; }
  const float* end() const { return begin() + count_; }
  float& operator[](std::size_t i) { return values_[i]; }
  const float& operator[](std::size_t i) const { return values_[i]; }
  void fill(float value) { std::fill(begin(), end(), value); }

 private:
  std::array<float, 35> values_{};
  std::uint32_t count_ = 0;
};

struct Command {
  Joints q_target{};
  Joints dq_target{};
  Joints tau_ff{};
  Joints kp{};
  Joints kd{};
  bool active_control = false;
};

struct RobotState {
  Joints joint_pos{};
  Joints joint_vel{};
  std::array<float, 4> root_quat_wxyz{1, 0, 0, 0};
  std::array<float, 3> base_ang_vel_b{};
  std::uint64_t tick = 0;
  bool source_tick_valid = false;
};

}  // namespace robot_unitree::hg
