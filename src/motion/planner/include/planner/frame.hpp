#pragma once
#include <common/joints.hpp>
#include <array>
#include <cstdint>
namespace reference {
using Vec3 = std::array<float,3>;
using Quat = std::array<float,4>;
struct Frame {
  robot::common::JointValues q{};
  Vec3 position{};
  Quat orientation{1,0,0,0};
  int64_t offset_ns=0;
};
struct Record {
  Frame frame;
  Vec3 command{};
  uint64_t time_ns = 0;
  // Derived reference velocity is not a user velocity command.
  bool command_is_realized = false;
};
Quat normalize(Quat q);
Quat multiply(Quat a, Quat b);
float yaw(Quat q);
}
