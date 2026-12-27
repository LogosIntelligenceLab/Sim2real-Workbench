#pragma once
#include "reference/history.hpp"
#include <array>
#include <vector>

namespace reference {
// The G1 layout is verified against the registered joint order and the model
// before enabling this mode. All input poses are in robot coordinates.
struct HybridFusion {
  static constexpr auto robot = "g1";
  static constexpr size_t joint_count = 29, upper_begin = 12;
  using Limits = std::vector<std::array<double,2>>;
  std::array<double,3> pivot{};
  double hip_max = .6, hip_step = .03;
  float upper_step = .12f;
  void check() const;
  struct Result { Pose pose; double bend; };
  Result compose(const Pose& planned, const Pose& previous, const Pose* tracked,
                 const Limits& limits, double previous_bend, double weight, double entry_bend=0) const;
};
}
