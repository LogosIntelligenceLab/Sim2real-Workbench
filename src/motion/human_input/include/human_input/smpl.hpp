#pragma once
#include <Eigen/Geometry>
#include <array>

namespace human_input {
// Viewer rotations in the same Y-up coordinates as the PICO translation.
struct SmplPose {
  Eigen::Quaterniond root;
  std::array<Eigen::Quaterniond, 21> local;
};
SmplPose smpl_pose(const std::array<double, 168>& raw);
}  // namespace human_input
