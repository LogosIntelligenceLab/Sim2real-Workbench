#include "human_input/smpl.hpp"
#include <stdexcept>

namespace human_input {
SmplPose smpl_pose(const std::array<double, 168>& raw) {
  constexpr std::array<int,24> xr_parents{-1,0,0,0,1,2,3,4,5,6,7,8,9,9,9,12,13,14,16,17,18,19,20,22};
  const Eigen::Quaterniond y180(0, 0, 1, 0);
  std::array<Eigen::Quaterniond, 24> global;
  SmplPose pose;
  for (int i = 0; i < 24; ++i) {
    const auto* p = &raw[7*i];
    const Eigen::Quaterniond q(p[6], p[3], p[4], p[5]);
    if (!q.coeffs().allFinite() || q.norm() < 1e-12)
      throw std::invalid_argument("Invalid raw SMPL rotation");
    global[i] = q.normalized() * y180;
    if (i == 0) pose.root = global[i];
    else if (i <= 21)
      pose.local[i-1] = (global[xr_parents[i]].conjugate() * global[i]).normalized();
  }
  return pose;
}
}  // namespace human_input
