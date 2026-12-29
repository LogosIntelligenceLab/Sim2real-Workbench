#pragma once
#include <array>
#include <ik_common/model.hpp>
#include <vector>

namespace retarget {
// G1 arm collision projection. All history and collision state belong to one stream.
class ArmProjection {
public:
  ArmProjection(ik_common::Model model, const std::vector<std::string> &names);
  void reset();
  void apply(std::vector<double> &joints);
  double gap() const { return gap_; }

private:
  using Arm = Eigen::Matrix<double, 14, 1>;
  struct LegPair {
    int roll, shoulder, thigh, shin;
  };
  double contacts(const Arm &q);
  Arm solve(const Arm &q, const Arm &lo, const Arm &hi);
  ik_common::Model model_;
  ik_common::Data data_;
  std::array<int, 29> address_;
  std::array<int, 14> arm_, dof_;
  std::array<LegPair, 2> legs_;
  std::vector<bool> arm_body_;
  std::vector<int> hits_;
  std::vector<double> previous_;
  Arm lower_, upper_, correction_;
  double gap_;
};
} // namespace retarget
