#include "../src/arm_projection.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <robot_description/body.hpp>

int main() {
  const auto &layout = robot::description::assembly_layout("g1", "none");
  auto model = ik_common::load_model(layout.simulation_model);
  retarget::ArmProjection projection(
      ik_common::load_model(layout.simulation_model), layout.joints);
  auto joint = [&](const std::string &name) {
    return std::find(layout.joints.begin(), layout.joints.end(), name) -
           layout.joints.begin();
  };
  std::vector<double> raw(29);
  raw.at(joint("left_shoulder_roll_joint")) = -.35;
  raw.at(joint("right_shoulder_roll_joint")) = .35;
  auto corrected = raw;
  projection.apply(corrected);
  assert(corrected != raw);
  assert(projection.gap() >= .002);
  std::cout << "Closest arm contact after correction (m) " << projection.gap()
            << "\n";
  std::vector<double> previous(29);
  for (int step = 0; step < 15; ++step) {
    if (step > 0) {
      raw.assign(29, 0);
      corrected = raw;
      projection.apply(corrected);
    }
    for (size_t j = 0; j < raw.size(); ++j) {
      auto id = mj_name2id(model.get(), mjOBJ_JOINT, layout.joints[j].c_str());
      const auto *range = model->jnt_range + 2 * id;
      const double delta = corrected[j] - raw[j];
      assert(std::isfinite(delta) && std::abs(delta) <= .450001);
      assert(corrected[j] >= range[0] && corrected[j] <= range[1]);
      if (step > 0)
        assert(std::abs(delta - previous[j]) <= .120001);
      if (j < 15)
        assert(delta == 0.);
      previous[j] = delta;
    }
  }
  projection.reset();
  auto clean = raw;
  projection.apply(clean);
  assert(clean == raw);
}
