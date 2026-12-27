#pragma once
#include <robot_description/body.hpp>
#include <yaml-cpp/yaml.h>

namespace robot::description {
// Model order is independent of the device order used by RobotReference.
struct VlaLayout {
  using Names = std::vector<std::string>;
  enum class Field { q, dq, gyro, gravity, position, orientation, left, left_dq, right, right_dq };
  struct Side {
    HandSide device;
    Names names;
    std::vector<size_t> indices;
    bool attached = false;
  };
  std::array<Side, 2> sides;
  Names joints, state_layout, action_layout, images;
  std::vector<size_t> body_indices;
  std::vector<Field> inputs, outputs;
  size_t state_dim = 0, action_dim = 0, history = 0;
  std::string robot, representation, stat_key;
  int data_id = 0;
  bool instruction = true, world = false;
};
VlaLayout read_vla_layout(const YAML::Node& config, const BodyLayout&,
                          const HandLayout* attached, const std::string& target);
}  // namespace robot::description
