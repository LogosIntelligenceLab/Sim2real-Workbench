#pragma once
#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>
#include <vector>

namespace robot::description {
// Logical joints of the Revo2 hand device. Drivers describe native
// device capabilities separately. Motion models must agree on this layout.
struct Revo2Layout {
  inline static constexpr std::array suffixes{
      "thumb_proximal_joint", "thumb_metacarpal_joint", "index_proximal_joint",
      "middle_proximal_joint", "ring_proximal_joint", "pinky_proximal_joint"};
  static constexpr std::size_t count = suffixes.size();
  using Position = std::array<float, count>;
  inline static constexpr Position rest{.418879f, .621337f, .070686f, .070686f, .070686f, .070686f};
  inline static constexpr Position upper{1.0472f, 1.5184f, 1.4661f, 1.4661f, 1.4661f, 1.4661f};
  static constexpr float tolerance = .0016f;
  // Distal mimic joints bound the simulated range more tightly than the motor.
  static constexpr double coupled_upper(std::size_t index) {
    return index == 0 ? 1.0472 : index == 1 ? 1.5184 : std::min(1.4661, 1.693 / 1.155);
  }
  static std::array<std::string, count> names(std::size_t side) {
    if (side > 1) throw std::out_of_range("Invalid hand side");
    std::array<std::string, count> result;
    const std::string prefix = side == 0 ? "left_" : "right_";
    for (std::size_t i = 0; i < count; ++i) result[i] = prefix + suffixes[i];
    return result;
  }
  static const std::vector<std::string>& joint_names(std::size_t side) {
    static const auto left = names(0), right = names(1);
    static const std::array<std::vector<std::string>, 2> joints{
        std::vector<std::string>(left.begin(), left.end()),
        std::vector<std::string>(right.begin(), right.end())};
    return joints.at(side);
  }
};
}  // namespace robot::description
