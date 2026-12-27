#pragma once

#include "wbc/core.hpp"

namespace wbc {
struct ReferenceFrame {
  Joints joint_pos{};
  std::array<float, 3> root_pos_w{};
  std::array<float, 4> root_quat_wxyz{1, 0, 0, 0};
};
}  // namespace wbc
