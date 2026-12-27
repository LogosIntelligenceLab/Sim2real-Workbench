#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "planner/types.hpp"
namespace planner {
Vec3 map_axes(const std::array<float, 2>& left,
              const std::array<float, 2>& right,
              const std::array<std::array<float, 2>, 3>& ranges,
              float deadband) {
  Vec3 out{left[1], -left[0], -right[0]};
  for (size_t i = 0; i < 3; ++i) {
    float a = out[i];
    if (!std::isfinite(a) || std::abs(a) > 1.001f)
      throw std::invalid_argument("Invalid controller axis");
    a = std::abs(a) <= deadband
            ? 0
            : std::copysign((std::abs(a) - deadband) / (1 - deadband), a);
    out[i] = std::clamp(a >= 0 ? a * ranges[i][1] : -a * ranges[i][0],
                        ranges[i][0], ranges[i][1]);
  }
  return out;
}
}  // namespace planner
