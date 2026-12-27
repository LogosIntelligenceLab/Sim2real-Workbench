#include <cmath>
#include <stdexcept>

#include "planner/frame.hpp"
namespace reference {
Quat normalize(Quat q) {
  float n = 0;
  for (float v : q) n += v * v;
  if (!std::isfinite(n) || n < 1e-12f)
    throw std::invalid_argument("Invalid quaternion");
  for (float& v : q) v /= std::sqrt(n);
  return q;
}
Quat multiply(Quat a, Quat b) {
  return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
          a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
          a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
          a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}
float yaw(Quat q) {
  q = normalize(q);
  return std::atan2(2 * (q[0] * q[3] + q[1] * q[2]),
                    1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}
}  // namespace reference
