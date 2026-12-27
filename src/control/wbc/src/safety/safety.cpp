#include "wbc/safety.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wbc {
namespace {
std::optional<std::array<double, 3>> gravity(RootOrientation q) {
  double norm = 0;
  for (float value : q) {
    if (!std::isfinite(value)) return std::nullopt;
    norm += static_cast<double>(value) * value;
  }
  if (norm < 1e-12) return std::nullopt;
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  return std::array<double, 3>{2 * (w*y - x*z) / norm,
                              -2 * (w*x + y*z) / norm,
                              -1 + 2 * (x*x + y*y) / norm};
}
}  // namespace

std::optional<float> gravity_orientation_error(RootOrientation actual, RootOrientation expected) {
  const auto a = gravity(actual), b = gravity(expected);
  if (!a || !b) return std::nullopt;
  double dot = 0;
  for (std::size_t i = 0; i < 3; ++i) dot += (*a)[i] * (*b)[i];
  return static_cast<float>(std::acos(std::clamp(dot, -1.0, 1.0)));
}

void validate_safety_config(const SafetyConfig& c) {
  constexpr double pi = 3.14159265358979323846;
  if (!std::isfinite(c.max_orientation_error_rad) || c.max_orientation_error_rad <= 0 ||
      c.max_orientation_error_rad > pi || !std::isfinite(c.confirm_s) || c.confirm_s < 0)
    throw std::invalid_argument("Invalid WBC safety configuration");
}

OrientationSafety::OrientationSafety(SafetyConfig config) : config_(config) {
  validate_safety_config(config_);
}

void OrientationSafety::observe(RootOrientation actual,
                                const std::optional<RootOrientation>& expected,
                                Clock::time_point now) {
  if (!config_.enabled || status_.latched) return;
  if (!expected) { trip("missing_safety_reference"); return; }
  const auto error = gravity_orientation_error(actual, *expected);
  if (!error) { trip("invalid_safety_orientation"); return; }
  status_.orientation_error_rad = *error;
  if (*error <= config_.max_orientation_error_rad) {
    reset_confirmation();
    return;
  }
  if (!unsafe_since_ || now < *unsafe_since_) unsafe_since_ = now;
  if (std::chrono::duration<double>(now - *unsafe_since_).count() >= config_.confirm_s)
    trip("orientation_tracking_error");
}

void OrientationSafety::trip(const std::string& reason) {
  if (!config_.enabled || status_.latched) return;
  status_.latched = true;
  status_.reason = reason;
}

void OrientationSafety::reset() { status_ = {}; reset_confirmation(); }
void OrientationSafety::reset_confirmation() { unsafe_since_.reset(); }

}  // namespace wbc
