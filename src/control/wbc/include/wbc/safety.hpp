#pragma once

#include <array>
#include <chrono>
#include <optional>
#include <string>

namespace wbc {

using RootOrientation = std::array<float, 4>;

struct SafetyConfig {
  bool enabled = true;
  double max_orientation_error_rad = 1.0;
  double confirm_s = 0.1;
};

struct SafetyStatus {
  bool latched = false;
  std::string reason;
  float orientation_error_rad = 0;
};

// Compares unit gravity directions in each root frame: ignores world heading,
// but distinguishes forward, backward and sideways tilt. Invalid quaternions
// have no result; they must never pass a safety check as a zero error.
std::optional<float> gravity_orientation_error(RootOrientation actual, RootOrientation expected);
void validate_safety_config(const SafetyConfig& config);

class OrientationSafety {
public:
  using Clock = std::chrono::steady_clock;
  explicit OrientationSafety(SafetyConfig config);
  void observe(RootOrientation actual, const std::optional<RootOrientation>& expected,
               Clock::time_point now);
  void trip(const std::string& reason);
  void reset();
  void reset_confirmation();
  const SafetyStatus& status() const { return status_; }
private:
  SafetyConfig config_;
  SafetyStatus status_;
  std::optional<Clock::time_point> unsafe_since_;
};

}  // namespace wbc
