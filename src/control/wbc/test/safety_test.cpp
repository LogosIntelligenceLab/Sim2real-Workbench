#include "wbc/safety.hpp"

#include <cassert>
#include <cmath>
#include <limits>
#include <stdexcept>

int main() {
  using namespace std::chrono_literals;
  using wbc::RootOrientation;
  const RootOrientation upright{1,0,0,0};
  const float h = std::sqrt(.5f);
  const RootOrientation prone{h,0,h,0}, back{h,0,-h,0}, side{h,h,0,0};
  // Same z projection must not hide a fall in the wrong direction.
  assert(*wbc::gravity_orientation_error(prone, back) > 3.14f);
  assert(*wbc::gravity_orientation_error(prone, side) > 1.5f);
  assert(*wbc::gravity_orientation_error(prone, prone) < 1e-6f);
  // World yaw, quaternion sign and quaternion scale do not affect tilt error.
  assert(*wbc::gravity_orientation_error({.5f,-.5f,.5f,.5f}, prone) < 1e-6f);
  assert(*wbc::gravity_orientation_error({-2*h,0,-2*h,0}, prone) < 1e-6f);
  assert(!wbc::gravity_orientation_error({0,0,0,0}, upright));
  assert(!wbc::gravity_orientation_error(upright, {std::numeric_limits<float>::quiet_NaN(),0,0,0}));

  wbc::SafetyConfig config;
  wbc::OrientationSafety safety(config);
  auto now = wbc::OrientationSafety::Clock::time_point{};
  safety.observe(prone, upright, now);
  safety.observe(prone, upright, now + 99ms);
  assert(!safety.status().latched);
  safety.observe(upright, upright, now + 100ms); // A transient clears its timer.
  safety.observe(prone, upright, now + 101ms);
  safety.observe(prone, upright, now + 200ms);
  assert(!safety.status().latched);
  safety.observe(prone, upright, now + 202ms);
  assert(safety.status().latched);
  safety.observe(upright, upright, now + 1s);
  assert(safety.status().latched);
  safety.reset();
  safety.observe(prone, prone, now);
  safety.observe(prone, prone, now + 10s);
  assert(!safety.status().latched);
  safety.observe(upright, std::nullopt, now);
  assert(safety.status().reason == "missing_safety_reference");
  safety.reset();
  safety.observe({0,0,0,0}, upright, now);
  assert(safety.status().reason == "invalid_safety_orientation");
  config.enabled = false;
  wbc::OrientationSafety disabled(config);
  disabled.observe({0,0,0,0}, std::nullopt, now);
  assert(!disabled.status().latched);
  config.confirm_s = -1;
  try { wbc::OrientationSafety invalid(config); assert(false); }
  catch (const std::invalid_argument&) {}
}
