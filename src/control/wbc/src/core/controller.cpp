#include "wbc/controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace wbc {
namespace {
std::set<std::string> split_combo(const std::string& combo) {
  std::set<std::string> result;
  std::size_t start = 0;
  while (start <= combo.size()) {
    const auto end = combo.find('+', start);
    result.insert(combo.substr(start, end == std::string::npos ? end : end - start));
    if (end == std::string::npos) break;
    start = end + 1;
  }
  return result;
}

std::set<std::string> pressed(const VrFrame& frame) {
  std::set<std::string> result;
  if (frame.a) result.insert("a");
  if (frame.b) result.insert("b");
  if (frame.x) result.insert("x");
  if (frame.y) result.insert("y");
  if (frame.left_menu) result.insert("left_menu");
  if (frame.right_menu) result.insert("right_menu");
  if (frame.left_axis_click) result.insert("left_axis_click");
  if (frame.right_axis_click) result.insert("right_axis_click");
  return result;
}
}  // namespace

Controller::Controller(std::map<std::string, std::string> button_actions,
                       double stale_after_s)
    : stale_ns_(0) {
  if (!std::isfinite(stale_after_s) || stale_after_s <= 0 ||
      stale_after_s > static_cast<double>(std::numeric_limits<std::uint64_t>::max()) / 1e9) {
    throw std::invalid_argument("controller_ros.stale_after_s must be positive and finite");
  }
  stale_ns_ = static_cast<std::uint64_t>(stale_after_s * 1e9);
  actions_[{"a", "b"}] = "policy";
  actions_[{"x", "y"}] = "init";
  actions_[{"y"}] = "calibrate";
  for (const auto& [combo, action] : button_actions) {
    actions_[split_combo(combo)] = action;
    mode_actions_.insert(action);
  }
  mode_actions_.insert("passive");
}

void Controller::reset_matcher() {
  armed_ = false;
  held_.clear();
  blocked_ = false;
}

void Controller::update(const VrFrame& frame, std::uint64_t now_ns) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (last_stream_ == frame.stream_id && frame.sequence <= last_sequence_) return;
  if (!std::isfinite(frame.left_grip) || frame.left_grip < 0 || frame.left_grip > 1) {
    throw std::invalid_argument("VrInput left_grip must be finite and within [0, 1]");
  }
  if (!std::isfinite(frame.right_grip) || frame.right_grip < 0 || frame.right_grip > 1) {
    throw std::invalid_argument("VrInput right_grip must be finite and within [0, 1]");
  }
  Axes next_axes = frame.axes;
  for (auto& side : next_axes) {
    for (auto& value : side) {
      if (!std::isfinite(value)) {
        axes_ = {};
        throw std::invalid_argument("VrInput axes must each contain two finite values");
      }
      value = std::clamp(value, -1.0f, 1.0f);
    }
  }
  const bool stale = !last_buttons_ns_ || now_ns < *last_buttons_ns_ ||
                     now_ns - *last_buttons_ns_ >= stale_ns_;
  if (last_stream_ != frame.stream_id || stale) {
    reset_matcher();
    if (pending_ != "passive") pending_.reset();
  }
  auto buttons = pressed(frame);
  std::optional<std::string> action;
  if (!armed_) {
    armed_ = buttons.empty();
  } else if (!buttons.empty()) {
    held_.insert(buttons.begin(), buttons.end());
    blocked_ = blocked_ || frame.right_grip >= 0.5f ||
               (frame.left_grip >= 0.5f && (frame.a || frame.b));
  } else {
    if (held_ == std::set<std::string>{"a", "b", "x", "y"}) action = "passive";
    else if (!blocked_ && frame.right_grip < 0.5f) {
      auto found = actions_.find(held_);
      if (found != actions_.end()) action = found->second;
    }
    held_.clear();
    blocked_ = false;
  }
  if (action && mode_actions_.count(*action) && pending_ != "passive") pending_ = action;
  axes_ = next_axes;
  last_buttons_ns_ = now_ns;
  last_stream_ = frame.stream_id;
  last_sequence_ = frame.sequence;
}

std::optional<std::string> Controller::request(std::uint64_t now_ns) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto result = std::exchange(pending_, std::nullopt);
  const bool stale = !last_buttons_ns_ || now_ns < *last_buttons_ns_ ||
                     now_ns - *last_buttons_ns_ >= stale_ns_;
  if (result != "passive" && stale) {
    reset_matcher();
    return std::nullopt;
  }
  return result;
}

Axes Controller::axes(std::uint64_t now_ns) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!last_buttons_ns_ || now_ns < *last_buttons_ns_ ||
      now_ns - *last_buttons_ns_ > stale_ns_) return {};
  return axes_;
}
}  // namespace wbc
