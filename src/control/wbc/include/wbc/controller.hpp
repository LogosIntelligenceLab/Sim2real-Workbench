#pragma once

#include "wbc/core.hpp"

#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>

namespace wbc {

struct VrFrame {
  std::string stream_id;
  std::uint64_t sequence = 0;
  Axes axes{};
  float left_grip = 0;
  float right_grip = 0;
  bool a = false;
  bool b = false;
  bool x = false;
  bool y = false;
  bool left_menu = false;
  bool right_menu = false;
  bool left_axis_click = false;
  bool right_axis_click = false;
};

class Controller {
public:
  Controller(std::map<std::string, std::string> button_actions,
             double stale_after_s = 0.5);
  void update(const VrFrame& frame, std::uint64_t now_ns);
  std::optional<std::string> request(std::uint64_t now_ns);
  Axes axes(std::uint64_t now_ns) const;

private:
  void reset_matcher();
  std::map<std::set<std::string>, std::string> actions_;
  std::set<std::string> mode_actions_;
  std::uint64_t stale_ns_;
  std::optional<std::string> last_stream_;
  std::uint64_t last_sequence_ = 0;
  std::optional<std::uint64_t> last_buttons_ns_;
  Axes axes_{};
  std::optional<std::string> pending_;
  bool armed_ = false;
  bool blocked_ = false;
  std::set<std::string> held_;
  mutable std::mutex mutex_;
};
}  // namespace wbc
