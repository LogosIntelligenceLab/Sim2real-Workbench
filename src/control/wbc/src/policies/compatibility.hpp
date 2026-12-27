#pragma once

#include "wbc/policy_catalog.hpp"

namespace wbc::policies {

// The original fixed-layout policies target one body. Other backends opt in
// to layout-based configuration. Hardware authorization is checked separately.
inline bool supports_robot(const Backend& backend, const std::string& robot) {
  return backend.body_robots || (!robot.empty() && robot == backend.fixed_robot);
}

}  // namespace wbc::policies
