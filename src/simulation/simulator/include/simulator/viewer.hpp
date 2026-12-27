#pragma once

#include "common/viewer.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cstdio>

namespace simulator {
// Simulator interprets physics controls; common owns the display process and IPC.
class Viewer {
  robot::common::Viewer viewer_;
public:
  Viewer(const std::string& model, int port, const std::string& scene, const std::string& root_body)
      : viewer_(nlohmann::json{{"mjcf_path", model}, {"model", model}, {"scene", scene}, {"root_body", root_body}},
                ament_index_cpp::get_package_share_directory("robot_common") + "/python",
                port, 50, "robot_common.viewer.simulator") {}
  struct Requests { bool reset=false, elastic=false, enabled=true; double length=0.6; };
  Requests poll_requests() {
    Requests requests;
    for (const auto& event : viewer_.poll_events()) {
      if (event == "reset") requests.reset = true;
      else {
        int enabled = 0;
        double length = 0;
        if (std::sscanf(event.c_str(), "elastic:%d:%lf", &enabled, &length) == 2 &&
            (enabled == 0 || enabled == 1) && length >= 0 && length <= 2) {
          requests.elastic = true;
          requests.enabled = enabled != 0;
          requests.length = length;
        }
      }
    }
    return requests;
  }
  void submit(const std::string& frame) { viewer_.submit_serialized(frame); }
};
} // namespace simulator
