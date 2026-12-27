#pragma once

#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

namespace recorder {
struct StoredQos {
  std::string yaml;
  bool inferred = false;
};

// An empty graph can coexist with a working direct DDS subscription. In that
// case record the requested subscription QoS as a playback fallback.
StoredQos offered_qos_profiles(const std::vector<rclcpp::TopicEndpointInfo>& publishers,
                               const rclcpp::QoS& requested);
}
