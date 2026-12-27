#include "recorder/qos_profiles.hpp"
#include <rosbag2_transport/qos.hpp>
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <stdexcept>

int main() {
  try {
    const auto ordinary = rclcpp::QoS(rclcpp::KeepLast(256)).best_effort().durability_volatile();
    const auto missing = recorder::offered_qos_profiles({}, ordinary);
    if (!missing.inferred) throw std::runtime_error("empty graph was not marked inferred");
    const auto offer = YAML::Load(missing.yaml);
    if (!offer.IsSequence() || offer.size() != 1) throw std::runtime_error("fallback QoS missing");
    const auto restored = offer[0].as<rosbag2_transport::Rosbag2QoS>().get_rmw_qos_profile();
    if (restored.depth != 256 || restored.reliability != RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT ||
        restored.durability != RMW_QOS_POLICY_DURABILITY_VOLATILE)
      throw std::runtime_error("fallback QoS differs from requested subscription");
    const auto retained = rclcpp::QoS(rclcpp::KeepLast(256)).reliable().transient_local();
    const auto retained_offer = YAML::Load(recorder::offered_qos_profiles({}, retained).yaml)[0]
      .as<rosbag2_transport::Rosbag2QoS>().get_rmw_qos_profile();
    if (retained_offer.reliability != RMW_QOS_POLICY_RELIABILITY_RELIABLE ||
        retained_offer.durability != RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL)
      throw std::runtime_error("retained fallback QoS changed");
    std::cout << "graph-absent QoS fallback matches subscription profile\n";
    return 0;
  } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
