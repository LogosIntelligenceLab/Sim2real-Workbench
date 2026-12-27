#pragma once
#include "reference/vla_worker.hpp"
#include <robot_description/body.hpp>
#include <nlohmann/json.hpp>

namespace reference {
struct VlaOverrides {
  std::optional<std::string> host;
  std::optional<int> port, rtc, execution, prefix;
};
struct VlaAdapter {
  bool rtc = false;
  size_t prefix = 0, execution = 0;
  std::string endpoint, instruction;
  std::unique_ptr<VlaWorker> worker;
};

std::vector<std::string> available_vla_backends();
nlohmann::json vla_endpoint();
VlaHands validated_hands(const std::vector<robot_interfaces::msg::EndEffectorReference>& effectors,
                         const robot::description::HandLayout* layout);
// With a null node, validate the selected configuration without opening I/O.
VlaAdapter load_vla(const std::string& path, const robot::description::BodyLayout& layout,
                    const std::vector<std::array<double, 2>>& limits, bool hands,
                    const std::string& target, const VlaOverrides&, rclcpp::Node::SharedPtr node,
                    bool inspect_only = false);
}
