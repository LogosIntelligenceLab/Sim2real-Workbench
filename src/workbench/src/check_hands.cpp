#include <common/hand_binding.hpp>
#include <iostream>

int main(int argc, char** argv) {
  try {
    if (argc != 4 || (std::string(argv[3]) != "wbc" && std::string(argv[3]) != "collection"))
      throw std::invalid_argument("usage: check_hands ROBOT HAND_ID wbc|collection");
    const auto& body = robot::description::assembly_layout(argv[1], argv[2]);
    if (!body.hand_assembly) return 0;
    rclcpp::init(0, nullptr);
    robot::common::HandBinding(std::make_shared<rclcpp::Node>("workbench_hand_check"), body,
                               std::string(argv[3]) == "wbc").wait();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
