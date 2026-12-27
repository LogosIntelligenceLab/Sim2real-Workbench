// One device per process. A supervisor handles retries and device rediscovery.
#include "camera_node.hpp"
#include <robot_hardware/driver_loader.hpp>
#include <algorithm>
#include <charconv>
#include <iostream>
#include <regex>
#include <set>

namespace {
struct Command {
  std::string driver;
  camera::CameraOptions options;
  bool check = false;
};

int positive_int(const std::string& text) {
  int n = 0;
  const auto end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, n);
  if (result.ec != std::errc{} || result.ptr != end || n <= 0)
    throw std::invalid_argument("expected a positive integer, got " + text);
  return n;
}

Command parse(const std::vector<std::string>& args) {
  Command cmd;
  auto& o = cmd.options;
  std::set<std::string> seen;
  for (size_t i = 1; i < args.size(); ++i) {
    const auto& key = args[i];
    if (key != "--option" && !seen.insert(key).second) throw std::invalid_argument("duplicate option: " + key);
    if (key == "--check-driver") { cmd.check = true; continue; }
    if (i + 1 >= args.size()) throw std::invalid_argument("missing value for " + key);
    const auto& value = args[++i];
    if (key == "--driver") cmd.driver = value;
    else if (key == "--camera") o.name = value;
    else if (key == "--device") o.device = value;
    else if (key == "--driver-config") o.driver_config = value;
    else if (key == "--option") {
      const auto pos = value.find('=');
      if (pos == std::string::npos || pos == 0 || pos + 1 == value.size() ||
          !o.driver_options.emplace(value.substr(0, pos), value.substr(pos + 1)).second)
        throw std::invalid_argument("expected a unique --option KEY=VALUE");
    }
    else if (key == "--frame-id") o.frame_id = value;
    else if (key == "--width") o.width = positive_int(value);
    else if (key == "--height") o.height = positive_int(value);
    else if (key == "--fps") o.fps = positive_int(value);
    else throw std::invalid_argument("unknown option: " + key);
  }
  if (cmd.driver.empty()) throw std::invalid_argument("--driver ID required, see --list-drivers");
  if ((!cmd.check || seen.count("--camera")) && !std::regex_match(o.name, std::regex("[a-zA-Z_][a-zA-Z0-9_]*")))
    throw std::invalid_argument("--camera requires a valid ROS name");
  return cmd;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    if (std::find(args.begin(), args.end(), "--help") != args.end()) {
      std::cout << "camera_node --driver ID --camera NAME [--device PATH] [--driver-config FILE] "
                   "[--width 1280 --height 720 --fps 30] [--frame-id NAME] [--option KEY=VALUE ...] [--ros-args ...]\n"
                   "camera_node --list-drivers | --driver ID --check-driver\n";
      return 0;
    }
    if (args.size() == 2 && args[1] == "--list-drivers") {
      for (const auto& id : robot_hardware::list_drivers("robot_camera")) std::cout << id << '\n';
      return 0;
    }
    auto cmd = parse(args);
    auto driver = robot_hardware::load_driver<camera::CameraSource>("robot_camera", cmd.driver, camera::driver_abi);
    if (!cmd.options.name.empty()) driver->validate(cmd.options);
    if (cmd.check) {
      std::cout << "Camera driver loaded: " << cmd.driver << '\n';
      return 0;
    }
    cv::setNumThreads(1);
    rclcpp::init(argc, argv);
    auto node = std::make_shared<camera::CameraNode>(std::move(cmd.options), std::move(driver));
    node->start();
    rclcpp::spin(node);
    const bool failed = node->failed();
    node.reset();
    if (rclcpp::ok()) rclcpp::shutdown();
    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
  } catch (const std::exception& e) {
    std::cerr << "Camera: " << e.what() << '\n';
    return EXIT_FAILURE;
  }
}
