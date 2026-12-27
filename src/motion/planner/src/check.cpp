#include "planner/planner.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <robot_description/body.hpp>
#include <robot_description/defaults.hpp>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

int main(int argc, char** argv) {
  try {
    if (argc > 2) throw std::invalid_argument("Usage: planner_check [config.yaml]");
    const auto* robot = std::getenv("SIM2REAL_ROBOT");
    const auto* override_path = std::getenv("SIM2REAL_PLANNER_CONFIG");
    std::string path;
    if (argc == 2) path = argv[1];
    else if (override_path && *override_path) path = override_path;
    else {
      const auto& layout = robot::description::body_layout(
          robot && *robot ? robot : robot::description::legacy_robot);
      path = layout.planner_config;
      if (path.empty())
        path = ament_index_cpp::get_package_share_directory("robot_planner") +
               "/examples/" + layout.robot + "/replay.yaml";
    }
    const auto config = planner::load_config(path);
    if (argc == 1 && robot && *robot && config.robot != robot)
      throw std::invalid_argument("Planner configuration and runtime robot disagree");
    auto planner = planner::make_planner(config);
    planner->reset();
    std::cout << "Loaded " << config.backend << " without starting any publishers.\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
