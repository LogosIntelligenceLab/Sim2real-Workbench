#pragma once
#include <robot_description/body.hpp>
namespace wbc {
inline const std::vector<std::string>& joint_names(const std::string& robot) { return robot::description::body_layout(robot).joints; }
}
