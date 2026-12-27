#pragma once
#include "human_input/sample.hpp"
#include <robot_interfaces/msg/human_body_input.hpp>
#include <robot_interfaces/msg/pico_body.hpp>

namespace human_input {
HumanSample decode(const robot_interfaces::msg::HumanBodyInput& message);
HumanSample decode(const robot_interfaces::msg::PicoBody& message);
}  // namespace human_input
