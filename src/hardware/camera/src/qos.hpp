#pragma once

#include <rclcpp/rclcpp.hpp>

namespace camera {
inline rclcpp::QoS image_qos() { return rclcpp::SensorDataQoS().keep_last(2); }
}
