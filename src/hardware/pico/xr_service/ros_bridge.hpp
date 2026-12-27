#pragma once

#include "pico/packet_queue.hpp"
#include <QMetaObject>
#include <rclcpp/rclcpp.hpp>
#include <atomic>
#include <memory>
#include <thread>
#include <vector>

class DeviceManagement;

// Receives complete TCP frames independently of the SDK event loop.
class RosBridge {
 public:
  RosBridge(int argc, char** argv, DeviceManagement& devices);
  ~RosBridge();
  RosBridge(const RosBridge&) = delete;
  RosBridge& operator=(const RosBridge&) = delete;

 private:
  void publish_loop();

  std::shared_ptr<pico::PacketQueue> queue_ = std::make_shared<pico::PacketQueue>();
  pico::Decoder decoder_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<pico::msg::PicoBody>::SharedPtr body_;
  rclcpp::Publisher<pico::msg::VrInput>::SharedPtr controllers_;
  rclcpp::Publisher<pico::msg::PicoHeadset>::SharedPtr headset_;
  rclcpp::Publisher<pico::msg::PicoHands>::SharedPtr hands_;
  rclcpp::Publisher<pico::msg::PicoTrackers>::SharedPtr trackers_;
  std::vector<QMetaObject::Connection> connections_;
  std::atomic<bool> running_{true};
  std::thread worker_;
};
