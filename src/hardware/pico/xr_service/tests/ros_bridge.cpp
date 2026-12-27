#include "ros_bridge.hpp"
#include "DeviceManage/devicemanagement.h"
#include "Model/tcpconnectionmodel.h"
#include <QCoreApplication>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>
#include <unistd.h>

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  auto domain = std::to_string(80 + getpid() % 100);
  setenv("ROS_DOMAIN_ID", domain.c_str(), 1);
  setenv("ROS_LOCALHOST_ONLY", "1", 1);
  unsetenv("CYCLONEDDS_URI");
  try {
    QCoreApplication app(argc, argv);
    DeviceManagement devices;
    RosBridge bridge(argc, argv, devices);
    auto observer = std::make_shared<rclcpp::Node>("xr_ros_bridge_test");
    auto qos = rclcpp::QoS(8).reliable();
    std::vector<uint64_t> body, controllers;
    std::vector<std::string> streams;
    size_t headset = 0, hands = 0, trackers = 0;
    auto b = observer->create_subscription<pico::msg::PicoBody>("/pico/body_raw", qos,
        [&](pico::msg::PicoBody::ConstSharedPtr m) { body.push_back(m->sequence); });
    auto c = observer->create_subscription<pico::msg::VrInput>("/pico/controllers", qos,
        [&](pico::msg::VrInput::ConstSharedPtr m) {
          controllers.push_back(m->sequence); streams.push_back(m->stream_id);
        });
    auto h = observer->create_subscription<pico::msg::PicoHeadset>("/pico/headset", qos,
        [&](pico::msg::PicoHeadset::ConstSharedPtr) { ++headset; });
    auto hs = observer->create_subscription<pico::msg::PicoHands>("/pico/hands", qos,
        [&](pico::msg::PicoHands::ConstSharedPtr) { ++hands; });
    auto t = observer->create_subscription<pico::msg::PicoTrackers>("/pico/trackers", qos,
        [&](pico::msg::PicoTrackers::ConstSharedPtr) { ++trackers; });
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (c->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(observer);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (c->get_publisher_count() != 1) throw std::runtime_error("publisher discovery failed");
    std::ifstream file(argv[1]);
    if (!file) throw std::runtime_error("missing PICO fixture");
    auto rows = nlohmann::json::parse(file);
    // No Qt main loop is being pumped. TCP-to-ROS must still make progress.
    auto send = [&](size_t count, bool reconnect) {
      std::thread tcp([&] {
        DevConnSDK::TCPConnectionModel model;
        model.m_uid = "fixture-device";
        model.m_connectHandlerInQt = &devices.m_connectEvent;
        if (reconnect) emit devices.m_connectEvent.userLeaveSignal(model.m_uid);
        for (size_t i = 0; i < count; ++i) {
          const auto input = rows[i].at("input").get<std::string>();
          DevConnSDK::TcpMessage msg;
          msg.m_head.head = 0x3f;
          msg.m_head.length = input.size();
          msg.m_tail.timeStamp = 1;
          msg.m_tail.tail = 0xa5;
          msg.m_msg = QByteArray(input.data(), input.size());
          msg.m_head.cmd = 0x72;  // Custom SDK messages must never enter the pose queue.
          model.onClientMsg(msg);
          msg.m_head.cmd = 0x6d;
          model.onClientMsg(msg);
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      });
      tcp.join();
    };
    send(rows.size(), false);
    deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while ((controllers.size() < 5 || body.size() < 3 || headset < 5 || hands < 5 || trackers < 5)
           && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(observer);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (controllers != std::vector<uint64_t>{0, 1, 2, 3, 4} ||
        body != std::vector<uint64_t>{0, 2, 4} || headset != 5 || hands != 5 || trackers != 5)
      throw std::runtime_error("ROS topics differ from the PICO fixture");
    send(1, true);
    deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (controllers.size() < 6 && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(observer);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (controllers.size() != 6 || controllers.back() != 0 || streams.back() == streams.front())
      throw std::runtime_error("device reconnect did not reset stream identity");
    std::cout << "XR signal publishes five ROS topics and resets stream on disconnect\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
