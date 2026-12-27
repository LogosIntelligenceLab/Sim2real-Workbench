#include "ros_bridge.hpp"
#include "pico/diagnostics.hpp"
#include "DeviceManage/devicemanagement.h"
#include "Business_global.h"
#include <QByteArray>
#include <QString>
#include <exception>
#include <string>

RosBridge::RosBridge(int argc, char** argv, DeviceManagement& devices) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  node_ = std::make_shared<rclcpp::Node>("pico_ros_publisher");
  auto qos = rclcpp::QoS(8).reliable();
  body_ = node_->create_publisher<pico::msg::PicoBody>("/pico/body_raw", qos);
  controllers_ = node_->create_publisher<pico::msg::VrInput>("/pico/controllers", qos);
  headset_ = node_->create_publisher<pico::msg::PicoHeadset>("/pico/headset", qos);
  hands_ = node_->create_publisher<pico::msg::PicoHands>("/pico/hands", qos);
  trackers_ = node_->create_publisher<pico::msg::PicoTrackers>("/pico/trackers", qos);

  // Direct callbacks run on the TCP worker. Capture only shared, thread-safe
  // data so an in-flight callback can finish even after disconnect().
  auto& events = devices.m_connectEvent;
  using Events = DevConnSDK::ConnectEventHandlerInQt;
  connections_.push_back(QObject::connect(&events, &Events::packetReceived, &events,
      [queue = queue_](const QString& device, int command, const QByteArray& data) {
        if (command != TCP_CLIENT_MSG_DEVICE_STATE_JSON) return;
        const auto mono = peripheral::mono_ns(), wall = peripheral::wall_ns();
        try {
          queue->push(device.toStdString(), std::string(data.constData(), data.size()), mono, wall);
        } catch (const std::exception& e) {
          RCLCPP_ERROR(rclcpp::get_logger("pico_ros_publisher"), "PICO receive queue: %s", e.what());
        }
      }, Qt::DirectConnection));
  connections_.push_back(QObject::connect(&events, &Events::userLeaveSignal, &events,
      [queue = queue_](const QString&) { queue->reset_stream(); }, Qt::DirectConnection));
  connections_.push_back(QObject::connect(&events, &Events::connectStatusSignal, &events,
      [queue = queue_](bool connected) { if (!connected) queue->reset_stream(); }, Qt::DirectConnection));
  worker_ = std::thread([this] { publish_loop(); });
}

RosBridge::~RosBridge() {
  for (const auto& connection : connections_) QObject::disconnect(connection);
  running_ = false;
  if (worker_.joinable()) worker_.join();
  trackers_.reset(); hands_.reset(); headset_.reset(); controllers_.reset(); body_.reset();
  node_.reset();
  if (rclcpp::ok()) rclcpp::shutdown();
}

void RosBridge::publish_loop() {
  uint64_t errors = 0, dropped = 0;
  pico::ReceiveDiagnostics diagnostics;
  uint64_t last_spike_log = 0, last_idle_log = 0;
  RCLCPP_INFO(node_->get_logger(),
      "PICO diagnostics enabled: summary every 5 s, spike threshold 50 ms; "
      "rx=TCP frame interval, sdk=device timestamp interval, "
      "queue=callback-to-worker wait, work=decode plus five ROS publishes; clocks are not synchronized");
  while (running_ && rclcpp::ok()) {
    pico::Packet packet;
    if (!queue_->read(packet)) {
      const auto now = peripheral::mono_ns();
      if (diagnostics.idle_ms(now) > 250 && now-last_idle_log >= 1000000000ULL) {
        last_idle_log = now;
        RCLCPP_WARN(node_->get_logger(), "PICO receive idle: idle_ms=%.2f", diagnostics.idle_ms(now));
      }
      if (diagnostics.report_due(now))
        RCLCPP_INFO(node_->get_logger(), "%s", diagnostics.report(now).c_str());
      continue;
    }
    const auto started = peripheral::mono_ns();
    auto timing = diagnostics.received(packet.stream, packet.device, packet.mono, started, packet.dropped);
    bool valid = false, has_body = false;
    uint64_t sdk = 0;
    try {
      auto decoded = decoder_.decode(packet, peripheral::wall_ns());
      sdk = decoded.headset.sdk_timestamp_ns;
      has_body = decoded.body.has_value();
      if (decoded.body) body_->publish(*decoded.body);
      controllers_->publish(decoded.controllers);
      headset_->publish(decoded.headset);
      hands_->publish(decoded.hands);
      trackers_->publish(decoded.trackers);
      valid = true;
      if (packet.dropped != dropped) {
        dropped = packet.dropped;
        RCLCPP_WARN(node_->get_logger(), "PICO receive queue overflow: %lu", dropped);
      }
    } catch (const std::exception& e) {
      if (++errors == 1 || errors % 100 == 0)
        RCLCPP_ERROR(node_->get_logger(), "Invalid PICO packet (%lu): %s", errors, e.what());
    }
    const auto finished = peripheral::mono_ns();
    diagnostics.completed(timing, sdk, has_body, started, finished, valid);
    if (timing.new_stream || timing.sdk_reset)
      RCLCPP_INFO(node_->get_logger(), "PICO timing source: stream=%s sequence=%lu new_stream=%d sdk_clock_reset=%d",
                  packet.stream.c_str(), packet.sequence, timing.new_stream, timing.sdk_reset);
    // A severe event must not be hidden by an earlier small spike in this second.
    const bool severe = timing.rx_gap_ms >= 200 || timing.sdk_gap_ms >= 200 ||
                        timing.queue_ms >= 200 || timing.work_ms >= 200;
    if (timing.spike() && (severe || !last_spike_log || finished-last_spike_log >= 1000000000ULL)) {
      last_spike_log = finished;
      RCLCPP_WARN(node_->get_logger(),
          "PICO timing spike: sequence=%lu rx_gap_ms=%.2f sdk_gap_ms=%.2f queue_wait_ms=%.2f "
          "decode_publish_ms=%.2f dropped_total=%lu stream=%s rx_mono_ns=%lu rx_wall_ns=%lu "
          "sdk_timestamp_ns=%lu worker_start_ns=%lu worker_finish_ns=%lu "
          "(all spikes counted; warnings limited to 1/s except >=200ms)",
          packet.sequence, timing.rx_gap_ms, timing.sdk_gap_ms, timing.queue_ms, timing.work_ms, packet.dropped,
          packet.stream.c_str(), packet.mono, packet.wall, sdk, started, finished);
    }
    if (diagnostics.report_due(finished))
      RCLCPP_INFO(node_->get_logger(), "%s", diagnostics.report(finished).c_str());
  }
}
