#pragma once

#include <rclcpp/expand_topic_or_service_name.hpp>
#include <yaml-cpp/yaml.h>
#include <arpa/inet.h>
#include <algorithm>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace video {
struct Source {
  std::string topic, layout = "mono", view = "full";
  int fps = 30, preview_max_width = 0, preview_jpeg_quality = 70;

  void validate() const {
    if (topic.empty() || topic.front() != '/' ||
        rclcpp::expand_topic_or_service_name(topic, "video_sender", "/") != topic)
      throw std::invalid_argument("expected an absolute ROS topic");
    if ((layout != "mono" && layout != "side_by_side") ||
        (view != "full" && view != "left_half" && view != "right_half") ||
        (layout == "mono" && view != "full"))
      throw std::invalid_argument("invalid layout/view combination");
    if (fps < 1 || fps > 60) throw std::invalid_argument("fps must be 1..60");
    if (preview_max_width && (preview_max_width < 32 || preview_max_width > 4096 || preview_max_width % 2))
      throw std::invalid_argument("preview_max_width must be 0 or an even value from 32 to 4096");
    if (preview_jpeg_quality < 1 || preview_jpeg_quality > 100)
      throw std::invalid_argument("preview_jpeg_quality must be 1..100");
  }
};

struct Options {
  std::string host, default_camera;
  int port, control_port;
  bool discover_topics = true;
  std::vector<std::pair<std::string, Source>> streams;
};

inline void check_keys(const YAML::Node& node, const std::set<std::string>& allowed) {
  if (!node.IsMap()) throw std::invalid_argument("expected a YAML mapping");
  std::set<std::string> seen;
  for (const auto& entry : node) {
    auto key = entry.first.as<std::string>();
    if (!seen.insert(key).second) throw std::invalid_argument("duplicate key: " + key);
    if (!allowed.empty() && !allowed.count(key)) throw std::invalid_argument("unknown key: " + key);
  }
}

inline Options load_config(const std::string& path) {
  const auto root = YAML::LoadFile(path);
  check_keys(root, {"host", "port", "control_port", "default_camera", "streams", "discover_topics"});
  Options options;
  if (root["discover_topics"]) options.discover_topics = root["discover_topics"].as<bool>();
  options.host = root["host"] ? root["host"].as<std::string>() : "0.0.0.0";
  options.port = root["port"] ? root["port"].as<int>() : 13579;
  options.control_port = root["control_port"] ? root["control_port"].as<int>() : 13581;
  in_addr address{};
  if (inet_pton(AF_INET, options.host.c_str(), &address) != 1 ||
      options.port < 1 || options.port > 65535 || options.control_port < 1 ||
      options.control_port > 65535 || options.port == options.control_port)
    throw std::invalid_argument("expected an IPv4 host and distinct TCP ports in 1..65535");

  const auto streams = root["streams"];
  check_keys(streams, {});
  if (!streams.size()) throw std::invalid_argument("configure at least one video stream");
  for (const auto& entry : streams) {
    const auto id = entry.first.as<std::string>();
    if (id.empty() || id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-") != std::string::npos)
      throw std::invalid_argument("invalid camera_id: " + id);
    try {
      const auto& spec = entry.second;
      check_keys(spec, {"topic", "layout", "view", "fps", "preview_max_width", "preview_jpeg_quality"});
      Source source;
      source.topic = spec["topic"].as<std::string>();
      if (spec["layout"]) source.layout = spec["layout"].as<std::string>();
      if (spec["view"]) source.view = spec["view"].as<std::string>();
      if (spec["fps"]) source.fps = spec["fps"].as<int>();
      if (spec["preview_max_width"]) source.preview_max_width = spec["preview_max_width"].as<int>();
      if (spec["preview_jpeg_quality"]) source.preview_jpeg_quality = spec["preview_jpeg_quality"].as<int>();
      source.validate();
      options.streams.emplace_back(id, std::move(source));
    } catch (const std::exception& e) {
      throw std::invalid_argument("stream " + id + ": " + e.what());
    }
  }
  options.default_camera = root["default_camera"] ? root["default_camera"].as<std::string>() : options.streams.front().first;
  if (!streams[options.default_camera]) throw std::invalid_argument("unknown default_camera: " + options.default_camera);
  return options;
}
}  // namespace video
