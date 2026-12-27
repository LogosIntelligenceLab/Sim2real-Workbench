#pragma once
#include <string>
#include <vector>
#include <nlohmann/json.hpp>

namespace human_input {
// Devices publishing the standard ROS contract share a single adapter.
// A transport describes how frames arrive, independently of robot and solver.
enum class Transport { standard, pico, clip };
struct Source {
  const char* id;
  Transport transport;
  const char* topic;
  const char* message;
  const char* frame;
  const char* kind;
  const char* controller_topic;
  bool supports_hybrid;
  bool supports_smpl;
  bool controller() const { return *controller_topic != '\0'; }
  bool live() const { return transport != Transport::clip; }
};

inline constexpr char default_source[] = "vr";
const Source& source(const std::string& id);
const nlohmann::json& input_capabilities();
std::vector<std::string> input_sources();
}  // namespace human_input
