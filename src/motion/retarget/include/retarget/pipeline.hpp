#pragma once
#include <memory>
#include <optional>
#include <robot_interfaces/msg/robot_reference.hpp>
#include <robot_interfaces/msg/human_body_reference.hpp>
#include "retarget/core.hpp"
#include "human_input/sample.hpp"
#include "human_input/pico_buffer.hpp"
namespace retarget {
using human_input::HumanClip;
using human_input::HumanSample;
using human_input::PicoBuffer;
using human_input::PicoBufferConfig;
using human_input::input_capabilities;
using human_input::input_sources;
using human_input::read_human_clip;

struct UmrTargets;
struct Options {
  std::shared_ptr<const HumanClip> clip;
  std::string input_source = human_input::default_source;
  std::string robot, config, topic, strategy = "bootstrap";
  double hz = 30, height = 0, target = .01;
  int bootstrap = 30, viewer_port = 8081;
  bool hands = false, viewer = true, voice = true;
  std::optional<std::string> hand_id;
  PicoBufferConfig pico_buffer;
};
// Preflight resolved input and hand settings without creating a ROS node.
// Call make_retargeter(config) separately to check the selected body solver.
void validate_source(const Options& options, const Json& config);
struct Packet {
  bool robot_pose_valid = true;
  std::shared_ptr<const UmrTargets> human_targets;
  robot_interfaces::msg::HumanBodyReference human;
  robot_interfaces::msg::RobotReference reference;
  Json display;
};
struct Sample { Packet packet; uint64_t epoch = 0, produced_ns = 0; };
// Owns the ROS input cache and solver thread; never publishes RobotReference.
class Pipeline {
 public:
  Pipeline(Options, Json);
  ~Pipeline();
  void activate(uint64_t epoch, bool targets_only = false);
  void deactivate();
  void pause(bool);
  void reset();
  void ground();
  // Schedule the next solve from the publisher's steady-clock tick.
  void request_tick(uint64_t publication_ns);
  // Read the pose and buffer phase under the same lock.
  std::optional<Sample> latest(Json& input_status) const;
  std::vector<robot_interfaces::msg::EndEffectorReference> hands() const;
  std::string error() const;
  static void validate_schedule(const Options&, const Json&);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
int standalone_main(int argc, char** argv);
}
