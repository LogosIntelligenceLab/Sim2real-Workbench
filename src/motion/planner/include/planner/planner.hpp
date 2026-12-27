#pragma once
#include <memory>
#include <optional>

#include "planner/types.hpp"
namespace planner {
class Planner {
 public:
  virtual ~Planner() = default;
  virtual void reset() = 0;
  virtual std::optional<Prediction> step(const Input&) = 0;
  virtual size_t history_frames() const { return 0; }
  // Token-feedback models consume actual consecutive publications, without
  // interpolating them to a second clock and changing their sampled tokens.
  virtual bool discrete_history() const { return false; }
  virtual bool trajectory() const { return false; }
  virtual bool fixed_prefix() const { return false; }
  virtual std::optional<Prediction> predict(const Input& in, const std::vector<HistoryFrame>&) { return step(in); }
};
std::unique_ptr<Planner> replay(const std::string& trajectory);
struct Config {
  std::string robot;
  std::vector<std::string> joint_names;
  bool align_on_entry = false;
  std::vector<std::string> allowed_targets{"simulator"};
  std::string backend, artifact, command_source = "pico";
  std::string reference_topic = "/robot/reference",
              controller_topic = "/pico/controllers";
  Vec3 fixed_command{};
  std::array<std::array<float, 2>, 3> ranges{
      {{{-.5f, 1.f}}, {{-.5f, .5f}}, {{-1.f, 1.f}}}};
  bool allow_hybrid = false;
  float deadband = .08f;
};
std::unique_ptr<Planner> replay(const Config& config);
Config load_config(const std::string& path);
std::vector<std::string> available_planners();
std::unique_ptr<Planner> make_planner(const Config& config);
}  // namespace planner
