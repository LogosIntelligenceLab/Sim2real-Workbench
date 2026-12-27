#include <planner/backend.hpp>
#include <stdexcept>

class DemoPlanner final : public planner::Planner {
 public:
  explicit DemoPlanner(const planner::Config& config) {
    if (config.robot != "demo_bot" || config.joint_names != std::vector<std::string>{"hip_joint", "knee_joint"})
      throw std::invalid_argument("Expected Demo Bot joints");
  }
  void reset() override {}
  std::optional<planner::Prediction> step(const planner::Input& input) override {
    planner::ReferenceFrame frame;
    frame.position[2] = .81f;
    const float bend = input.advance ? input.command[0] : 0.f;
    frame.q = {bend, -bend};
    return planner::Prediction{input.now_ns, {frame}};
  }
};
ROBOT_PLANNER_REGISTER_BACKEND("demo_planner", DemoPlanner)
