#include "planner/backend.hpp"

namespace {
class PrefixPlugin final : public planner::Planner {
 public:
  explicit PrefixPlugin(const planner::Config& config) : trajectory_(config.artifact.empty()) {}
  bool trajectory() const override { return trajectory_; }
  bool fixed_prefix() const override { return !trajectory_; }
  void reset() override {}
  std::optional<planner::Prediction> step(const planner::Input&) override { return {}; }
  std::optional<planner::Prediction> predict(const planner::Input& input,
                                           const std::vector<planner::HistoryFrame>& history) override {
    planner::Prediction prediction;
    for (const auto& item : history) prediction.frames.push_back(item.frame);
    if (input.command[0] < 0) {
      prediction.frames.pop_back();
      return prediction;
    }
    if (input.command[0] > 0) prediction.frames.front().orientation[0] *= 2.f;
    auto next = prediction.frames.back();
    next.orientation = {2, 0, 0, 0};
    prediction.frames.push_back(next);
    return prediction;
  }
 private:
  bool trajectory_;
};
}  // namespace
ROBOT_PLANNER_REGISTER_BACKEND("test_prefix", PrefixPlugin)
