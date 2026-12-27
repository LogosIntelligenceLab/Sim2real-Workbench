#pragma once
#include "planner/planner.hpp"

namespace planner {
struct MotionStyle {
  std::string name = "Neutral_FW";
  float cfg = 1.f;
  float strength = 1.f;
  bool guided() const { return cfg != 0 && cfg != 1 && strength != 0; }
};

class MotionPlanner15x30 final : public Planner {
 public:
  struct Result {
    std::vector<float> encoded, normalized;
    std::vector<ReferenceFrame> frames;
  };
  explicit MotionPlanner15x30(const Config& config);
  ~MotionPlanner15x30() override;
  void reset() override;
  size_t history_frames() const override { return 15; }
  bool discrete_history() const override { return true; }
  std::optional<Prediction> step(const Input&) override;
  std::optional<Prediction> predict(const Input&, const std::vector<HistoryFrame>&) override;
  Result infer(const std::vector<HistoryFrame>&, Vec3 command, std::vector<float> noise,
               const MotionStyle& style = {});
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace planner
