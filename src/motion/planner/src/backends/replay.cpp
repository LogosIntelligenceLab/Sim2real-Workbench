#include "planner/planner.hpp"
#include <planner/replay_reader.hpp>

namespace planner {
namespace {
class Replay final : public Planner {
  std::vector<robot::replay::ReplayFrame> frames_;
  size_t index_ = 0;

 public:
  explicit Replay(const std::string& path) : frames_(robot::replay::read(path)) {}
  explicit Replay(const Config& config)
      : frames_(robot::replay::read(config.artifact, config.robot, config.backend)) {}
  void reset() override { index_ = 0; }
  std::optional<Prediction> step(const Input& in) override {
    if (index_ >= frames_.size()) return std::nullopt;
    const auto& f = frames_[index_];
    ReferenceFrame frame{f.joints, f.position, f.orientation};
    if (in.advance) ++index_;
    return Prediction{in.now_ns, {frame}};
  }
};
}  // namespace
std::unique_ptr<Planner> replay(const std::string& path) {
  return std::make_unique<Replay>(path);
}
std::unique_ptr<Planner> replay(const Config& config) {
  return std::make_unique<Replay>(config);
}
}  // namespace planner
