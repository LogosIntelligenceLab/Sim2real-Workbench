#include "motion38.hpp"
#include "planner/backend.hpp"
#include "common/onnx.hpp"
#ifdef MOTIONPLANNER_CACHE
#include "common/hash.hpp"
#include "planner_trt.hpp"
#include <NvInferRuntime.h>
#include <cuda_runtime_api.h>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#endif
#include <robot_description/body.hpp>
#include <random>

namespace planner {
using namespace motion38;

#ifdef MOTIONPLANNER_CACHE
namespace {
bool local_cache(const std::string& artifact) {
  std::ifstream file(MOTIONPLANNER_METADATA);
  const auto record = nlohmann::json::parse(file, nullptr, false);
  if (!record.is_object() || record.value("model", "") != MOTIONPLANNER_ONNX_SHA ||
      record.value("engine", "") != MOTIONPLANNER_ENGINE_SHA ||
      record.value("tensorrt", 0) != getInferLibVersion() ||
      robot::common::sha256(artifact) != MOTIONPLANNER_ONNX_SHA ||
      robot::common::sha256(MOTIONPLANNER_CACHE) != MOTIONPLANNER_ENGINE_SHA)
    return false;
  int device = 0;
  cudaDeviceProp gpu{};
  if (cudaGetDevice(&device) != cudaSuccess || cudaGetDeviceProperties(&gpu, device) != cudaSuccess)
    return false;
  constexpr char hex[] = "0123456789abcdef";
  std::string uuid;
  for (unsigned char byte : gpu.uuid.bytes) {
    uuid += hex[byte >> 4];
    uuid += hex[byte & 15];
  }
  return uuid == record.value("device", "");
}
}  // namespace
#endif

// The ONNX graph owns its sampling schedule and normalization.
class MotionPlanner final : public Planner {
 public:
  explicit MotionPlanner(const Config& profile) {
    if (profile.robot != "g1" || profile.joint_names.size() != 29 ||
        profile.joint_names != robot::description::body_layout("g1").joints)
      throw std::invalid_argument("MotionPlanner requires the G1 body layout");
    using Bindings = std::vector<std::pair<std::string, size_t>>;
    const Bindings inputs{{"history",570},{"goal",3},{"command",3},{"noise",1140}};
    const Bindings outputs{{"next_history",570},{"next_goal",3}};
#ifdef MOTIONPLANNER_CACHE
    try {
      if (local_cache(profile.artifact)) {
        auto bindings = inputs;
        bindings.insert(bindings.end(), outputs.begin(), outputs.end());
        engine_ = std::make_unique<PlannerTrt>(MOTIONPLANNER_CACHE, bindings);
        std::clog << "MotionPlanner loaded local TensorRT cache\n";
      }
    } catch (const std::exception& e) {
      std::clog << "MotionPlanner cache unavailable: " << e.what() << '\n';
    }
    if (!engine_)
#endif
    {
      model_ = std::make_unique<robot::common::OnnxModel>(profile.artifact,inputs,outputs,4);
    }
    initial_.position[2] = .7570216f;
    initial_.q = {-.312f,0,0,.669f,-.363f,0, -.312f,0,0,.669f,-.363f,0,
                  0,0,0, .2f,.2f,0,.6f,0,0,0, .2f,-.2f,0,.6f,0,0,0};
    reset();
  }

  void reset() override {
    rng_.seed(1701);
    normal_.reset();
    history_.clear();
    goal_.clear();
  }

  size_t history_frames() const override { return 15; }
  bool discrete_history() const override { return true; }

  std::optional<Prediction> step(const Input& input) override {
    if (input.advance) throw std::logic_error("MotionPlanner needs Reference history");
    return Prediction{input.now_ns, {initial_}};
  }

  std::optional<Prediction> predict(const Input& input, const std::vector<HistoryFrame>& h) override {
    if (h.size() != history_frames()) throw std::invalid_argument("MotionPlanner expects 15 poses");
    finite(input.command);
    std::vector<robot::common::Tensor> inputs{
        {"history",history_}, {"goal",goal_}, {"command",{input.command.begin(),input.command.end()}},
        {"noise",std::vector<float>(30*38)}};
    if (!continues(h)) {
      auto& history = inputs[0].values;
      history.resize(15*38);
      for (size_t t=0; t<h.size(); ++t) {
        const auto& frame = h[t].frame;
        if (frame.q.size() != 29) throw std::invalid_argument("Expected G1 history");
        auto* row = history.data()+t*38;
        std::copy(frame.position.begin(),frame.position.end(),row);
        const auto r = rotation(frame.orientation);
        for (int i=0; i<6; ++i) row[i+3] = r(i/3,i%3);
        std::copy(frame.q.begin(),frame.q.end(),row+9);
      }
      finite(history);
      const auto& last = h.back().frame;
      inputs[1].values = {last.position[0],last.position[1],yaw(last.orientation)};
    }
    for (auto& value : inputs[3].values) value = normal_(rng_);
    std::vector<float> next, goal;
#ifdef MOTIONPLANNER_CACHE
    if (engine_) {
      next = engine_->run(inputs,&goal);
    } else
#endif
    {
      auto output = model_->run(inputs);
      next = std::move(output[0].values);
      goal = std::move(output[1].values);
    }
    finite(next);
    finite(goal);
    Prediction result{input.now_ns, {}};
    auto previous = h.back().frame.orientation;
    for (int t=0; t<5; ++t) {
      const auto* row = next.data()+(10+t)*38;
      result.frames.push_back(decode_motion38(row, Vector::Zero(), Matrix::Identity(), previous,
                                              (t+1)*20000000LL));
    }
    history_ = std::move(next);
    goal_ = std::move(goal);
    return result;
  }

 private:
  bool continues(const std::vector<HistoryFrame>& h) const {
    // HorizonPlayback projects the last four queued poses into the next
    // request. Match their unmodified world positions and offsets, not joints
    // subject to clipping. A dropped prediction must not advance the goal.
    if (history_.empty()) return false;
    for (size_t t=11; t<15; ++t) {
      const auto& frame = h[t].frame;
      if (frame.offset_ns != int64_t(t-9)*20000000 ||
          !std::equal(frame.position.begin(),frame.position.end(),history_.begin()+t*38))
        return false;
    }
    return true;
  }

  ReferenceFrame initial_;
  std::mt19937 rng_;
  std::normal_distribution<float> normal_;
  std::unique_ptr<robot::common::OnnxModel> model_;
#ifdef MOTIONPLANNER_CACHE
  std::unique_ptr<PlannerTrt> engine_;
#endif
  std::vector<float> history_, goal_;
};
}  // namespace planner

ROBOT_PLANNER_REGISTER_BACKEND("g1_motionplanner", planner::MotionPlanner)
