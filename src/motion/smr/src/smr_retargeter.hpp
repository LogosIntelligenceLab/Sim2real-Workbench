#pragma once
#include "common/onnx.hpp"
#include "arm_projection.hpp"
#include "retarget/retargeter.hpp"
#include <Eigen/Geometry>

namespace retarget {
class SmrRetargeter final : public Retargeter {
public:
  explicit SmrRetargeter(const nlohmann::json &config);
  nlohmann::json metadata() const override;
  const std::vector<float> &features() const { return inputs_[0].values; }
  const std::vector<float> &prediction() const { return prediction_; }

protected:
  void seed(const std::vector<double> &) override { restart_ = true; }
  void calibrate_height(double) override {}
  Output compute(const InputFrame &frame) override;

private:
  Output step(const InputBody &body);
  void reset(const InputBody &body);
  nlohmann::json manifest_;
  std::string manifest_hash_;
  std::unique_ptr<ArmProjection> projection_;
  std::unique_ptr<robot::common::OnnxModel> model_;
  std::vector<robot::common::Tensor> inputs_{{"features", {}}, {"cache", {}}, {"length", {0.f}}};
  std::array<Eigen::Vector3d, 15> points_;
  std::array<Eigen::Matrix3d, 15> frames_;
  Eigen::Vector3d waist_, previous_root_;
  Eigen::Matrix3d adjustment_, previous_rotation_;
  struct Joint {
    std::size_t prediction_index;
    double lower, upper;
  };
  std::vector<Joint> joint_map_;
  std::vector<float> prediction_;
  double scale_ = 1;
  bool restart_ = true, root_valid_ = false;
  std::optional<InputFrame> previous_input_;
  std::uint64_t last_step_ns_ = 0, steps_ = 0, resets_ = 0;
  Output output_;
};
} // namespace retarget
