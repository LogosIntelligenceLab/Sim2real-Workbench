#pragma once
#include "retarget/height.hpp"

#include "retarget/core.hpp"
#include "retarget/retargeter.hpp"

namespace retarget {

class IKRetargeter final : public Retargeter {
public:
  static constexpr HeightMode height_mode = HeightMode::optional;
  explicit IKRetargeter(const Json &config) : config_(config), ik_(config) {}
  Json metadata() const override;

private:
  void seed(const std::vector<double> &qpos) override { ik_.set_qpos(qpos); }
  void calibrate_height(double metres) override { ik_.height(metres); }
  Output compute(const InputFrame &frame) override;
  Json config_;
  IK ik_;
};

} // namespace retarget
