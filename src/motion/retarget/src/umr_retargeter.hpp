#pragma once
#include "retarget/height.hpp"
#include "retarget/retargeter.hpp"
#include "umr/solver.hpp"
#include "umr_human.hpp"

namespace retarget {
class UmrRetargeter final:public Retargeter {
public:
  static constexpr HeightMode height_mode = HeightMode::none;
  explicit UmrRetargeter(const nlohmann::json &config);
  nlohmann::json metadata() const override;
private:
  void seed(const std::vector<double> &qpos) override;
  void calibrate_height(double) override {}
  Output compute(const InputFrame &) override;
  umr::Assets assets_;
  UmrHuman human_;
  std::unique_ptr<UmrHuman> baseline_human_;
  umr::Solver solver_;
  std::unique_ptr<umr::Solver> baseline_solver_;
  bool source_arm_positions_=false;
  double source_arm_reach_scale_=1.;
  double robot_scale_=1;
  std::string stream_;
  std::vector<double> defaults_,seed_;
};
} // namespace retarget
