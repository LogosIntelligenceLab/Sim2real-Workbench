#pragma once
#include "retarget/retargeter.hpp"
#include "umr/smplh.hpp"
namespace retarget {
struct UmrTargets {
  umr::Surface surface;
  umr::Rotations global;
  Eigen::Quaterniond root;
  bool reset = false;
  uint64_t timestamp_ns = 0;
};
class UmrHuman {
public:
  UmrHuman(const nlohmann::json&, const umr::Assets&);
  std::shared_ptr<const UmrTargets> prepare(const InputFrame&);
  const umr::Smplh& human() const {return human_;}
  double leg_scale() const {return leg_scale_;}
  double ground_offset() const {return ground_offset_;}
private:
  const umr::Assets& assets_;
  umr::Smplh human_;
  bool source_arm_positions_;
  double source_arm_reach_scale_,leg_scale_=0,robot_scale_=1,ground_offset_=0;
  std::string stream_;
};
}
