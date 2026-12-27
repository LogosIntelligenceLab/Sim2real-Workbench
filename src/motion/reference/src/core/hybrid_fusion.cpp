#include "reference/hybrid_fusion.hpp"
#include "retarget/hybrid_ik.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace reference {
namespace {
// ZYX pitch of the pelvis forward axis. World heading and translation belong
// to the Planner, including when Retarget has a different origin or heading.
double pitch(const Pose& p) {
  const auto q = normalize(p.orientation);
  return std::asin(std::clamp(2.*(q[0]*q[2]-q[1]*q[3]),-1.,1.));
}
}
void HybridFusion::check() const {
  if (!std::isfinite(hip_max) || hip_max<=0 || hip_max>1. ||
      !std::isfinite(hip_step) || hip_step<=0 ||
      !std::isfinite(upper_step) || upper_step<=0)
    throw std::invalid_argument("Invalid Hybrid hip range or joint velocity");
}

HybridFusion::Result HybridFusion::compose(const Pose& planned, const Pose& previous,
    const Pose* tracked, const Limits& limits, double previous_bend, double weight, double entry_bend) const {
  if (planned.q.size()!=joint_count || previous.q.size()!=joint_count ||
      (tracked && tracked->q.size()!=joint_count) || limits.size()!=joint_count ||
      !std::isfinite(weight) || weight<0 || weight>1 || !std::isfinite(previous_bend) || !std::isfinite(entry_bend))
    throw std::invalid_argument("Invalid G1 Hybrid reference");
  if (tracked) validate(*tracked);
  Pose out=planned;
  for (size_t i=upper_begin;i<joint_count;++i) {
    const float from=previous.q[i];
    const float target=tracked ? std::clamp(tracked->q[i],float(limits[i][0]),float(limits[i][1])) : from;
    out.q[i]=from+std::clamp(float(weight*(target-from)),-upper_step,upper_step);
  }

  // Rotate about the common pitch axis, counter-rotating both hips. Always
  // apply the offset to this tick's nominal pose, including during input gaps.
  const double requested=tracked ? (1-weight)*entry_bend+weight*(pitch(*tracked)-pitch(planned)) : previous_bend;
  std::vector<double> q(out.position.begin(),out.position.end());
  q.insert(q.end(),out.orientation.begin(),out.orientation.end());
  q.insert(q.end(),out.q.begin(),out.q.end());
  const double bend=retarget::HybridIk::correct(q,limits,previous_bend,requested,hip_step,hip_max,pivot);
  std::copy_n(q.begin(),3,out.position.begin());
  std::copy_n(q.begin()+3,4,out.orientation.begin());
  std::copy(q.begin()+7,q.end(),out.q.begin());
  return {out,bend};
}
}
