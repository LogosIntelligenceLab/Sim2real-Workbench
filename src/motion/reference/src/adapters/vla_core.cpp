#include <robot_description/body.hpp>
#include "reference/vla_core.hpp"
#include <cmath>
namespace reference {
VlaReset::VlaReset(Pose standing,double seconds):standing_(standing) {
 validate(standing_);
 if(!std::isfinite(seconds)||seconds<=0||seconds>10)throw std::invalid_argument("Invalid VLA reset duration");
 duration_=uint64_t(seconds*1e9);
}
void VlaReset::start(const VlaFrame& current,const VlaHands& hands,uint64_t now) {
 validate(current.body);
 if (current.body.q.size() != standing_.q.size()) throw std::invalid_argument("VLA reset body mismatch");
 for (size_t side = 0; side < hands.size(); ++side) {
  if (hands[side].size() != current.hands[side].size())
   throw std::invalid_argument("VLA reset hand dimension mismatch");
  for (size_t i = 0; i < hands[side].size(); ++i)
   if (!std::isfinite(hands[side][i]) || !std::isfinite(current.hands[side][i]))
    throw std::invalid_argument("Nonfinite VLA reset hand target");
 }
 from_=current;to_={standing_,hands};
 to_.body.position[0]=from_.body.position[0];to_.body.position[1]=from_.body.position[1];
 const double yaw=reference::yaw(reference::normalize(from_.body.orientation));
 to_.body.orientation={float(std::cos(yaw/2)),0,0,float(std::sin(yaw/2))};
 start_=now;active_=true;
}
std::optional<VlaFrame> VlaReset::sample(uint64_t now) {
 if(!active_)return {};
 const double u=now<=start_?0.:std::min(1.,double(now-start_)/duration_);
 if(u==1.){active_=false;return to_;}
 if(u==0.)return from_;
 const double weight=u*u*u*(10+u*(-15+6*u));
 VlaFrame frame;frame.body=interpolate(from_.body,to_.body,weight);
 // Quaternion slerp can drift in yaw while removing roll and pitch. Re-anchor
 // every sample so the entire transition, not just its endpoints, stays put.
 const double angle=reference::yaw(to_.body.orientation)-reference::yaw(frame.body.orientation);
 frame.body.orientation=reference::normalize(reference::multiply(
  {float(std::cos(angle/2)),0,0,float(std::sin(angle/2))},frame.body.orientation));
 frame.hands=from_.hands;
 for(size_t side=0;side<2;++side)for(size_t i=0;i<frame.hands[side].size();++i)
  frame.hands[side][i]=float(from_.hands[side][i]+weight*(to_.hands[side][i]-from_.hands[side][i]));
 return frame;
}
namespace {
using F = VlaLayout::Field;
Quat heading_rotation(double angle) {
  return {float(std::cos(angle / 2)), 0, 0, float(std::sin(angle / 2))};
}
}  // namespace

// History, RTC anchors and committed prefixes use the exact inverse of decoding.
std::vector<float> encode_vla_action(const VlaFrame& frame, const Pose& anchor, const VlaLayout& io) {
  validate(frame.body);
  validate(anchor);
  if (frame.body.q.size() != io.joints.size() || anchor.q.size() != io.joints.size())
    throw std::invalid_argument("Invalid VLA body layout");
  std::vector<float> row;
  row.reserve(io.action_dim);
  const double angle = io.world ? 0 : yaw(normalize(anchor.orientation));
  for (auto field : io.outputs) {
    if (field == F::q) {
      for (auto i : io.body_indices) row.push_back(frame.body.q[i]);
    } else if (field == F::position) {
      const double x = frame.body.position[0] - (io.world ? 0 : anchor.position[0]);
      const double y = frame.body.position[1] - (io.world ? 0 : anchor.position[1]);
      row.push_back(float(std::cos(angle)*x + std::sin(angle)*y));
      row.push_back(float(-std::sin(angle)*x + std::cos(angle)*y));
      row.push_back(frame.body.position[2]);
    } else if (field == F::orientation) {
      const auto q = normalize(multiply(heading_rotation(-angle), normalize(frame.body.orientation)));
      row.insert(row.end(), q.begin(), q.end());
    } else {
      const size_t side = field == F::right;
      const auto& mapping = io.sides[side];
      if (frame.hands[side].size() != mapping.device.joints.size())
        throw std::invalid_argument("Invalid VLA hand layout");
      for (auto i : mapping.indices) row.push_back(frame.hands[side][i]);
    }
  }
  for (float v : row) if (!std::isfinite(v)) throw std::invalid_argument("Nonfinite VLA action");
  return row;
}

VlaFrame decode_vla_action(const std::vector<float>& row, const Pose& anchor, const VlaLimits& limits,
                           const VlaLayout& io, const VlaHands& measured) {
  validate(anchor);
  if (row.size() != io.action_dim || anchor.q.size() != io.joints.size() || limits.size() != io.joints.size())
    throw std::invalid_argument("Invalid VLA action layout");
  for (float v : row) if (!std::isfinite(v)) throw std::invalid_argument("Nonfinite VLA action");
  // A model without hand outputs holds the sampled hardware positions.
  VlaFrame frame{anchor, measured};
  size_t k = 0;
  const double angle = io.world ? 0 : yaw(normalize(anchor.orientation));
  for (auto field : io.outputs) {
    if (field == F::q) {
      for (auto i : io.body_indices)
        frame.body.q[i] = float(std::clamp(double(row[k++]), limits[i][0], limits[i][1]));
    } else if (field == F::position) {
      const double x = row[k++], y = row[k++];
      frame.body.position = {float((io.world ? 0 : anchor.position[0]) + std::cos(angle)*x - std::sin(angle)*y),
                             float((io.world ? 0 : anchor.position[1]) + std::sin(angle)*x + std::cos(angle)*y),
                             row[k++]};
    } else if (field == F::orientation) {
      Quat q{};
      double norm = 0;
      for (auto& value : q) { value = row[k++]; norm += double(value)*value; }
      if (norm < 1e-12) throw std::invalid_argument("Zero VLA quaternion");
      frame.body.orientation = normalize(multiply(heading_rotation(angle), normalize(q)));
    } else {
      const size_t side = field == F::right;
      const auto& spec = io.sides[side];
      auto& values = frame.hands[side];
      values.resize(spec.device.joints.size());
      for (auto i : spec.indices) {
        const auto v = row[k++];
        values[i] = spec.device.lower.empty() ? v : std::clamp(v, spec.device.lower[i], spec.device.upper[i]);
      }
    }
  }
  validate(frame.body);
  for (size_t i = 0; i < io.sides.size(); ++i)
    if (io.sides[i].attached && frame.hands[i].size() != io.sides[i].device.joints.size())
      throw std::invalid_argument("Missing VLA hand target");
  return frame;
}
}  // namespace reference
