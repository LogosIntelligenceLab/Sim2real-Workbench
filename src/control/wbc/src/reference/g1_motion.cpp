#include "wbc/g1_motion.hpp"
#include "wbc/joint_layout.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace wbc {
namespace {
using Quat = std::array<float,4>;
Quat normalize(Quat q) {
  float n=0;
  for(float v:q) n+=v*v;
  if(!std::isfinite(n)||n<1e-12f)throw std::invalid_argument("Invalid G1 quaternion");
  for(float& v:q)v/=std::sqrt(n);
  return q;
}
void finite(float value) {
  if(!std::isfinite(value))throw std::invalid_argument("Nonfinite G1 value");
}
}  // namespace

G1Motion::G1Motion(const std::string& path,int future_stride)
    :future_stride_(future_stride) {
  if(future_stride!=1&&future_stride!=5)throw std::invalid_argument("Invalid motion future stride");
  std::ifstream in(path);
  std::string magic;int rate=0;std::size_t count=0;
  // Both versions store the same 71 fields in hardware order.
  if (!(in >> magic >> rate >> count) ||
      (magic != "g1_motion_v1" && magic != "supermimic_motion_v1") ||
      rate != 50 || count < 2 || count > 10'000'000)
    throw std::invalid_argument("Invalid G1 motion header");
  for(const auto& expected:joint_names("g1")) {
    std::string name;
    if(!(in>>name)||name!=expected)throw std::invalid_argument("G1 motion joint order changed");
  }
  frames_.resize(count);
  for(auto& frame:frames_) {
    auto read=[&](auto& values){for(float& v:values){
      if(!(in>>v))throw std::invalid_argument("Truncated G1 motion");
      finite(v);}};
    read(frame.root_pos_w);read(frame.root_quat_wxyz);read(frame.joint_pos);
    read(frame.root_lin_vel_w);read(frame.root_ang_vel_w);read(frame.joint_vel);
    frame.root_quat_wxyz=normalize(frame.root_quat_wxyz);
  }
  std::string trailing;
  if(in>>trailing)throw std::invalid_argument("Trailing G1 motion data");
}

std::optional<SonicWindow> G1Motion::sample_sonic() {
  if(frame_>=frames_.size())return std::nullopt;
  SonicWindow window;
  window.generation=generation_;
  for(std::size_t i=0;i<10;++i) {
    const auto k=std::min(frame_+i*future_stride_,frames_.size()-1);
    window.frames[i]=frames_[k];
  }
  return window;
}
}  // namespace wbc
