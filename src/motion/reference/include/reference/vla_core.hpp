#pragma once
#include "reference/history.hpp"
#include <robot_description/vla_layout.hpp>
#include <algorithm>
#include <array>
#include <optional>
#include <string>
#include <stdexcept>
#include <vector>
#include <cmath>

namespace reference {
using robot::description::VlaLayout;
using VlaHands = std::array<std::vector<float>, 2>;
struct VlaFrame { Pose body; VlaHands hands{}; };
using VlaLimits = std::vector<std::array<double, 2>>;
std::vector<float> encode_vla_action(const VlaFrame&, const Pose&, const VlaLayout&);
VlaFrame decode_vla_action(const std::vector<float>&, const Pose&, const VlaLimits&,
                           const VlaLayout&, const VlaHands& measured = {});

// A paused reset changes posture in place, independently of inference playback.
class VlaReset {
 public:
  VlaReset(Pose standing,double seconds);
  void start(const VlaFrame& current,const VlaHands& hands,uint64_t now);
  std::optional<VlaFrame> sample(uint64_t now);
  void clear(){active_=false;}
  bool active()const{return active_;}
 private:
  Pose standing_;
  VlaFrame from_,to_;
  uint64_t start_=0,duration_;
  bool active_=false;
};

// Main-thread owner. A frame advances only after its actual ROS publication.
class VlaPlayback {
 public:
  void load(std::vector<VlaFrame> frames,uint64_t now,double fps=30) {
   if(frames.empty()||frames.size()>4096||!std::isfinite(fps)||fps<1||fps>50)throw std::invalid_argument("Invalid full-chunk playback contract");
   frames_=std::move(frames);fps_=fps;index_=0;start_=now;next_=now;published_=false;
  }
  void clear(){frames_.clear();index_=0;published_=false;}
  bool active()const{return !frames_.empty();}
  size_t index()const{return index_;}
  const VlaFrame* sample(uint64_t now) {
   if(!active())return nullptr;
   if(published_&&now>=next_) {
    if(index_+1==frames_.size()){clear();return nullptr;}
    ++index_;published_=false;
    // Do not skip frames or burst to catch up after a missed publication tick.
    if(now>next_+20000000)start_=now-uint64_t(index_*1000000000./fps_);
   }
   return &frames_[index_];
  }
  bool committed(){
   if(!active()||published_)return false;
   published_=true;next_=start_+uint64_t((index_+1)*1000000000./fps_);
   return true;
  }
  double fps()const{return fps_;}
 private:
  std::vector<VlaFrame> frames_;double fps_=30;size_t index_=0;uint64_t start_=0,next_=0;bool published_=false;
};
}
