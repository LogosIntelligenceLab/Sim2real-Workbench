#pragma once

#include "wbc/core.hpp"
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace wbc {
// Caller serializes ROS input and control-thread access.
class KeyboardVelocity {
 public:
  using Clock=std::chrono::steady_clock;
  void accept(uint64_t sequence,int forward,int left,int yaw,Clock::time_point now){
    if(forward < -1||forward > 1||left < -1||left > 1||yaw < -1||yaw > 1)
      throw std::invalid_argument("Invalid keyboard direction");
    if(sequence<=sequence_)return;
    sequence_=sequence;
    // A quarter of the configured joystick range on each axis.
    axes_={};axes_[0][0]=-0.25f*left;axes_[0][1]=0.25f*forward;axes_[1][0]=-0.25f*yaw;
    deadline_=now+std::chrono::milliseconds(250);
  }
  Axes axes(bool velocity,const Axes& pico,Clock::time_point now){
    if(!velocity){axes_={};return pico;}
    for(const auto& side:pico)for(float value:side)if(std::abs(value)>0.05f){axes_={};return pico;}
    if(now>=deadline_)axes_={};
    return axes_;
  }
 private:
  uint64_t sequence_=0;
  Axes axes_{};
  Clock::time_point deadline_{};
};
}
