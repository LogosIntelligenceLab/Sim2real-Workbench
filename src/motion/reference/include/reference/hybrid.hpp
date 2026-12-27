#pragma once
#include "reference/history.hpp"
#include "planner/planner.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace reference {
inline bool uses_planner(const std::string& mode){return mode=="planner"||mode=="retarget+planner";}
inline bool uses_retarget(const std::string& mode){return mode=="retarget"||mode=="retarget+planner";}
// Held PICO packets have a new production time on each tick. Only genuinely
// fresh samples or validated raw arrivals count toward input freshness.
class HybridInput {
 public:
  static constexpr uint64_t timeout_ns=150000000;
  void clear(){last_fresh_=0;}
  bool update(uint64_t now,uint64_t produced,bool fresh,bool manual_hold,uint64_t buffered_receive=0){
    if(manual_hold)clear();
    else if(fresh)last_fresh_=produced;
    if(!last_fresh_||now<last_fresh_)return false;
    // PICO may still be rebuilding an interpolation bracket after packets
    // resume. Bound that grace period by the buffer's sustained outage limit.
    const auto received=buffered_receive?buffered_receive:last_fresh_;
    if(now<received||now-received>=timeout_ns||now-last_fresh_>=250'000'000){
      clear();
      return false;
    }
    return true;
  }
 private:
  uint64_t last_fresh_=0;
};
// Commands belong to a Reference stream/epoch (checked by the caller).
class KeyboardCommand {
 public:
  void clear(){deadline_=0;axes_={};}
  void accept(uint64_t sequence,int forward,int left,int yaw,uint64_t expires,uint64_t now){
    if(forward < -1||forward > 1||left < -1||left > 1||yaw < -1||yaw > 1)
      throw std::invalid_argument("Invalid Planner keyboard direction");
    if(expires<=now||expires-now>300000000ULL||sequence<=sequence_)return;
    sequence_=sequence;deadline_=expires;axes_={float(forward),float(left),float(yaw)};
  }
  bool valid(uint64_t now)const{return now<deadline_;}
  planner::Vec3 command(uint64_t now,const planner::Config& config)const{
    if(now>=deadline_)return {};
    return planner::map_axes({-.25f*axes_[1],.25f*axes_[0]},{-.25f*axes_[2],0},config.ranges,config.deadband);
  }
 private:
  uint64_t sequence_=0,deadline_=0;
  planner::Vec3 axes_{};
};
}
