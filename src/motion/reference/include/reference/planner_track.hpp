#pragma once
#include "reference/heading_alignment.hpp"
#include "reference/hybrid.hpp"

namespace reference {
// This timeline belongs to locomotion. Its generation also identifies pending
// inference across Planner <-> Hybrid switches, independently of the UI epoch.
class PlannerTrack {
 public:
  explicit PlannerTrack(size_t capacity): capacity_(capacity), history_(capacity) {}
  const History& history() const { return history_; }
  uint64_t generation() const { return generation_; }
  bool initialized() const { return history_.last()!=nullptr; }
  void interrupt() { ++generation_; }
  bool switch_mode(const std::string& from,const std::string& to) {
    if(uses_planner(from)&&uses_planner(to))return true;
    interrupt();
    history_=History(capacity_);
    return false;
  }
  Pose start(Pose seed,const Pose* anchor,size_t count,uint64_t period,uint64_t now) {
    if(initialized()||!period||!now||count>capacity_||count>(now-1)/period)
      throw std::invalid_argument("Invalid Planner initialization");
    if(anchor){
      HeadingAlignment alignment;
      alignment.anchor(seed,*anchor);
      seed=alignment.apply(seed);
    }
    // The caller commits the first nominal frame at now. This prefix only
    // exists in the Planner context and never appears in the output stream.
    for(size_t i=count;i>0;--i)history_.commit(seed,now-i*period,{},false);
    return seed;
  }
  void advance(const Pose& nominal,uint64_t now,const Vec3& command) {
    history_.commit(nominal,now,command,false);
  }
 private:
  size_t capacity_;
  History history_;
  uint64_t generation_=1;
};
}
