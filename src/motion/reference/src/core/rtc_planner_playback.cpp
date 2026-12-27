#include "reference/rtc_planner_playback.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace reference {
void RtcPlannerPlayback::clear(){queue_.clear();tail_.clear();expected_.clear();pending_=arming_=active_=false;clipped_joint_values_=0;max_joint_clip_rad_=0;}
std::optional<RtcPlannerPlayback::Request> RtcPlannerPlayback::prepare(const History& history,planner::Input input){
  if(pending_||arming_||(active_&&queue_.size()>5))return {};
  Request request{input,{}};
  if(active_){
    for(size_t i=0;i<tail_.size();++i)request.prefix.push_back({tail_[i],{},input.now_ns+i*20000000ULL,false});
  }else if(history.last()){
    request.prefix=history.window(5,20000000);
    if(request.prefix.empty())return {};
  }
  expected_.clear();for(const auto& row:request.prefix)expected_.push_back(row.frame);
  pending_=true;return request;
}
void RtcPlannerPlayback::accept(planner::Prediction prediction,const JointLimits& limits){
  if(!pending_||prediction.frames.size()!=10)throw std::runtime_error("Unexpected RTC Planner forecast");
  for(size_t i=0;i<10;++i){
    if(prediction.frames[i].q.size()!=limits.size())throw std::invalid_argument("RTC Planner joint layout mismatch");
    validate(prediction.frames[i]);
    if(prediction.frames[i].offset_ns!=int64_t(i*20000000))throw std::runtime_error("RTC Planner requires 50 Hz chunk offsets");
    if(i<expected_.size()){
      const auto& a=prediction.frames[i];const auto& b=expected_[i];
      if(a.q!=b.q||a.position!=b.position||a.orientation!=b.orientation)throw std::runtime_error("RTC Planner changed its committed prefix");
    }
  }
  const size_t first=expected_.empty()?0:5;
  // Bound only new frames, before both playback and the next immutable prefix
  // retain them. Clipping only at publication would feed an unpublished pose back.
  size_t clipped=0;float max_clip=0;
  for(size_t i=first;i<10;++i)for(size_t j=0;j<limits.size();++j){
    auto& q=prediction.frames[i].q[j];
    const float bounded=std::clamp(q,float(limits[j][0]),float(limits[j][1]));
    if(q!=bounded){++clipped;max_clip=std::max(max_clip,std::abs(q-bounded));q=bounded;}
  }
  for(size_t i=first;i<10;++i)queue_.push_back(prediction.frames[i]);
  tail_.assign(prediction.frames.begin()+5,prediction.frames.end());
  clipped_joint_values_+=clipped;max_joint_clip_rad_=std::max(max_joint_clip_rad_,max_clip);
  if(!active_)arming_=true;
  expected_.clear();pending_=false;
}
std::optional<Pose> RtcPlannerPlayback::sample() const {
  if(queue_.empty())return {};
  return queue_.front();
}
void RtcPlannerPlayback::committed(const Pose& published,bool transitioning){
  if(queue_.empty())return;
  if(arming_){
    if(transitioning)return;
    // The common entry transition finishes at the first forecast pose. The
    // subsequent immutable prefix includes that exact final published value.
    if(queue_.size()==5)tail_.front()=published;
    arming_=false;active_=true;
  }
  queue_.pop_front();
}
}
