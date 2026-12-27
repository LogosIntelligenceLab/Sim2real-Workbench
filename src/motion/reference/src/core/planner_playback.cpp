#include "reference/planner_playback.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace reference {
namespace {
Pose at(const planner::Prediction& motion,uint64_t time){
  const auto offset=time>motion.observation_ns?time-motion.observation_ns:0;
  const auto& frames=motion.frames;
  auto next=std::upper_bound(frames.begin(),frames.end(),offset,[](uint64_t t,const Pose& p){return t<uint64_t(p.offset_ns);});
  if(next==frames.begin())return frames.front();
  if(next==frames.end())return frames.back();
  const auto& a=*(next-1);const auto& b=*next;
  return interpolate(a,b,double(offset-a.offset_ns)/(b.offset_ns-a.offset_ns));
}
}
void PlannerPlayback::clear(){motion_={};last_request_=last_tick_=0;pending_=heading_ready_=false;}
uint64_t PlannerPlayback::remaining_ns(uint64_t now) const {
  if(motion_.frames.empty())return 0;
  const auto end=motion_.observation_ns+motion_.frames.back().offset_ns;
  return end>now?end-now:0;
}
std::optional<Pose> PlannerPlayback::sample(uint64_t now) const {
  if(motion_.frames.empty()||now<motion_.observation_ns)return std::nullopt;
  if(!remaining_ns(now)&&std::hypot(last_command_[0],last_command_[1])>.01f)return std::nullopt;
  return at(motion_,now);
}
std::optional<PlannerPlayback::Request> PlannerPlayback::prepare(const History& history,planner::Input input,size_t count,double hz){
  if(!count||!std::isfinite(hz)||hz<1||hz>1e9)throw std::invalid_argument("Invalid Planner trajectory sampling");
  const auto now=input.now_ns;if(!history.last())return std::nullopt;
  if(!heading_ready_){heading_=planner::yaw(history.last()->frame.orientation);heading_ready_=true;}
  if(last_tick_&&now>=last_tick_)heading_+=input.command[2]*std::min(.1,double(now-last_tick_)/1e9);
  last_tick_=now;
  const bool moving=std::hypot(input.command[0],input.command[1])>.01f;
  bool changed=std::abs(std::remainder(heading_-last_facing_,2*M_PI))>.025;
  for(size_t i=0;i<3;++i)changed=changed||std::abs(input.command[i]-last_command_[i])>.005f;
  if(pending_||(last_request_&&(now-last_request_<100000000||
      (!changed&&!(moving&&(now-last_request_>=1000000000||remaining_ns(now)<500000000))))))return std::nullopt;
  std::vector<Record> context;
  if(!motion_.frames.empty()){
    const auto start=now+40000000;
    for(size_t n=0;n<count;++n){const auto t=start+std::llround(n*1e9/hz);context.push_back({at(motion_,t),{},t,false});}
  }else context=history.window(count,std::llround(1e9/hz));
  if(context.empty())return std::nullopt;
  // Preserve the origin of the overlapping context for both past and future requests.
  context_count_=count;
  input.now_ns=context.front().time_ns;input.facing_yaw=heading_;
  pending_=true;last_request_=now;last_command_=input.command;last_facing_=heading_;
  return Request{input,std::move(context)};
}
void PlannerPlayback::accept(planner::Prediction next,uint64_t now){
  pending_=false;
  if(next.frames.size()<context_count_||next.frames.front().offset_ns!=0)throw std::runtime_error("Invalid Planner trajectory");
  int64_t previous=-1;
  for(auto& frame:next.frames){
    validate(frame);frame.orientation=planner::normalize(frame.orientation);
    if(frame.offset_ns<=previous)throw std::runtime_error("Non-monotonic Planner trajectory");
    previous=frame.offset_ns;
  }
  if(uint64_t(next.frames.back().offset_ns)>UINT64_MAX-next.observation_ns)
    throw std::runtime_error("Planner trajectory timestamp overflow");
  const auto end=next.observation_ns+next.frames.back().offset_ns;
  if(end<=now)throw std::runtime_error("Planner result arrived after its trajectory ended");
  if(motion_.frames.empty()){motion_=std::move(next);return;}
  // Resample and cross-fade the two time-aligned trajectories at publication rate.
  const auto blend_start=std::max(now,next.observation_ns);
  planner::Prediction merged{now,{}};
  for(uint64_t t=now;t<=end;t+=20000000){
    const double weight=t>blend_start?std::min(1.,double(t-blend_start)/160000000):0.;
    auto frame=interpolate(at(motion_,t),at(next,t),weight);
    frame.offset_ns=t-now;merged.frames.push_back(frame);
  }
  motion_=std::move(merged);
}
}
