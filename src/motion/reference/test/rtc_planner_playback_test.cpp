#include "reference/rtc_planner_playback.hpp"
#include <cassert>
#include <iostream>
#include <limits>

using namespace reference;
Pose frame(int index){Pose p;p.position={index*.01f,0,.72f};p.q[0]=index*.001f;return p;}
planner::Prediction forecast(const std::vector<Record>& prefix,int next){
  planner::Prediction p;
  for(size_t i=0;i<10;++i){p.frames.push_back(i<prefix.size()?prefix[i].frame:frame(next++));p.frames.back().offset_ns=i*20000000;}
  return p;
}
int main(){
  History history;RtcPlannerPlayback playback;
  RtcPlannerPlayback::JointLimits limits(frame(0).q.size());for(auto& range:limits)range={-1,1};
  limits[5]=limits[11]={-.2618,.2618};
  auto request=playback.prepare(history,{{.3f,0,0},1000000000,true});
  assert(request&&request->prefix.empty()&&playback.pending());
  assert(!playback.prepare(history,{}));
  playback.accept(forecast({},0),limits);assert(playback.arming()&&playback.queued()==10);
  playback.committed(frame(-1),true);assert(playback.sample()->position==frame(0).position);
  assert(!playback.prepare(history,{}));
  for(int i=0;i<5;++i){assert(playback.sample()->q==frame(i).q);playback.committed(*playback.sample(),false);}
  assert(playback.queued()==5&&!playback.arming());
  request=playback.prepare(history,{{0,.2f,0},1100000000,true});assert(request&&request->prefix.size()==5);
  for(int i=0;i<5;++i)assert(request->prefix[i].frame.q==frame(5+i).q);
  auto bad=forecast(request->prefix,10);bad.frames[2].q[0]+=.1f;
  try{playback.accept(bad,limits);assert(false);}catch(const std::runtime_error&){}
  playback.failed();request=playback.prepare(history,{});assert(request);
  playback.accept(forecast(request->prefix,10),limits);
  for(int i=5;i<15;++i){assert(playback.sample()->q==frame(i).q);playback.committed(*playback.sample(),false);}
  assert(!playback.sample()); // Underflow is a hold, never an invented forecast.
  playback.clear();
  for(int i=0;i<7;++i)history.commit(frame(i),1000000000+i*20000000,{},true);
  request=playback.prepare(history,{});assert(request&&request->prefix.size()==5);
  assert(request->prefix.front().frame.q==frame(2).q);
  playback.accept(forecast(request->prefix,7),limits);assert(playback.queued()==5);
  assert(playback.sample()->q==frame(7).q); // Past prefix is never replayed.
  Pose published=*playback.sample();published.orientation[0]=.99999994f;
  playback.committed(published,false);
  request=playback.prepare(history,{});assert(request&&request->prefix.front().frame.orientation==published.orientation);
  playback.clear();assert(!playback.sample()&&!playback.pending());
  assert(playback.clipped_joint_values()==0&&playback.max_joint_clip_rad()==0);
  History empty;
  request=playback.prepare(empty,{});assert(request&&request->prefix.empty());
  auto raw=forecast({},0);raw.frames[0].q[5]=raw.frames[9].q[5]=-.27521223f;raw.frames[6].q[11]=.3f;
  playback.accept(raw,limits);
  assert(raw.frames[9].q[5]==-.27521223f); // Raw model output remains available for parity.
  assert(playback.clipped_joint_values()==3&&playback.max_joint_clip_rad()>.038f);
  const float lower=float(limits[5][0]),upper=float(limits[11][1]);
  assert(playback.sample()->q[5]==lower);
  assert(playback.sample()->position==raw.frames[0].position&&playback.sample()->orientation==raw.frames[0].orientation);
  for(int i=0;i<5;++i)playback.committed(*playback.sample(),false);
  request=playback.prepare(empty,{});assert(request&&request->prefix[4].frame.q[5]==lower);
  assert(request->prefix[1].frame.q[11]==upper);
  auto continuation=forecast(request->prefix,10);
  continuation.frames[7].q[11]=-.4f;
  playback.accept(continuation,limits);
  assert(playback.clipped_joint_values()==4);
  for(int i=5;i<15;++i){
    const auto p=*playback.sample();
    assert(p.q[5]>=lower&&p.q[5]<=upper&&p.q[11]>=lower&&p.q[11]<=upper);
    if(i==9)assert(p.q[5]==request->prefix[4].frame.q[5]);
    if(i==12)assert(p.q[11]==lower);
    playback.committed(p,false);
  }
  request=playback.prepare(empty,{});assert(request&&request->prefix[2].frame.q[11]==lower);
  auto invalid=forecast(request->prefix,15);invalid.frames[5].q[5]=-.4f;
  invalid.frames[9].q[0]=std::numeric_limits<float>::quiet_NaN();
  try{playback.accept(invalid,limits);assert(false);}catch(const std::invalid_argument&){}
  assert(playback.queued()==0&&playback.clipped_joint_values()==4);
  playback.failed();request=playback.prepare(empty,{});assert(request);
  invalid=forecast(request->prefix,15);invalid.frames[0].q[5]=-.4f;
  try{playback.accept(invalid,limits);assert(false);}catch(const std::runtime_error&){}
  playback.clear();assert(playback.clipped_joint_values()==0&&playback.max_joint_clip_rad()==0);
  std::cout<<"RTC bootstrap, bounded forecasts, immutable feedback, invalid-frame rejection and recovery passed\n";
}
