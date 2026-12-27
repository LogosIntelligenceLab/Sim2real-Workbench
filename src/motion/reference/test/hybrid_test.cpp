#include "reference/hybrid.hpp"
#include "reference/planner_track.hpp"
#include "reference/hybrid_fusion.hpp"
#include "reference/session.hpp"
#include "reference/rtc_planner_playback.hpp"
#include <cassert>
#include <iostream>
using namespace reference;
int main(){
 // A fresh packet may arrive after the timer starts. Held packets must never
 // extend the deadline, and entry / manual lock require a new valid sample.
 HybridInput input;
 constexpr uint64_t tick=1000000000;
 assert(!input.update(tick,0,false,false));
 assert(input.update(tick+50000,tick+20000,true,false));
 assert(input.update(tick+140000000,tick+140000000,false,false));
 assert(!input.update(tick+151000000,tick+151000000,false,false));
 assert(input.update(tick+160000000,tick+159000000,true,false));
 assert(!input.update(tick+180000000,tick+179000000,false,true));
 assert(!input.update(tick+200000000,0,false,false));
 // Raw packets resume before the interpolation buffer has recovered.
 assert(input.update(tick,tick,true,false));
 assert(input.update(tick+160000000,tick+150000000,false,false,tick+140000000));
 assert(!input.update(tick+250000000,tick+240000000,false,false,tick+230000000));
 assert(!input.update(tick+260000000,tick+260000000,false,false,tick+250000000));
 assert(input.update(tick,tick,true,false));
 assert(!input.update(tick+140000000,tick+140000000,false,false,tick-10000000));
 Pose walk,mixed;walk.position={1,2,.72f};mixed=walk;mixed.q[15]=.2f;
 KeyboardCommand keyboard;planner::Config config;constexpr uint64_t now=1000000000;
 keyboard.accept(1,1,0,0,now+250000000,now);assert(keyboard.command(now,config)[0]>0);
 keyboard.accept(2,0,0,1,now+250000000,now);auto v=keyboard.command(now,config);assert(v[0]==0&&v[1]==0&&v[2]>0);
 keyboard.accept(1,1,0,0,now+250000000,now);assert(keyboard.command(now,config)==v);
 assert(keyboard.command(now+250000000,config)==planner::Vec3{});
 keyboard.accept(3,0,0,-1,now+250000000,now);assert(keyboard.command(now,config)[2]<0);
 keyboard.clear();assert(keyboard.command(now,config)==planner::Vec3{});
 keyboard.accept(4,1,0,0,now-1,now);assert(keyboard.command(now,config)==planner::Vec3{});
 bool rejected=false;try{keyboard.accept(5,0,0,2,now+250000000,now);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
 Session session("retarget",.5);session.committed(walk,now);session.request("retarget+planner",now);
 session.accept("retarget+planner",session.epoch(),mixed,now);
 auto output=session.accept("retarget+planner",session.epoch(),mixed,now+500000000);assert(output.q==mixed.q);
 session.request("retarget",now+600000000);assert(session.requested()=="retarget");
 // Entry copies only horizontal location and heading from a deliberately
 // incompatible full-body pose. No handover or fusion output enters history.
 PlannerTrack track(32);
 Pose anchor,seed;
 anchor.position={3,-4,.42f};anchor.q.fill(.9f);
 anchor.orientation={.5f,.5f,.5f,.5f}; // roll and yaw both 90 degrees
 seed.position={1,2,.76f};seed.q[3]=.67f;
 assert(!track.switch_mode("retarget","planner"));
 const auto generation=track.generation();
 auto start=track.start(seed,&anchor,15,20000000,tick);
 assert(start.position[0]==3&&start.position[1]==-4&&start.position[2]==seed.position[2]);
 assert(std::abs(yaw(start.orientation)-1.5707963f)<1e-5);
 assert(start.orientation[1]==0&&start.orientation[2]==0);
 auto prefix=track.history().latest(15);
 assert(prefix.size()==15);
 for(size_t i=0;i<prefix.size();++i){
  assert(prefix[i].frame.q==seed.q&&prefix[i].frame.position==start.position);
  assert(prefix[i].time_ns==tick-(15-i)*20000000);
  assert(prefix[i].command==Vec3{});
 }
 start.q[15]=.8f;
 track.advance(start,tick,{.2f,0,0});
 assert(track.switch_mode("planner","retarget+planner"));
 assert(track.switch_mode("retarget+planner","planner"));
 assert(track.generation()==generation&&track.history().sequence()==16);
 assert(track.history().last()->frame.q[15]==.8f);
 assert(!track.switch_mode("planner","retarget")&&!track.initialized());
 assert(track.generation()!=generation);
 assert(!track.switch_mode("retarget","retarget+planner"));
 assert(track.start(seed,&anchor,15,20000000,tick).q==seed.q);
 HybridFusion fusion;
 fusion.pivot={0,0,-.1};
 fusion.check();
 HybridFusion::Limits limits(29,{-1.,1.});
 auto previous=walk,upper=walk;
 upper.position={9,8,7};
 std::fill(upper.q.begin(),upper.q.end(),2.f);
 double bend=0;
 // A different origin, yaw and leg motion cannot overwrite the Planner.
 upper.orientation={0,0,0,1};
 for(int tick=0;tick<100;++tick){
  auto planned=walk;planned.position[0]=.01f*tick;planned.orientation={.999f,0.f,0.f,.0447f};
  for(size_t j=0;j<12;++j)planned.q[j]=.3f*std::sin(.1f*tick+j);
  const auto* ready=(tick>=20&&tick<50)?&upper:nullptr;
  auto result=fusion.compose(planned,previous,ready,limits,bend,1.);
  const auto& mixed=result.pose;
  assert(result.bend==0&&mixed.position==planned.position&&mixed.orientation==planned.orientation);
  for(size_t j=0;j<12;++j)assert(mixed.q[j]==planned.q[j]);
  for(size_t j=12;j<29;++j){
   assert(std::abs(mixed.q[j]-previous.q[j])<=.120001f);
   if(!ready)assert(mixed.q[j]==previous.q[j]);
   if(tick>=30)assert(mixed.q[j]==1.f);
  }
  previous=mixed;
 }
 upper.orientation={float(std::cos(.25)),0,float(std::sin(.25)),0};
 auto entry=fusion.compose(walk,walk,&upper,limits,0,0);
 assert(entry.bend==0&&entry.pose.q==walk.q);
 auto first=fusion.compose(walk,walk,&upper,limits,0,1);
 assert(std::abs(first.bend-.03)<1e-6);
 assert(std::abs(first.pose.q[0]+.03)<1e-6&&first.pose.q[0]==first.pose.q[6]);
 auto held=fusion.compose(walk,first.pose,nullptr,limits,first.bend,1);
 assert(held.pose.q==first.pose.q&&held.pose.position==first.pose.position);
 limits[6][0]=-.04;
 auto limited=fusion.compose(walk,first.pose,&upper,limits,first.bend,1);
 assert(std::abs(limited.bend-.04)<1e-6);
 upper.q.resize(28);
 rejected=false;
 try{fusion.compose(walk,walk,&upper,limits,0,1);}catch(const std::invalid_argument&){rejected=true;}
 assert(rejected);
 std::cout<<"Hybrid reference layout, transitions, input freshness, hip and upper limits passed\n";
}
