#include "reference/history.hpp"
#include "reference/session.hpp"
#include "reference/heading_alignment.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
int main(){
 reference::History history(12);
 reference::Pose p;p.position={1,2,.8};
 for(int i=0;i<15;++i){p.position[0]=1+.02*i;p.q[0]=float(i);history.commit(p,1000000000+i*20000000,{},true);}
 assert(history.size()==12&&history.sequence()==15);
 const auto window=history.window(9,20000000);assert(window.size()==9);
 assert(std::abs(window.back().command[0]-1)<1e-4);
 assert(window.back().command_is_realized);
 assert(history.window(9,19000000).front().command_is_realized);
 assert(history.window(12,40000000).empty());
 // FM tokens must retain actual consecutive publications despite tick jitter.
 reference::History discrete(8);
 for(int i=0;i<6;++i){auto sample=p;sample.q[0]=float(i*i);discrete.commit(sample,1000000000+i*20000000+(i%2)*1000000,{},false);}
 const auto latest=discrete.latest(6);assert(latest.size()==6);
 for(int i=0;i<6;++i){assert(latest[i].frame.q[0]==float(i*i));assert(latest[i].time_ns==uint64_t(1000000000+i*20000000+(i%2)*1000000));}
 assert(discrete.latest(7).empty()&&discrete.latest(0).empty());
 assert(discrete.window(5,20000000)[1].frame.q[0]!=latest[2].frame.q[0]);
 bool rejected=false;try{history.commit(p,1,{},false);}catch(...){rejected=true;}assert(rejected);
 auto half=reference::interpolate(window[0].frame,window[1].frame,.5);assert(std::abs(half.q[0]-(window[0].frame.q[0]+.5))<1e-5);
 reference::Session session("retarget",.5);session.committed(p);
 assert(session.request("planner",100));const auto epoch=session.epoch();
 auto target=p;target.position[0]+=10;target.q[0]+=1;
 auto first=session.accept("planner",epoch,target,1000000000);
 assert(first.position==p.position&&first.q==p.q);
 assert(session.transition_weight(1000000000)==0.);
 assert(std::abs(session.transition_weight(1250000000)-.5)<1e-9);
 assert(session.transition_weight(1500000000)==1.);
 auto end=session.accept("planner",epoch,target,1500000000);assert(end.position==target.position);
 // Repeated upper-body changes must leave the original body trajectory intact,
 // even while waiting for the first Hybrid observation.
 using Session=reference::Session;
 Session rapid("retarget",.5),control("retarget",.5);
 for(auto* s:{&rapid,&control}){
  s->committed(p,980000000);
  s->request("planner",1000000000);
 }
 for(int i=0;i<=26;++i){
  const uint64_t now=1000000000ULL+i*20000000ULL;
  if(i==4)rapid.request("retarget+planner",now);
  if(i==12)rapid.request("planner",now);
  auto moving=target;moving.position[0]+=.005f*i;
  const auto expected=control.accept("planner",control.epoch(),moving,now);
  const auto actual=i>=4&&i<6 ? rapid.blend_body(moving,now) :
    rapid.accept(rapid.requested(),rapid.epoch(),moving,now,i<4?Session::Blend::full:Session::Blend::upper_only);
  assert(expected.position==actual.position&&expected.q==actual.q);
  if(i==6||i==12)assert(rapid.transition_weight(now)==0.);
  if(i==25)assert(rapid.transitioning(now)&&actual.q==moving.q);
  rapid.committed(actual,now);control.committed(expected,now);
 }
 session.request("retarget",1600000000);rejected=false;
 try{session.accept("planner",epoch,target,1700000000);}catch(...){rejected=true;}assert(rejected);
 // A same-mode reset/resume must blend root height/tilt, rather than baking
 // those differences into a permanent world transform.
 reference::Session resumed("retarget",.5);resumed.committed(p);
 resumed.invalidate();
 first=resumed.accept("retarget",resumed.epoch(),target,2000000000);
 assert(first.position==p.position&&first.q==p.q);
 end=resumed.accept("retarget",resumed.epoch(),target,2500000000);
 assert(end.position==target.position&&end.q==target.q);
 // Handover placement must preserve the solver's floor, gravity and joints,
 // even when the previous producer has a different height and roll/pitch.
 reference::HeadingAlignment placement;
 reference::Pose natural;natural.position={2,-1,.8};natural.q[0]=.3;
 const Eigen::Quaterniond tilt=Eigen::AngleAxisd(.4,Eigen::Vector3d::UnitZ())*
     Eigen::AngleAxisd(.25,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(-.15,Eigen::Vector3d::UnitX());
 natural.orientation={float(tilt.w()),float(tilt.x()),float(tilt.y()),float(tilt.z())};
 auto previous=natural;previous.position={10,20,1.2};previous.orientation={float(std::cos(.7)),0,0,float(std::sin(.7))};
 placement.anchor(natural,previous);
 auto placed=placement.apply(natural);
 assert(std::abs(placed.position[0]-10)<1e-5&&std::abs(placed.position[1]-20)<1e-5);
 assert(placed.position[2]==natural.position[2]&&placed.q==natural.q);
 const Eigen::Quaterniond rotated(placed.orientation[0],placed.orientation[1],placed.orientation[2],placed.orientation[3]);
 assert((rotated.conjugate()*Eigen::Vector3d::UnitZ()-tilt.conjugate()*Eigen::Vector3d::UnitZ()).norm()<1e-6);
 natural.position[0]+=.5;
 assert(placement.apply(natural).position[2]==natural.position[2]);
 std::cout<<"Committed history, resampling, takeover and stale epoch checks passed\n";
}
