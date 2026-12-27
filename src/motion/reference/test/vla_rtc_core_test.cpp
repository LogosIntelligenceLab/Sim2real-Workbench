#include "reference/vla_rtc.hpp"
#include "reference/prompt_schedule.hpp"
#include <cassert>
#include <cmath>

using namespace reference;
static std::vector<VlaFrame> prediction(float base=1) {
 std::vector<VlaFrame> frames(12);
 for(size_t i=0;i<frames.size();++i){
  frames[i].body.position={float(i)*.01f,.2f,.81f};frames[i].body.orientation={1,0,0,0};
  frames[i].body.q[0]=base+float(i);for(auto& hand:frames[i].hands)hand.assign(6,.3f);
 }
 return frames;
}
int main(int argc, char** argv) {
 const uint64_t tick=1000000000;
 PromptSchedule frames_clock(PromptSchedule::Clock::frames,{"A","B","C"});
 assert(frames_clock.select(tick,0,45)==0);
 for(size_t i=0;i<15;++i)frames_clock.committed(tick+i*20000000,50);
 assert(frames_clock.select(tick+9000000000,15,30)==0); // F31-60, A wins 20-10.
 for(size_t i=15;i<20;++i)frames_clock.committed(tick+i*20000000,50);
 assert(frames_clock.select(tick+400000000,15,30)==1); // F36-65, tie goes to B.
 assert(frames_clock.select(tick+9000000000,15,30)==1); // Wall time alone cannot advance.
 frames_clock.stop();assert(!frames_clock.select(tick+9000000000,15,30));

 PromptSchedule wall_clock(PromptSchedule::Clock::wall,{"A","B","C"});
 assert(wall_clock.select(tick,0,45)==0);
 wall_clock.committed(tick,50);
 assert(wall_clock.select(tick+999999999,15,30)==0);
 assert(wall_clock.select(tick+1000000000,15,30)==1);
 assert(wall_clock.select(tick+2000000000,0,30)==2);
 assert(!wall_clock.select(tick+3000000000,0,30));

 assert(argc == 2);
 const auto& body = robot::description::assembly_layout("g1","revo2");
 const auto io = read_vla_layout(YAML::LoadFile(argv[1]), body, &robot::description::hand_layout(body), "robot");
 assert(io.state_dim == 88 && io.action_dim == 48);
 VlaLimits limits(io.joints.size());for(auto& limit:limits)limit={-10,10};
 Pose anchor;anchor.position={2,-3,1.7};anchor.orientation={float(std::cos(.6)),0,0,float(std::sin(.6))};
 auto frame=prediction()[4];frame.body.orientation=reference::normalize({.9f,.1f,-.2f,.3f});
 frame.hands[0]={.1,.2,.3,.4,.5,.6};frame.hands[1]={.2,.3,.4,.5,.6,.7};
 auto malformed=frame;malformed.hands[0].resize(7);
 bool rejected=false;
 try{encode_vla_action(malformed,anchor,io);}catch(const std::invalid_argument&){rejected=true;}
 assert(rejected);
 const auto row=encode_vla_action(frame,anchor,io);
 const auto restored=decode_vla_action(row,anchor,limits,io);
 for(size_t i=0;i<3;++i)assert(std::abs(restored.body.position[i]-frame.body.position[i])<1e-6);
 for(size_t i=0;i<4;++i)assert(std::abs(restored.body.orientation[i]-frame.body.orientation[i])<1e-6);
 assert(restored.body.q==frame.body.q&&restored.hands==frame.hands&&row[31]==.81f);
 auto other=anchor;other.position={-4,5,.3};other.orientation={float(std::cos(-.4)),0,0,float(std::sin(-.4))};
 const auto rebased=encode_vla_action(frame,other,io);
 assert(std::abs(rebased[29]-row[29])>1&&rebased[31]==row[31]);
 const auto again=decode_vla_action(rebased,other,limits,io);
 for(size_t i=0;i<3;++i)assert(std::abs(again.body.position[i]-frame.body.position[i])<1e-6);

 const uint64_t t=1000000000ULL;
 // VLA 30 Hz: execute 15 targets before refilling, retaining 6 future targets.
 VlaRtcPlayback vla;vla.configure(6,15);VlaContract vc{29,14,30};
 auto frames=prediction();frames.resize(29,frames.back());
 auto vr=vla.prepare(t);vla.submitted(vr);const auto accepted=t+1000000000ULL;
 vla.accept(frames,vc,vr.first_step,0,accepted);
 for(size_t i=0;i<15;++i){
  const auto now=accepted+uint64_t(i)*1000000000ULL/30+10;
  assert(vla.sample(now));vla.committed(now);
  assert(vla.should_request(now)==(i==14));
 }
 auto refill=vla.prepare(accepted+14*1000000000ULL/30+10);
 assert(refill.prefix.size()==6);vla.submitted(refill);
 vla.accept(frames,vc,refill.first_step,6,accepted+14*1000000000ULL/30+100000000);
 assert(vla.late()==0);
 vla.clear();vr=vla.prepare(t);vla.submitted(vr);vla.accept(frames,vc,1,0,t);
 for(size_t i=0;i<15;++i){auto now=t+uint64_t(i)*1000000000ULL/30+10;vla.sample(now);vla.committed(now);}
 refill=vla.prepare(t+14*1000000000ULL/30+10);vla.submitted(refill);
 vla.accept(frames,vc,refill.first_step,6,t+14*1000000000ULL/30+400000000);
 assert(vla.late()==1&&!vla.active());

 // Horizon comes from the server: accept 30/40 committed targets for GR00T,
 // reject 41, and retain rejection of 30 targets for a 29-frame server.
 for(const auto& settings:std::vector<std::array<size_t,3>>{{40,20,1},{40,30,1},{40,31,0},{29,20,0}}){
  VlaRtcPlayback q;q.configure(10,settings[1]);
  auto request=q.prepare(t);q.submitted(request);
  auto actions=prediction();actions.resize(settings[0],actions.back());
  bool accepted=true;
  try{q.accept(actions,VlaContract{settings[0],14,30},request.first_step,0,t);}
  catch(const std::invalid_argument&){accepted=false;}
  assert(accepted==bool(settings[2]));
  if(accepted)assert(q.queued()==10+settings[1]);
 }
}
