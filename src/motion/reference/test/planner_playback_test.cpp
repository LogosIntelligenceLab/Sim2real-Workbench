#include "reference/planner_playback.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace reference;
planner::Prediction motion(uint64_t start,float offset){
 planner::Prediction p{start,{}};
 for(int i=0;i<40;++i){Pose frame;frame.position={offset+i/30.f,0,.8f};frame.offset_ns=std::llround(i*1e9/30.);p.frames.push_back(frame);}return p;
}
int main(){
 History history;Pose p;p.position[2]=.8;
 for(int i=0;i<20;++i)history.commit(p,1000000000+i*20000000,{},true);
 PlannerPlayback playback;const uint64_t now=history.last()->time_ns;
 auto request=playback.prepare(history,{{.3f,0,0},now,true});assert(request&&request->context.size()==4);
 assert(request->input.now_ns==now-99999999);assert(history.size()==20);
 assert(!playback.prepare(history,{{.3f,0,0},now+20000000,true}));
 // A delayed response is sampled at its original context time, not replayed from frame 0.
 playback.accept(motion(request->input.now_ns,0),now+200000000);
 assert(std::abs(playback.sample(now+200000000)->position[0]-.3)<1e-5);
 request=playback.prepare(history,{{.4f,0,0},now+220000000,true});assert(request);
 assert(request->input.now_ns==now+260000000);assert(history.size()==20);
 const auto before=playback.sample(now+400000000)->position[0];
 playback.accept(motion(request->input.now_ns,10),now+400000000);
 assert(std::abs(playback.sample(now+400000000)->position[0]-before)<1e-6);
 const auto blended=playback.sample(now+480000000)->position[0];assert(blended>4&&blended<6);
 assert(playback.sample(now+560000000)->position[0]>10);
 // An exhausted walking chunk must report holding until a valid result arrives.
 assert(!playback.sample(now+2000000000));
 // Pause, mode switch and input loss discard the candidate future, keeping History.
 playback.clear();assert(!playback.sample(now+580000000)&&!playback.pending()&&history.size()==20);
 request=playback.prepare(history,{{},now+600000000,true});assert(request);
 bool rejected=false;try{playback.accept(motion(now-2000000000,0),now);}catch(...){rejected=true;}assert(rejected);
 assert(!playback.pending());
 playback.accept(motion(now,0),now);
 assert(playback.sample(now+2000000000)); // Idle may hold its final pose indefinitely.
 // Invalid timelines and bad quaternions reject the entire result.
 auto bad=motion(now,0);bad.frames[5].orientation={0,0,0,0};
 rejected=false;try{playback.accept(bad,now);}catch(...){rejected=true;}assert(rejected);
 PlannerPlayback custom;
 auto start=custom.prepare(history,{{},now,true},8,25.);
 assert(start&&start->context.size()==8&&start->input.now_ns==now-280000000);
 auto short_chunk=motion(now,0);short_chunk.frames.resize(7);
 try{custom.accept(short_chunk,now);assert(false);}catch(const std::runtime_error&){}
 std::cout<<"Takeover context, latency trimming, timed cross-fade and invalidation passed\n";
}
