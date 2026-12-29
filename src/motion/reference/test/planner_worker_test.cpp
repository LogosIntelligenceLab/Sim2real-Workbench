#include "reference/planner_worker.hpp"
#include <cassert>
#include <chrono>
#include <future>
#include <iostream>

using Clock=std::chrono::steady_clock;
uint64_t mono(){return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}
class Delayed final:public planner::Planner {
 public:
  void reset() override {}
  std::optional<planner::Prediction> step(const planner::Input& in) override {
    if(in.advance)std::this_thread::sleep_for(std::chrono::milliseconds(35));
    planner::ReferenceFrame p;p.position[0]=.01f;
    return planner::Prediction{in.now_ns,{p}};
  }
};
class Recovering final:public planner::Planner {
 public:
  int calls=0;
  void reset() override {}
  std::optional<planner::Prediction> step(const planner::Input& in) override {
    if(in.advance){
      if(++calls==1)throw std::runtime_error("temporary inference failure");
      if(calls==2)return std::nullopt;
      if(calls==3)return planner::Prediction{in.now_ns-100000000, {planner::ReferenceFrame{}}};
    }
    return planner::Prediction{in.now_ns,{planner::ReferenceFrame{}}};
  }
};
class EpochPlanner final:public planner::Planner {
  int calls_=0;
  bool rtc_;
 public:
  explicit EpochPlanner(bool rtc=true):rtc_(rtc){}
  bool fixed_prefix() const override{return rtc_;}
  bool discrete_history() const override{return !rtc_;}
  void reset() override{calls_=0;}
  std::optional<planner::Prediction> step(const planner::Input& in) override{
    planner::ReferenceFrame frame;frame.position[0]=++calls_;
    return planner::Prediction{in.now_ns,{frame}};
  }
};
template<class Predicate> void wait_for(Predicate ready){
 const auto until=Clock::now()+std::chrono::seconds(2);
 while(!ready()&&Clock::now()<until)std::this_thread::sleep_for(std::chrono::milliseconds(1));
 assert(ready());
}
int main(){
 // A loader returning after timeout must release its captures without
 // entering the session or touching a destroyed PlannerWorker.
 std::promise<void> unblock;
 auto lifetime=std::make_shared<int>(0);
 std::weak_ptr<int> released=lifetime;
 {
   reference::PlannerWorker blocked([gate=unblock.get_future().share(),lifetime] {
     gate.wait();
     return std::make_unique<Delayed>();
   },16);
   lifetime.reset();
   assert(!blocked.wait_until(Clock::now()+std::chrono::milliseconds(20)));
 }
 assert(!released.expired());
 unblock.set_value();
 wait_for([&]{return released.expired();});
 // Loading waits in the worker, never in the publisher's constructor.
 std::promise<void> release;auto gate=release.get_future().share();
 reference::PlannerWorker worker([gate]{gate.wait();return std::make_unique<Delayed>();},16);
 assert(!worker.ready());release.set_value();wait_for([&]{return worker.ready();});
 uint64_t sequence=1,revision=0;int accepted=0;
 auto start=Clock::now();
 worker.submit({{{},mono(),true},{},9,sequence,revision});
 for(int tick=1;tick<=80;++tick){
  std::this_thread::sleep_until(start+std::chrono::milliseconds(20*tick));
  if(auto result=worker.take())if(result->matches(9,revision,mono())){
   ++accepted;++revision;
  }
  ++sequence;worker.submit({{{},mono(),true},{},9,sequence,revision});
 }
 assert(accepted>10); // 35 ms inference must make progress at 50 Hz publication.
 wait_for([&]{return !worker.pending();});
 reference::PlannerResult result;result.epoch=9;result.pose_revision=revision;
 result.prediction.observation_ns=1000000000;
 assert(result.matches(9,revision,1040000000));
 assert(!result.matches(10,revision,1040000000));
 assert(!result.matches(9,revision+1,1040000000));
 assert(!result.matches(9,revision,1100000000));
 reference::PlannerWorker broken([]()->std::unique_ptr<planner::Planner>{throw std::runtime_error("missing model");},16);
 wait_for([&]{return !broken.error().empty();});assert(!broken.ready());
 reference::PlannerWorker recovering([]{return std::make_unique<Recovering>();},16);
 wait_for([&]{return recovering.ready();});
 // A hold does not advance private history. Retry that exact revision after
 // an exception, no prediction, and an expired result, without overwriting it.
 auto retry=[&]{return recovering.submit_if_idle({{{},mono(),true},{},9,1,1});};
 assert(retry());
 assert(!retry());
 wait_for([&]{return !recovering.error().empty();});
 assert(!retry());
 auto failure=recovering.take();assert(failure&&failure->epoch==9&&failure->error=="temporary inference failure");
 assert(retry());
 wait_for([&]{return !recovering.pending();});
 assert(!recovering.take());
 assert(retry());
 wait_for([&]{return !recovering.pending();});
 auto late=recovering.take();assert(late&&!late->matches(9,1,mono()));
 assert(retry());
 wait_for([&]{return !recovering.pending();});
 auto valid=recovering.take();assert(valid&&valid->matches(9,1,mono())&&recovering.error().empty());
 assert(!recovering.pending());
 reference::PlannerWorker rtc([]{return std::make_unique<EpochPlanner>();},16);
 wait_for([&]{return rtc.ready();});assert(rtc.fixed_prefix());
 auto request=[&](uint64_t epoch){
   rtc.submit({{{},mono(),true},{},epoch,1,0});
   std::optional<reference::PlannerResult> reply;
   wait_for([&]{if(!reply)reply=rtc.take();return reply.has_value();});
   assert(reply->epoch==epoch&&reply->error.empty());return reply->prediction.frames.front().position[0];
 };
 assert(request(9)==1);assert(request(9)==2);assert(request(10)==1);
 reference::PlannerWorker discrete([]{return std::make_unique<EpochPlanner>(false);},16);
 wait_for([&]{return discrete.ready();});assert(discrete.discrete_history()&&!discrete.fixed_prefix());
 int call=0;for(const auto epoch:{9,9,10}){
   discrete.submit({{{},mono(),true},{},uint64_t(epoch),1,0});
   std::optional<reference::PlannerResult> reply;
   wait_for([&]{if(!reply)reply=discrete.take();return reply.has_value();});
   assert(reply->prediction.frames.front().position[0]==(call++==1?2:1));
 }
 std::cout<<"Background loading, slow inference progress and stale-result rejection passed; accepted="<<accepted<<'\n';
}
