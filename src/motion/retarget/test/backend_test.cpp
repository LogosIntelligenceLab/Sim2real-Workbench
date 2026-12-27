#include "retarget/height.hpp"
#include "retarget/retargeter.hpp"
#include <cassert>
#include <iostream>
class Counting:public retarget::Retargeter {
public:
  int frames=0,resets=0,seeds=0;
  double root_w=1;
  void seed(const std::vector<double>&) override {++seeds;}
  nlohmann::json metadata() const override {return {{"backend","test"}};}
private:
  void calibrate_height(double) override {}
  retarget::Output compute(const retarget::InputFrame &f) override {
    ++frames;resets+=f.reset;retarget::Output o;o.qpos.resize(36);o.qpos[3]=root_w;o.joint_pos.resize(29);return o;
  }
};
int main() {
  using retarget::HeightMode;
  assert(retarget::height_mode("ik") == HeightMode::optional);
  assert(retarget::height_mode("gmr") == HeightMode::optional);
  for (const auto& id : retarget::available_retargeters())
    if (id == "umr") assert(retarget::height_mode(id) == HeightMode::none);
  retarget::require_height(HeightMode::none, 0);
  retarget::require_height(HeightMode::optional, 0);
  retarget::require_height(HeightMode::required, 1.7);
  bool height_rejected = false;
  try { retarget::require_height(HeightMode::required, 0); }
  catch (const std::invalid_argument&) { height_rejected = true; }
  assert(height_rejected);
  Counting backend;retarget::InputFrame f;f.stream_id="a";f.sample_time_ns=1000000000;f.body_time_ns=10;
  backend.solve(f);assert(backend.frames==1 && backend.resets==1);
  f.sample_time_ns+=20000000;backend.solve(f);assert(backend.frames==1);
  f.paused=true;f.body_time_ns=20;backend.solve(f);assert(backend.frames==1);
  f.paused=false;backend.solve(f);assert(backend.frames==2);
  f.reset=true;backend.solve(f);assert(backend.frames==3 && backend.resets==2);
  f.reset=false;f.stream_id="b";backend.solve(f);assert(backend.frames==4 && backend.resets==3);
  f.sample_time_ns+=200000000;f.body_time_ns=30;backend.solve(f);assert(backend.frames==5 && backend.resets==4);
  f.body_time_ns=25;backend.solve(f);assert(backend.frames==6 && backend.resets==5);
  backend.set_qpos(std::vector<double>(36));backend.solve(f);assert(backend.frames==7);
  backend.handover(std::vector<double>(36));
  f.stream_id="new-stream";f.reset=true;backend.solve(f);
  assert(backend.seeds==2 && backend.resets==5); // Explicit takeover survives first-stream reset.
  // An intentional mode/pause gap preserves Retarget's own solver history;
  // it must not suppress source changes, explicit reset or a time rewind.
  f.reset=false;f.sample_time_ns+=1000000000;f.body_time_ns=30;
  backend.resume_stream();backend.solve(f);assert(backend.resets==5);
  f.sample_time_ns+=1000000000;f.body_time_ns=31;f.reset=true;
  backend.resume_stream();backend.solve(f);assert(backend.resets==6);
  f.reset=false;f.stream_id="another-stream";f.body_time_ns=32;
  backend.resume_stream();backend.solve(f);assert(backend.resets==7);
  f.body_time_ns=20;
  backend.resume_stream();backend.solve(f);assert(backend.resets==8);
  f.sample_time_ns+=1000000000;f.body_time_ns=33;
  backend.solve(f);assert(backend.resets==9); // Unexpected gaps still reset.
  f.reset=false;
  f.body_time_ns=40;f.body[0].position[0]=0./0.;bool rejected=false;
  try {backend.solve(f);} catch(const std::invalid_argument&) {rejected=true;}
  assert(rejected);
  f.body[0].position[0]=0.;
  backend.root_w=0.;
  rejected=false;
  try {backend.solve(f);} catch(const std::runtime_error&) {rejected=true;}
  assert(rejected);std::cout<<"backend lifecycle passed\n";
}
