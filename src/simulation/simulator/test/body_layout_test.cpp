#include "simulator/core.hpp"
#include <cassert>
#include <cmath>
int main(int argc,char** argv) {
 assert(argc==2);
 {
  const auto* name="g1";
  simulator::Core sim(std::string(argv[1])+"/g1/simulation/empty_body.xml",false,name);
  const auto& layout=robot::description::body_layout(name);
  assert(sim.body_joint_names()==layout.joints&&sim.snapshot().q.size()==layout.size());
  for(const auto& joint:sim.body_joint_names())assert(joint.rfind("head_",0)!=0);
  assert(std::size_t(sim.model()->nu)==layout.size());
  simulator::Command command;
  for(auto* v:{&command.q,&command.dq,&command.tau,&command.kp,&command.kd})v->resize(layout.size());
  command.q=sim.snapshot().q;command.kp.fill(20);command.kd.fill(2);command.q[0]+=.1f;
  sim.set_elastic_band(false,.6);sim.set_command(command,1000);sim.step(1001);
  for(float value:sim.snapshot().q)assert(std::isfinite(value));
  assert(std::abs(sim.snapshot().torque[0])>0);
  bool rejected=false;command.q.resize(layout.size()-1);
  try{sim.set_command(command,1002);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
 }
 const auto& assembly=robot::description::assembly_layout("g1","revo2");
 simulator::Core sim(std::string(argv[1])+"/g1/simulation/empty.xml",assembly);
 assert(sim.model()->nu==41 && sim.snapshot().q.size()==29);
 for(size_t side=0;side<2;++side) {
  assert(sim.hand_joint_names(side).size()==6);
  sim.set_hand_command(side,simulator::HandArray(6,.70f),1000);
 }
 for(int frame=1;frame<=40;++frame)sim.step(1000+frame*5000000ULL);
 for(size_t side=0;side<2;++side) {
  const auto fingers=sim.hand_position(side);
  for(float angle:fingers)assert(std::isfinite(angle));
  assert(fingers[2]>.25f);
 }
 for(float angle:sim.snapshot().q)assert(std::isfinite(angle));
}
