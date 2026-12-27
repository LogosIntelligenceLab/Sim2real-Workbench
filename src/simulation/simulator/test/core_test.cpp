#include "simulator/core.hpp"
#include <cassert>
#include <cmath>
#include <stdexcept>
int main() {
  simulator::Core sim(SIM_TEST_MODEL);
  assert(sim.model()->nu==41);
  assert(sim.snapshot().sim_time==0);
  const int torso=mj_name2id(sim.model(),mjOBJ_BODY,"torso_link");
  assert(torso>=0 && sim.elastic_band_enabled() && sim.elastic_band_length()==0.6);
  const double* torso_pos=sim.data()->xpos+3*torso;
  const double delta[3]={-torso_pos[0],-torso_pos[1],3.-torso_pos[2]};
  const double distance=std::sqrt(delta[0]*delta[0]+delta[1]*delta[1]+delta[2]*delta[2]);
  const double* velocity=sim.data()->cvel+6*torso+3;
  const double along=(velocity[0]*delta[0]+velocity[1]*delta[1]+velocity[2]*delta[2])/distance;
  const double expected=(200.*(distance-.6)-100.*along)*delta[2]/distance;
  sim.step(0);
  assert(std::abs(sim.data()->xfrc_applied[6*torso+2]-expected)<1e-8);
  sim.set_elastic_band(false,.6);
  sim.step(5'000'000);
  assert(sim.data()->xfrc_applied[6*torso+2]==0);
  sim.set_elastic_band(true,.6);
  for(int i=2;i<100;++i) sim.step(static_cast<uint64_t>(i)*5'000'000);
  assert(std::abs(sim.snapshot().sim_time-0.5)<1e-9);
  simulator::Command command;
  command.q.fill(0.1f);command.kp.fill(20.0f);command.kd.fill(1.0f);
  sim.set_command(command,500'000'000);
  sim.step(500'000'000);
  bool active=false;for(int i=0;i<sim.model()->nu;++i)active |= std::abs(sim.data()->ctrl[i])>1e-4;
  assert(active);
  sim.step(1'100'000'000);
  for(const auto& name:sim.body_joint_names()) {
    int id=mj_name2id(sim.model(),mjOBJ_ACTUATOR,name.c_str());assert(sim.data()->ctrl[id]==0);
  }
  const auto before_hand=sim.hand_position(0);
  simulator::HandArray target{.8f,1.f,.8f,.8f,.8f,.8f};
  sim.set_hand_command(0,target,1'100'000'000);
  for(int i=0;i<50;++i)sim.step(1'100'000'000+static_cast<uint64_t>(i)*5'000'000);
  assert(sim.hand_position(0)[2]>before_hand[2]+0.1f);
  sim.step(1'500'000'000);
  const auto held=sim.hand_position(0);
  const int actuator=mj_name2id(sim.model(),mjOBJ_ACTUATOR,"left_index_proximal_joint");
  assert(std::abs(sim.data()->ctrl[actuator]-held[2])<0.001f);
  sim.reset();assert(sim.snapshot().sim_time==0);assert(sim.reset_count()==1);
  assert(std::abs(sim.hand_position(0)[2]-.070686f)<0.001f);
  simulator::Core supported(SIM_TEST_MODEL),unsupported(SIM_TEST_MODEL);
  unsupported.set_elastic_band(false,.6);
  for(int i=0;i<400;++i) {
    const auto now=static_cast<uint64_t>(i)*5'000'000;
    supported.step(now);
    unsupported.step(now);
  }
  assert(supported.data()->xpos[3*torso+2] > unsupported.data()->xpos[3*torso+2]+.2);
  return 0;
}
