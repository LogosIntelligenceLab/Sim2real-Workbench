#include "robot_unitree/g1/robot_io.hpp"
#include "robot_unitree/transport/hg_crc.hpp"

#include <dds/dds.hpp>
#include <unitree/idl/hg/LowState_.hpp>

#include <atomic>
#include <cassert>
#include <chrono>
#include <iostream>
#include <string>
#include <thread>

int main(){
  constexpr int domain=179;
  bool timed_out=false;
  try{
    robot_unitree::g1::G1RobotIO missing("lo",domain);
  }catch(const std::runtime_error& error){
    timed_out=std::string(error.what())=="G1 lowstate did not arrive during startup";
  }
  assert(timed_out);

  using LowState=unitree_hg::msg::dds_::LowState_;
  dds::domain::DomainParticipant participant(domain);
  dds::topic::Topic<LowState> topic(participant,"rt/lowstate");
  dds::pub::Publisher publisher(participant);
  dds::pub::DataWriter<LowState> writer(publisher,topic);
  std::atomic<bool> stopped{false},publishing{true};
  std::thread stream([&]{
    LowState state;
    state.imu_state().quaternion({1,0,0,0});
    state.motor_state()[0].q(.25f);
    while(!stopped){
      if(publishing){
        state.tick(state.tick()+1);
        state.crc(robot_unitree::hg::state_crc(state));
        writer.write(state);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });
  for(int iteration=0;iteration<100;++iteration){
    robot_unitree::g1::G1RobotIO io("lo",domain);
    auto state=io.read_state();
    assert(state&&state->source_tick_valid&&state->tick>0);
    assert(state->root_quat_wxyz[0]==1&&state->joint_pos[0]==.25f);
    if(iteration==0){
      publishing=false;
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      assert(!io.read_state());
      publishing=true;
      const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
      do{
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        state=io.read_state();
      }while(!state&&std::chrono::steady_clock::now()<deadline);
      assert(state);
    }
  }
  stopped=true;
  stream.join();
  std::cout<<"G1 missing-input cleanup, stale state and 100 active subscription lifecycles passed\n";
}
