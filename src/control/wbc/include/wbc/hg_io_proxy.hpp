#pragma once
#include "wbc/core.hpp"
#include <robot_unitree/transport/hg_proxy.hpp>
namespace wbc {
class HgRobotIOProxy final: public RobotIO {
 public:
  HgRobotIOProxy(const std::string& interface,const std::string& helper,const std::string& robot,bool self_test=false)
    :proxy_(interface,helper,self_test,false,robot){}
  std::optional<RobotState> read_state() override {
    auto s=proxy_.read_state();if(!s)return std::nullopt;
    return RobotState{copy<Joints>(s->joint_pos),copy<Joints>(s->joint_vel),s->root_quat_wxyz,s->base_ang_vel_b,s->tick,s->source_tick_valid,std::nullopt,std::nullopt};
  }
  void write_command(const Command& c) override {
    using Motors = robot_unitree::hg::Joints;
    proxy_.write_command({copy<Motors>(c.q_target), copy<Motors>(c.dq_target),
                          copy<Motors>(c.tau_ff), copy<Motors>(c.kp), copy<Motors>(c.kd), c.active_control});
  }
  pid_t command_thread_id() const{return proxy_.command_thread_id();}
 private:
  template<class To, class From> static To copy(const From& values) {
    if (!values.valid()) throw std::invalid_argument("Invalid HG joint data");
    To out;
    out.resize(values.size());
    std::copy(values.begin(), values.end(), out.begin());
    return out;
  }
  robot_unitree::hg::HgRobotIOProxy proxy_;
};
}
