#pragma once
#include "robot_unitree/transport/hg_types.hpp"
#include <memory>
#include <string>
#include <vector>
#include "robot_unitree/transport/hg_crc.hpp"

#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace robot_unitree::hg {
namespace {
using LowCmd=unitree_hg::msg::dds_::LowCmd_;
using LowState=unitree_hg::msg::dds_::LowState_;

using robot_unitree::hg::state_crc;
using robot_unitree::hg::command_crc;
struct LowStateSubscription {
  unitree::robot::ChannelPtr<LowState> channel;
  ~LowStateSubscription(){
    if(channel){
      auto reader=channel->GetReader()->GetNative();
      reader.close();
    }
  }
};

std::uint64_t now_ns() {
  return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
}
}  // namespace

struct NoAuxiliaryControl {
  void apply(LowCmd&,const LowState&,bool,std::uint64_t) {}
};

template <typename Layout,typename AuxiliaryControl=NoAuxiliaryControl> class RobotIO {
 struct Impl {

  std::mutex mutex;
  std::optional<LowState> latest;
  std::uint64_t received_ns=0;
  LowStateSubscription subscriber;
  unitree::robot::ChannelPublisher<LowCmd> publisher{"rt/lowcmd"};
  AuxiliaryControl auxiliary;

  Impl(const std::string& interface,int domain_id){
    if(interface.empty()||domain_id<0||domain_id>232)
      throw std::invalid_argument("Invalid HG DDS interface or domain");
    unitree::robot::ChannelFactory::Instance()->Init(domain_id,interface);
    subscriber.channel=unitree::robot::ChannelFactory::Instance()->CreateRecvChannel<LowState>(
        "rt/lowstate",[this](const void* raw){
      const auto& state=*static_cast<const LowState*>(raw);
      if(state_crc(state)!=state.crc())return;
      std::lock_guard<std::mutex> lock(mutex);
      latest=state;
      received_ns=now_ns();
    },1);
    publisher.InitChannel();
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while(std::chrono::steady_clock::now()<deadline){
      {
        std::lock_guard<std::mutex> lock(mutex);
        if(latest)return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    throw std::runtime_error(std::string(Layout::name)+" lowstate did not arrive during startup");
  }
};

 std::unique_ptr<Impl> impl_;
public:
 inline static constexpr auto robot_name=Layout::name;
 inline static const auto joint_count=Layout::motor_indices.size();
 explicit RobotIO(const std::string& interface,int domain_id=0)
    :impl_(std::make_unique<Impl>(interface,domain_id)){}
 ~RobotIO()=default;

std::optional<RobotState> read_state(){
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if(!impl_->latest||now_ns()-impl_->received_ns>100'000'000)return std::nullopt;
  const auto& source=*impl_->latest;
  RobotState state;
  state.joint_pos.resize(joint_count);state.joint_vel.resize(joint_count);
  state.tick=source.tick();state.source_tick_valid=true;
  state.root_quat_wxyz=source.imu_state().quaternion();
  state.base_ang_vel_b=source.imu_state().gyroscope();
  for(std::size_t i=0;i<Layout::motor_indices.size();++i){
    state.joint_pos[i]=source.motor_state()[Layout::motor_indices[i]].q();
    state.joint_vel[i]=source.motor_state()[Layout::motor_indices[i]].dq();
  }
  for(float value:state.root_quat_wxyz)if(!std::isfinite(value))return std::nullopt;
  for(float value:state.base_ang_vel_b)if(!std::isfinite(value))return std::nullopt;
  for(float value:state.joint_pos)if(!std::isfinite(value))return std::nullopt;
  for(float value:state.joint_vel)if(!std::isfinite(value))return std::nullopt;
  return state;
}

void write_command(const Command& command){
  for(const auto* v:{&command.q_target,&command.dq_target,&command.tau_ff,&command.kp,&command.kd})
    if(!v->valid() || v->size()!=joint_count) throw std::invalid_argument("HG command joint count differs from robot");
  LowState state;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if(!impl_->latest||now_ns()-impl_->received_ns>100'000'000)
      throw std::runtime_error("HG lowstate stale; refusing lowcmd");
    state=*impl_->latest;
  }
  LowCmd outgoing;
  outgoing.mode_pr(0); // Unitree PR joint control mode.
  outgoing.mode_machine(state.mode_machine());
  for(std::size_t i=0;i<Layout::motor_indices.size();++i){
    const auto values={command.q_target[i],command.dq_target[i],command.tau_ff[i],
                       command.kp[i],command.kd[i]};
    for(float value:values)if(!std::isfinite(value))
      throw std::invalid_argument("Nonfinite HG lowcmd");
    auto& motor=outgoing.motor_cmd()[Layout::motor_indices[i]];
    motor.mode(1);motor.q(command.q_target[i]);motor.dq(command.dq_target[i]);
    motor.tau(command.tau_ff[i]);motor.kp(command.kp[i]);motor.kd(command.kd[i]);
  }
  impl_->auxiliary.apply(outgoing,state,command.active_control,now_ns());
  outgoing.crc(command_crc(outgoing));
  if(!impl_->publisher.Write(outgoing))throw std::runtime_error("HG lowcmd write failed");
}

};
}  // namespace robot_unitree::hg
