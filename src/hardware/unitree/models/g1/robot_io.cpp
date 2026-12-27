#include "robot_unitree/g1/robot_io.hpp"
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

namespace robot_unitree::g1 {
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

struct G1RobotIO::Impl {
  std::mutex mutex;
  std::optional<LowState> latest;
  std::uint64_t received_ns=0;
  LowStateSubscription subscriber;
  unitree::robot::ChannelPublisher<LowCmd> publisher{"rt/lowcmd"};

  Impl(const std::string& interface,int domain_id){
    if(interface.empty()||domain_id<0||domain_id>232)
      throw std::invalid_argument("Invalid G1 DDS interface or domain");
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
    throw std::runtime_error("G1 lowstate did not arrive during startup");
  }
};

G1RobotIO::G1RobotIO(const std::string& interface,int domain_id)
    :impl_(std::make_unique<Impl>(interface,domain_id)){}
G1RobotIO::~G1RobotIO()=default;

std::optional<RobotState> G1RobotIO::read_state(){
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if(!impl_->latest||now_ns()-impl_->received_ns>100'000'000)return std::nullopt;
  const auto& source=*impl_->latest;
  RobotState state;
  state.tick=source.tick();state.source_tick_valid=true;
  state.root_quat_wxyz=source.imu_state().quaternion();
  state.base_ang_vel_b=source.imu_state().gyroscope();
  for(std::size_t i=0;i<kG1Joints;++i){
    state.joint_pos[i]=source.motor_state()[i].q();
    state.joint_vel[i]=source.motor_state()[i].dq();
  }
  for(float value:state.root_quat_wxyz)if(!std::isfinite(value))return std::nullopt;
  for(float value:state.base_ang_vel_b)if(!std::isfinite(value))return std::nullopt;
  for(float value:state.joint_pos)if(!std::isfinite(value))return std::nullopt;
  for(float value:state.joint_vel)if(!std::isfinite(value))return std::nullopt;
  return state;
}

void G1RobotIO::write_command(const Command& command){
  std::uint8_t mode_machine;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if(!impl_->latest||now_ns()-impl_->received_ns>100'000'000)
      throw std::runtime_error("G1 lowstate stale; refusing lowcmd");
    mode_machine=impl_->latest->mode_machine();
  }
  LowCmd outgoing;
  outgoing.mode_pr(0); // Unitree PR joint control mode.
  outgoing.mode_machine(mode_machine);
  for(std::size_t i=0;i<kG1Joints;++i){
    const auto values={command.q_target[i],command.dq_target[i],command.tau_ff[i],
                       command.kp[i],command.kd[i]};
    for(float value:values)if(!std::isfinite(value))
      throw std::invalid_argument("Nonfinite G1 lowcmd");
    auto& motor=outgoing.motor_cmd()[i];
    motor.mode(1);motor.q(command.q_target[i]);motor.dq(command.dq_target[i]);
    motor.tau(command.tau_ff[i]);motor.kp(command.kp[i]);motor.kd(command.kd[i]);
  }
  outgoing.crc(command_crc(outgoing));
  if(!impl_->publisher.Write(outgoing))throw std::runtime_error("G1 lowcmd write failed");
}

}  // namespace robot_unitree::g1
