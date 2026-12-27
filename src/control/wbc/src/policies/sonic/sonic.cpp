#include "wbc/sonic.hpp"
#include "wbc/joint_layout.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace wbc {
namespace {
using Quat = std::array<float,4>;
// Isaac Lab policy index -> hardware joint index, from official policy_parameters.hpp.
constexpr std::array<std::size_t,29> order{
  0,6,12,1,7,13,2,8,14,3,9,15,22,4,10,16,23,5,11,17,24,18,25,19,26,20,27,21,28};
void finite(float v) {
  if(!std::isfinite(v))throw std::invalid_argument("Nonfinite SONIC value");
}
Quat normalize(Quat q) {
  float n=0;for(float v:q)n+=v*v;
  if(!std::isfinite(n)||n<1e-12f)throw std::invalid_argument("Invalid SONIC quaternion");
  for(float& v:q)v/=std::sqrt(n);
  return q;
}
Quat conjugate(Quat q) { return {q[0],-q[1],-q[2],-q[3]}; }
Quat multiply(Quat a,Quat b) {
  return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
          a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
          a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
          a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};
}
Quat yaw(Quat q) {
  q=normalize(q);
  const float angle=.5f*std::atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]));
  return {std::cos(angle),0,0,std::sin(angle)};
}
constexpr std::size_t encoder_size = 1751;
std::string artifact(const std::string& manifest,const char* name) {
  return (std::filesystem::path(manifest).parent_path()/name).string();
}
}  // namespace

int sonic_future_stride(const std::string& manifest) {
  const auto cfg=YAML::LoadFile(manifest);
  const auto variant=cfg["variant"].as<std::string>();
  const auto mode=cfg["encoder_mode"].as<std::string>();
  constexpr int stride=5;
  if(variant!="sonic_v1_1"||cfg["control_hz"].as<int>()!=50||mode!="g1"||
     cfg["future_stride"].as<int>()!=stride||cfg["future_frames"].as<int>()!=10||
     cfg["orientation"].as<std::string>()!="robot_heading")
    throw std::invalid_argument("Unsupported SONIC contract");
  return stride;
}

std::string sonic_encoder_path(const std::string& manifest) {
  sonic_future_stride(manifest);
  return artifact(manifest,"model_g1_encoder.onnx");
}
SonicPolicy::SonicPolicy(const std::string& manifest,SonicReferenceSource& reference)
    :reference_(reference),
     encoder_(sonic_encoder_path(manifest),{{"obs_dict",encoder_size}},{{"encoded_tokens",64}},4),
     decoder_(artifact(manifest,"model_decoder.onnx"),{{"obs_dict",994}},{{"action",29}},4),
     encoder_input_(encoder_size,0) {
  const auto cfg=YAML::LoadFile(manifest);
  if(cfg["joint_names"].size()!=29||cfg["policy_to_robot"].as<std::vector<std::size_t>>() !=
     std::vector<std::size_t>(order.begin(),order.end()))
    throw std::invalid_argument("SONIC joint mapping changed");
  for(std::size_t i=0;i<29;++i) {
    const std::string name=joint_names("g1")[i];
    if(cfg["joint_names"][i].as<std::string>()!=name)
      throw std::invalid_argument("SONIC hardware joint order changed");
    const auto joint=cfg["joints"][name];
    defaults_[i]=joint["default_pos"].as<float>();kp_[i]=joint["kp"].as<float>();
    kd_[i]=joint["kd"].as<float>();scale_[i]=joint["action_scale"].as<float>();
    for(float v:{defaults_[i],kp_[i],kd_[i],scale_[i]})finite(v);
    if(kp_[i]<=0||kd_[i]<=0||scale_[i]<=0)throw std::invalid_argument("Invalid SONIC gains/scales");
  }
  decoder_input_.reserve(994);
}

std::array<float,93> SonicPolicy::observe(const RobotState& state) const {
  std::array<float,93> out{};
  std::copy(state.base_ang_vel_b.begin(),state.base_ang_vel_b.end(),out.begin());
  for(std::size_t i=0;i<29;++i) {
    out[3+i]=state.joint_pos[order[i]]-defaults_[order[i]];
    out[32+i]=state.joint_vel[order[i]];
    out[61+i]=last_action_[i];
  }
  const auto q=normalize(state.root_quat_wxyz);
  out[90]=2*(q[0]*q[2]-q[1]*q[3]);
  out[91]=-2*(q[0]*q[1]+q[2]*q[3]);
  out[92]=1-2*(q[0]*q[0]+q[3]*q[3]);
  for(float v:out)finite(v);
  return out;
}
void SonicPolicy::reset_history(const RobotState& state) {
  last_action_.fill(0);history_.fill(observe(state));
}
void SonicPolicy::enter(const RobotState& state) {
  safety_orientation_.reset();
  reference_.reset();
  reset_history(state);hold_=state.joint_pos;paused_=true;
}
bool SonicPolicy::can_enter() {
  return reference_.sample_sonic().has_value();
}
std::optional<Command> SonicPolicy::step(const RobotState& state,const Axes&) {
  const auto window=reference_.sample_sonic();
  Command command;command.kp=kp_;command.kd=kd_;
  if(!window) {
    if(!paused_)hold_=state.joint_pos;
    paused_=true;command.q_target=hold_;return command;
  }
  const auto generation=window->generation;
  const auto first_root=window->frames[0].root_quat_wxyz;
  safety_orientation_ = first_root;
  if(paused_||generation_!=generation) {
    reset_history(state);
    // Match official entry heading alignment, retaining subsequent reference turns.
    heading_offset_=multiply(yaw(state.root_quat_wxyz),conjugate(yaw(first_root)));
  }
  generation_=generation;paused_=false;
  std::move(history_.begin()+1,history_.end(),history_.begin());
  history_.back()=observe(state);
  // Official encoder_mode_4 reserves four floats; its first value is mode 0 = g1.
  // Unused encoder fields stay zero.
  const auto robot=yaw(state.root_quat_wxyz);
  for(std::size_t f=0;f<10;++f) {
    const auto& frame=window->frames[f];
    for(std::size_t j=0;j<29;++j) {
      encoder_input_[4+f*29+j]=frame.joint_pos[order[j]];
      encoder_input_[294+f*29+j]=frame.joint_vel[order[j]];
    }
    const auto root=frame.root_quat_wxyz;
    const auto q=normalize(multiply(conjugate(robot),multiply(heading_offset_,root)));
    const float w=q[0],x=q[1],y=q[2],z=q[3];
    const std::array<float,6> rotation{1-2*(y*y+z*z),2*(x*y-w*z),
      2*(x*y+w*z),1-2*(x*x+z*z),2*(x*z-w*y),2*(y*z+w*x)};
    std::copy(rotation.begin(),rotation.end(),encoder_input_.begin()+584+6*f);
  }
  for(float v:encoder_input_)finite(v);
  token_=encoder_.run({{"obs_dict",encoder_input_}})[0].values;
  for(float v:token_)finite(v);
  decoder_input_=token_;
  std::size_t start=0;
  for(const std::size_t size:{3u,29u,29u,29u,3u}) {
    for(const auto& h:history_)decoder_input_.insert(decoder_input_.end(),h.begin()+start,h.begin()+start+size);
    start+=size;
  }
  const auto output=decoder_.run({{"obs_dict",decoder_input_}})[0].values;
  for(std::size_t i=0;i<29;++i) {
    finite(output[i]);last_action_[i]=output[i];
    const auto j=order[i];command.q_target[j]=defaults_[j]+scale_[j]*output[i];finite(command.q_target[j]);
  }
  hold_=command.q_target;
  reference_.advance();
  return command;
}
}  // namespace wbc
