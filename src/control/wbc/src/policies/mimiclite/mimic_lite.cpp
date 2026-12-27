#include "../dense_command.hpp"
#include "wbc/mimic_lite.hpp"
#include "wbc/joint_layout.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <regex>
#include <stdexcept>

namespace wbc {
namespace {
const robot::description::BodyLayout& model_layout(const YAML::Node& cfg) {
  // The original G1 release predates the optional deployment mapping.
  const auto deployment = cfg["deployment"];
  return robot::description::body_layout(
      deployment && deployment["robot"] ? deployment["robot"].as<std::string>() : "g1");
}
const std::vector<std::string>& model_joints(const std::string& path) {
  return model_layout(YAML::LoadFile(path)).joints;
}
using Quat = std::array<float, 4>;

Quat conjugate(Quat q) { return {q[0], -q[1], -q[2], -q[3]}; }
Quat multiply(Quat a, Quat b) {
  return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
          a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
          a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
          a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};
}
Quat normalize(Quat q) {
  float norm = 0;
  for (float value : q) norm += value*value;
  if (!std::isfinite(norm) || norm < 1e-12f) throw std::invalid_argument("Invalid reference quaternion");
  for (float& value : q) value /= std::sqrt(norm);
  return q;
}
Quat yaw(Quat q) {
  q = normalize(q);
  const float w=q[0], x=q[1], y=q[2], z=q[3];
  // Match projected_yaw_quat: projected x axis, with z-axis fallback.
  float hx=1-2*(y*y+z*z), hy=2*(x*y+w*z);
  if (std::hypot(hx,hy) <= 0.1f) {
    const float zx=2*(x*z+w*y), zy=2*(y*z-w*x);
    const float sign = 2*(x*z-w*y) < 0 ? 1.0f : -1.0f;
    hx=sign*zx; hy=sign*zy;
  }
  const float angle=std::atan2(hy,hx)*0.5f;
  return {std::cos(angle),0,0,std::sin(angle)};
}
std::array<float,3> gravity(Quat q) {
  const float w=q[0],x=q[1],y=q[2],z=q[3];
  return {2*(w*y-x*z), -2*(w*x+y*z), 1-2*(w*w+z*z)};
}
void read_named(const YAML::Node& node, Joints& out, const std::vector<std::string>& names) {
  if (!node || !node.IsMap()) throw std::invalid_argument("Mimic Lite requires named joint values");
  for (std::size_t i=0;i<names.size();++i) {
    if (!node[names[i]]) throw std::invalid_argument("Missing Mimic Lite joint value");
    out[i]=node[names[i]].as<float>();
  }
}
void read_patterns(const YAML::Node& node, Joints& out, const std::vector<std::string>& names) {
  if (!node || !node.IsMap()) throw std::invalid_argument("Mimic Lite requires joint gains");
  for (std::size_t i=0;i<names.size();++i) {
    int matches=0;
    for (auto entry : node) {
      if (std::regex_match(names[i], std::regex(entry.first.as<std::string>()))) {
        out[i]=entry.second.as<float>(); ++matches;
      }
    }
    if (matches != 1 || !std::isfinite(out[i])) throw std::invalid_argument("Ambiguous Mimic Lite joint gain");
  }
}
template <typename T, std::size_t N> void push(std::array<T,N>& history,const T& value) {
  for (std::size_t i=N-1;i>0;--i) history[i]=history[i-1];
  history[0]=value;
}
void append(std::vector<float>& out, const std::array<float,3>& values) {
  out.insert(out.end(),values.begin(),values.end());
}
void append(std::vector<float>& out, const Joints& values, std::size_t count) {
  out.insert(out.end(),values.begin(),values.begin()+count);
}
bool observation_contract(const std::string& path) {
  const auto cfg=YAML::LoadFile(path);
  const auto obs=cfg["observation"];
  const bool dense=obs && static_cast<bool>(obs["actor_history"]);
  const auto reference=obs[dense?"actor_reference":"command"];
  const auto history=obs[dense?"actor_history":"policy"];
  if (!obs || obs.size()!=2 || !reference.IsMap() || !history.IsMap())
    throw std::invalid_argument("Mimic Lite observation contract changed");
  const bool root=static_cast<bool>(reference["ref_root_pos_future_local"]);
  if(dense&&!root)throw std::invalid_argument("Dense WBC requires root reference position");
  const std::vector<std::string> command=root
      ? std::vector<std::string>{"ref_root_pos_future_local","ref_root_ori_future_b","ref_joint_pos_future"}
      : std::vector<std::string>{"ref_root_ori_future_b","ref_joint_pos_future"};
  const std::vector<std::string> policy{"root_ang_vel_history","projected_gravity_history",
      "joint_pos_history","joint_vel_history","prev_actions"};
  auto check=[&](const YAML::Node& group,const std::vector<std::string>& names,bool future) {
    if (group.size()!=names.size())
      throw std::invalid_argument("Mimic Lite observation contract changed");
    std::size_t i=0;
    for (auto entry:group) {
      const auto& name=names[i++];
      const auto term=entry.second;
      const auto target="mimic_lite."+(name=="ref_root_pos_future_local"
          ? std::string("ref_body_pos_future_local") : name);
      if (entry.first.as<std::string>()!=name || term["_target_"].as<std::string>()!=target)
        throw std::invalid_argument("Mimic Lite observation order or target changed");
      if (name=="prev_actions") {
        if (term["steps"].as<int>()!=(dense?6:3))
          throw std::invalid_argument("Mimic Lite action history changed");
      } else {
        const auto steps=term[future?"future_steps":"history_steps"].as<std::vector<int>>();
        const std::vector<int> expected=future
            ? (dense?std::vector<int>{-3,-2,-1,0,1,2,3,4}:std::vector<int>{-8,-4,-2,0,1,2,3,4})
            : (dense?std::vector<int>{0,1,2,3,4,5}:std::vector<int>{0,1,2,3,4,8,16});
        if (steps!=expected)
          throw std::invalid_argument("Mimic Lite observation time steps changed");
      }
    }
  };
  check(reference,command,true);
  check(history,policy,false);
  if (root && reference["ref_root_pos_future_local"]["body_names"].as<std::string>() !=
                  model_layout(cfg).root_body)
    throw std::invalid_argument("Mimic Lite reference body changed");
  return root;
}

std::vector<std::pair<std::string, std::size_t>> output_contract(const std::string& path) {
  const auto cfg = YAML::LoadFile(path);
  const auto& layout = model_layout(cfg);
  const auto count = layout.size();
  const auto deployment = cfg["deployment"];
  if (!deployment || !deployment["outputs"]) {
    if (layout.robot != "g1")
      throw std::invalid_argument("A non-G1 Mimic Lite policy must declare its output contract");
    return {{"action",29},{"priv_student",512}};
  }
  const auto outputs = deployment["outputs"];
  // Curated PPO exports omit the unused privileged student representation.
  // Keep the original graph and validate its declared action-only contract.
  if (!outputs.IsSequence() || outputs.size()!=1 ||
      outputs[0]["name"].as<std::string>()!="action" ||
      outputs[0]["size"].as<std::size_t>()!=count ||
      outputs[0]["shape"].as<std::vector<int>>()!=std::vector<int>{static_cast<int>(count)})
    throw std::invalid_argument("Unsupported Mimic Lite output contract");
  return {{"action",count}};
}
}  // namespace

std::array<int,8> mimic_lite_reference_steps(const std::string& policy_yaml) {
  observation_contract(policy_yaml);
  return YAML::LoadFile(policy_yaml)["observation"]["actor_history"]
      ? std::array<int,8>{-3,-2,-1,0,1,2,3,4} : mimic_lite_steps;
}

MimicLitePolicy::MimicLitePolicy(const std::string& policy_yaml,
                                 const std::string& model_path,
                                 ReferenceSource& reference, bool require_live_reference)
    : reference_(reference), dense_window_(static_cast<bool>(YAML::LoadFile(policy_yaml)["observation"]["actor_history"])),
      include_root_position_(observation_contract(policy_yaml)), require_live_reference_(require_live_reference),
      joint_count_(model_joints(policy_yaml).size()),
      model_(model_path, {{dense_window_?"actor_reference":"command",8*(joint_count_+6+(include_root_position_?3:0))},
                         {dense_window_?"actor_history":"policy",dense_window_?36+18*joint_count_:42+17*joint_count_}},
             output_contract(policy_yaml)) {
  const auto cfg=YAML::LoadFile(policy_yaml);
  const auto& canonical=model_joints(policy_yaml);
  const auto names=cfg["policy_joint_names"];
  const auto scales=cfg["action_scale"];
  if (!names || !names.IsSequence() || names.size()!=joint_count_ ||
      !scales || !scales.IsSequence() || scales.size()!=joint_count_)
    throw std::invalid_argument("Mimic Lite policy joint contract changed");
  policy_to_robot_.resize(joint_count_);
  scale_.resize(joint_count_);
  std::vector<bool> seen(joint_count_);
  for (std::size_t i=0;i<joint_count_;++i) {
    const auto name=names[i].as<std::string>();
    auto found=std::find_if(canonical.begin(),canonical.end(),
                            [&](const std::string& item){return name==item;});
    if (found==canonical.end()) throw std::invalid_argument("Unknown Mimic Lite joint");
    const auto j=static_cast<std::size_t>(found-canonical.begin());
    if (seen[j]) throw std::invalid_argument("Duplicate Mimic Lite joint");
    seen[j]=true; policy_to_robot_[i]=j;
    scale_[i]=scales[i].as<float>();
    if (!std::isfinite(scale_[i])) throw std::invalid_argument("Invalid Mimic Lite action scale");
  }
  defaults_.resize(joint_count_);kp_.resize(joint_count_);kd_.resize(joint_count_);
  for (auto* frames : {&joint_pos_, &joint_vel_})
    for (auto& frame : *frames) frame.resize(joint_count_);
  for (auto& frame : action_history_) frame.resize(joint_count_);
  last_action_.resize(joint_count_);
  read_named(cfg["default_joint_pos"],defaults_,canonical);
  read_patterns(cfg["joint_kp"],kp_,canonical);
  read_patterns(cfg["joint_kd"],kd_,canonical);
  command_obs_.reserve(8*(joint_count_+6+(include_root_position_?3:0)));
  policy_obs_.reserve(dense_window_?36+18*joint_count_:42+17*joint_count_);
}

void MimicLitePolicy::enter(const RobotState& state) {
  if (state.joint_pos.size() != joint_count_ || state.joint_vel.size() != joint_count_)
    throw std::invalid_argument("Mimic Lite state layout mismatch");
  const auto reference=reference_.sample();
  if (!reference) throw std::runtime_error("Mimic Lite reference unavailable on entry");
  safety_orientation_ = (*reference)[3].root_quat_wxyz;
  yaw_offset_=dense_reference_yaw_offset(state,(*reference)[3]);
  const auto g=gravity(normalize(state.root_quat_wxyz));
  for (std::size_t i=0;i<17;++i) {
    angular_[i]=state.base_ang_vel_b;
    gravity_[i]=g;
    for (std::size_t j=0;j<joint_count_;++j) {
      joint_pos_[i][j]=state.joint_pos[policy_to_robot_[j]];
      joint_vel_[i][j]=state.joint_vel[policy_to_robot_[j]];
    }
  }
  for (auto& frame : action_history_) frame.fill(0);
  last_action_.fill(0);
}

void MimicLitePolicy::update_history(const RobotState& state) {
  push(angular_,state.base_ang_vel_b);
  push(gravity_,gravity(normalize(state.root_quat_wxyz)));
  // Reuse the oldest allocated sample for the new frame.
  std::rotate(joint_pos_.rbegin(), joint_pos_.rbegin() + 1, joint_pos_.rend());
  std::rotate(joint_vel_.rbegin(), joint_vel_.rbegin() + 1, joint_vel_.rend());
  auto& pos = joint_pos_.front();
  auto& vel = joint_vel_.front();
  for (std::size_t i=0;i<joint_count_;++i) {
    pos[i]=state.joint_pos[policy_to_robot_[i]];
    vel[i]=state.joint_vel[policy_to_robot_[i]];
  }
  push(action_history_,last_action_);
}

RootOrientation dense_reference_yaw_offset(const RobotState& state, const ReferenceFrame& current) {
  return multiply(yaw(current.root_quat_wxyz),conjugate(yaw(state.root_quat_wxyz)));
}

void build_dense_command(const RobotState& state, const ReferenceWindow& reference,
                         const RootOrientation& yaw_offset,
                         const std::vector<std::size_t>& policy_to_robot,
                         bool include_root_position, std::vector<float>& output) {
  output.clear();
  if (include_root_position) {
    const auto& current=reference[3];
    const auto anchor=yaw(current.root_quat_wxyz);
    const float cy=anchor[0]*anchor[0]-anchor[3]*anchor[3];
    const float sy=2*anchor[0]*anchor[3];
    for (const auto& frame:reference) {
      const float x=frame.root_pos_w[0]-current.root_pos_w[0];
      const float y=frame.root_pos_w[1]-current.root_pos_w[1];
      append(output,std::array<float,3>{cy*x+sy*y,-sy*x+cy*y,frame.root_pos_w[2]});
    }
  }
  const auto robot= multiply(yaw_offset,normalize(state.root_quat_wxyz));
  for (const auto& frame:reference) {
    const auto q=multiply(conjugate(robot),normalize(frame.root_quat_wxyz));
    const float w=q[0],x=q[1],y=q[2],z=q[3];
    const float s=2.0f/(w*w+x*x+y*y+z*z);
    output.insert(output.end(),{
      1-s*(y*y+z*z),s*(x*y-z*w),s*(x*z+y*w),
      s*(x*y+z*w),1-s*(x*x+z*z),s*(y*z-x*w)});
  }
  for (const auto& frame:reference)
    for (std::size_t i=0;i<policy_to_robot.size();++i)
      output.push_back(frame.joint_pos[policy_to_robot[i]]);
}

void MimicLitePolicy::build_observations(const RobotState& state,
                                         const ReferenceWindow& reference) {
  build_dense_command(state,reference,yaw_offset_,policy_to_robot_,include_root_position_,command_obs_);
  policy_obs_.clear();
  const std::array<std::size_t,7> steps{0,1,2,3,4,dense_window_?5u:8u,16};
  const std::size_t frames=dense_window_?6:7;
  for (std::size_t i=0;i<frames;++i) append(policy_obs_,angular_[steps[i]]);
  for (std::size_t i=0;i<frames;++i) append(policy_obs_,gravity_[steps[i]]);
  for (std::size_t i=0;i<frames;++i) append(policy_obs_,joint_pos_[steps[i]],joint_count_);
  for (std::size_t i=0;i<frames;++i) append(policy_obs_,joint_vel_[steps[i]],joint_count_);
  for (std::size_t i=0;i<(dense_window_?6u:3u);++i) append(policy_obs_,action_history_[i],joint_count_);
  if (command_obs_.size()!=(8*(joint_count_+6+(include_root_position_?3:0))) ||
      policy_obs_.size()!=(dense_window_?36+18*joint_count_:42+17*joint_count_))
    throw std::logic_error("Mimic Lite observation size mismatch");
}

std::optional<Command> MimicLitePolicy::step(const RobotState& state,const Axes&) {
  const auto reference=reference_.sample();
  if (!reference || state.joint_pos.size() != joint_count_ || state.joint_vel.size() != joint_count_)
    return std::nullopt;
  for (const auto& frame : *reference)
    if (frame.joint_pos.size() != joint_count_) return std::nullopt;
  safety_orientation_ = (*reference)[3].root_quat_wxyz;
  update_history(state);
  build_observations(state,*reference);
  auto output=model_.run({{dense_window_?"actor_reference":"command",command_obs_},
                          {dense_window_?"actor_history":"policy",policy_obs_}});
  Command command;
  command.dq_target.resize(joint_count_);command.tau_ff.resize(joint_count_);
  command.kp=kp_; command.kd=kd_; command.q_target=defaults_;
  for (std::size_t i=0;i<joint_count_;++i) {
    const float action=output[0].values[i];
    if (!std::isfinite(action)) return std::nullopt;
    last_action_[i]=action;
    command.q_target[policy_to_robot_[i]]+=action*scale_[i];
  }
  return command;
}

}  // namespace wbc
