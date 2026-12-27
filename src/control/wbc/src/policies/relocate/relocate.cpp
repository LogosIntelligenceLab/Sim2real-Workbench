#include "relocate.hpp"
#include "wbc/onnx.hpp"
#include "wbc/joint_layout.hpp"
#include "../dense_command.hpp"

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <filesystem>
#include <map>
#include <regex>
#include <set>
#include <stdexcept>

namespace wbc {
namespace {
using V3=Eigen::Vector3d;
using M3=Eigen::Matrix3d;
using Q4=Eigen::Quaterniond;
using Specs=std::vector<std::pair<std::string,std::size_t>>;
Q4 quat(const RootOrientation& values) {
  Q4 q(values[0],values[1],values[2],values[3]);
  if(!q.coeffs().allFinite()||q.norm()<1e-8)throw std::invalid_argument("Invalid Relocate root orientation");
  return q.normalized();
}
V3 vec(const std::array<float,3>& value) { return V3(value[0],value[1],value[2]); }
V3 vector(const YAML::Node& node) {
  const auto v=node.as<std::vector<double>>();
  if(v.size()!=3)throw std::invalid_argument("Relocate FK vector must have three components");
  V3 result(v[0],v[1],v[2]);
  if(!result.allFinite())throw std::invalid_argument("Nonfinite Relocate FK vector");
  return result;
}
Q4 quaternion(const YAML::Node& node) {
  const auto v=node.as<std::vector<float>>();
  if(v.size()!=4)throw std::invalid_argument("Relocate FK quaternion must have four components");
  return quat({v[0],v[1],v[2],v[3]});
}
std::size_t joint_index(const std::string& name,const std::vector<std::string>& names) {
  const auto item=std::find(names.begin(),names.end(),name);
  if(item==names.end())throw std::invalid_argument("Unknown Relocate joint: "+name);
  return item-names.begin();
}
Specs specs(const YAML::Node& cfg,const char* group) {
  Specs result;
  for(const auto& term:cfg["deployment"][group])result.emplace_back(term["name"].as<std::string>(),term["size"].as<std::size_t>());
  if(result.empty())throw std::invalid_argument("Missing Relocate ONNX metadata");
  return result;
}
template <class T,std::size_t N> void push(std::array<T,N>& history,const T& value) {
  for(std::size_t i=N-1;i>0;--i)history[i]=history[i-1];
  history[0]=value;
}
template <class T> void append(std::vector<float>& out,const T& values) {
  out.insert(out.end(),values.begin(),values.end());
}
double heading(const Q4& q) {
  const auto r=q.toRotationMatrix();
  return std::atan2(r(1,0),r(0,0));
}
struct Pose { V3 p=V3::Zero(); M3 r=M3::Identity(); };
struct Link {
  std::string name;
  std::size_t parent=0;
  int joint=-1;
  V3 position=V3::Zero(),axis=V3::UnitX(),anchor=V3::Zero();
  M3 rotation=M3::Identity();
  double reference=0;
};
void pose_values(std::vector<float>& out,const V3& position,const M3& rotation) {
  for(int i=0;i<3;++i)out.push_back(position[i]);
  for(int row=0;row<2;++row)for(int col=0;col<3;++col)out.push_back(rotation(row,col));
}
}  // namespace

struct RelocatePolicy::Impl {
  RelocateSource& source;
  YAML::Node cfg;
  const std::vector<std::string>& joints;
  Specs inputs,outputs;
  RootOrientation dense_yaw_offset{1,0,0,0};
  OnnxModel model;
  std::vector<Link> links;
  const RelocateCommand command_kind;
  const std::string command_input;
  std::vector<std::size_t> targets,ends;
  std::vector<std::size_t> mapping;
  Joints defaults{},kp{},kd{},scale{},last{},hold{};
  std::array<std::array<float,3>,17> angular{},gravity{};
  std::array<Joints,17> positions{},velocities{};
  std::array<Joints,17> actions{};
  const std::vector<int> future_steps{mimic_lite_steps.begin(),mimic_lite_steps.end()};
  const std::vector<int> history_steps{0,1,2,3,4,8,16};
  static constexpr std::size_t current_index=3, action_steps=3;
  std::vector<float> command_obs,policy_obs,feedback_obs,raw_action;
  Q4 alignment=Q4::Identity();
  std::uint64_t generation=0;
  bool paused=true,entered=false,first_step=true;
  double inference_ms=0;
  std::optional<RootOrientation> safety;

  Impl(const std::string& yaml,RelocateSource& reference,RelocateCommand kind,const std::string& robot)
      :source(reference),cfg(YAML::LoadFile(yaml)),
       joints(joint_names(robot)),inputs(specs(cfg,"inputs")),
       outputs(specs(cfg,"outputs")),
       model((std::filesystem::path(yaml).parent_path()/cfg["model_path"].as<std::string>()).string(),inputs,outputs),
       command_kind(kind),command_input(kind==RelocateCommand::Sparse?"sparse_command":"command") {
    const auto body=cfg["deployment"]["robot"];
    // The original Sparse D export predates deployment.robot. Its backend is G1-only.
    if((body && body.as<std::string>()!=robot)||(!body && kind!=RelocateCommand::Sparse))
      throw std::invalid_argument("Relocate policy robot mismatch");
    if(cfg["motion"]["root_body_name"].as<std::string>()!="pelvis"||
       cfg["motion"]["anchor_body_name"].as<std::string>()!="pelvis")
      throw std::invalid_argument("Relocate requires pelvis root and anchor");
    if(kind==RelocateCommand::Dense) {
      const auto command_terms=cfg["observation"]["command"];
      const std::vector<std::string> names{"ref_root_pos_future_local","ref_root_ori_future_b","ref_joint_pos_future"};
      if(command_terms.size()!=names.size())throw std::invalid_argument("Invalid Dense+FK command terms");
      const std::string position_target="mimic_lite.ref_body_pos_future_local";
      std::size_t index=0;
      for(auto entry:command_terms) {
        const auto& name=names[index++];
        const auto target=name==names[0]?position_target:"mimic_lite."+name;
        if(entry.first.as<std::string>()!=name||entry.second["_target_"].as<std::string>()!=target||
           entry.second["future_steps"].as<std::vector<int>>()!=future_steps)
          throw std::invalid_argument("Dense+FK command term contract changed");
      }
      if(command_terms[names[0]]["body_names"].as<std::string>()!="pelvis")
        throw std::invalid_argument("Dense+FK requires pelvis root and anchor");
    }
    const auto command_width=kind==RelocateCommand::Sparse?5*9:9+joints.size();
    const Specs expected{{command_input,command_width*future_steps.size()},
      {"policy",(6+2*joints.size())*history_steps.size()+joints.size()*action_steps},
      {"feedback",36*future_steps.size()}};
    auto ordered=inputs,wanted=expected;std::sort(ordered.begin(),ordered.end());std::sort(wanted.begin(),wanted.end());
    if(ordered!=wanted)throw std::invalid_argument("Unsupported Relocate input contract");
    const auto names=cfg["policy_joint_names"].as<std::vector<std::string>>();
    const auto scales=cfg["action_scale"].as<std::vector<float>>();
    if(names.size()!=joints.size()||scales.size()!=joints.size())throw std::invalid_argument("Relocate action size changed");
    for(auto* values:{&defaults,&kp,&kd,&scale,&last,&hold})values->resize(joints.size());
    for(auto& frame:positions)frame.resize(joints.size());
    for(auto& frame:velocities)frame.resize(joints.size());
    for(auto& frame:actions)frame.resize(joints.size());
    if(cfg["joint_names_simulation"].as<std::vector<std::string>>()!=names)
      throw std::invalid_argument("Relocate proprioception and action joint orders differ");
    mapping.resize(joints.size());
    std::vector<bool> seen(joints.size());
    for(std::size_t i=0;i<joints.size();++i) {
      const auto j=joint_index(names[i],joints);
      if(seen[j])throw std::invalid_argument("Duplicate Relocate policy joint");
      seen[j]=true;mapping[i]=j;scale[i]=scales[i];
      defaults[j]=cfg["default_joint_pos"][names[i]].as<float>();
      auto gain=[&](const char* key) {
        float value=0;int count=0;
        for(auto item:cfg[key])if(std::regex_match(names[i],std::regex(item.first.as<std::string>()))) {
          value=item.second.as<float>();++count;
        }
        if(count!=1||!std::isfinite(value)||value<0)throw std::invalid_argument("Ambiguous Relocate gain");
        return value;
      };
      kp[j]=gain("joint_kp");kd[j]=gain("joint_kd");
      if(!std::isfinite(defaults[j])||!std::isfinite(scale[i]))throw std::invalid_argument("Invalid Relocate action parameter");
    }
    if(std::find(outputs.begin(),outputs.end(),std::make_pair(std::string("action"),joints.size()))==outputs.end())
      throw std::invalid_argument("Relocate action output missing");
    const auto fk=YAML::LoadFile((std::filesystem::path(yaml).parent_path()/cfg["deployment"]["kinematics"].as<std::string>()).string());
    if(fk["root"].as<std::string>()!="pelvis")throw std::invalid_argument("Relocate FK root must be pelvis");
    links.push_back(Link{});links[0].name="pelvis";
    std::map<std::string,std::size_t> ids{{"pelvis",0}};
    for(const auto& node:fk["links"]) {
      Link link;link.name=node["name"].as<std::string>();
      const auto parent=ids.find(node["parent"].as<std::string>());
      if(parent==ids.end()||ids.count(link.name))throw std::invalid_argument("Invalid Relocate FK topology");
      link.parent=parent->second;link.position=vector(node["position"]);link.rotation=quaternion(node["quaternion"]).toRotationMatrix();
      if(node["joint"]) {
        link.joint=static_cast<int>(joint_index(node["joint"].as<std::string>(),joints));
        link.axis=vector(node["axis"]);link.anchor=vector(node["anchor"]);link.reference=node["reference"].as<double>();
        if(std::abs(link.axis.norm()-1)>1e-5||!std::isfinite(link.reference))throw std::invalid_argument("Invalid Relocate FK hinge");
      }
      ids[link.name]=links.size();links.push_back(link);
    }
    auto bodies=[&](const char* group,const char* name,const char* target,std::size_t count) {
      const auto terms=cfg["observation"][group];const auto term=terms[name];
      if(terms.size()!=1||!term||term["_target_"].as<std::string>()!=target||
         term["reference_mode"].as<std::string>()!="relocate"||
         term["body_order"].as<std::string>()!="given"||term["future_steps"].as<std::vector<int>>()!=future_steps)
        throw std::invalid_argument("Relocate body observation contract changed");
      std::vector<std::size_t> result;
      for(const auto& body:term["body_names"].as<std::vector<std::string>>())result.push_back(ids.at(body));
      if(result.size()!=count||std::set<std::size_t>(result.begin(),result.end()).size()!=count)
        throw std::invalid_argument("Relocate body count changed");
      return result;
    };
    if(kind==RelocateCommand::Sparse)
      targets=bodies("sparse_command","sparse_pose","mimic_lite.sparse_body_pose",5);
    ends=bodies("feedback","sparse_error","mimic_lite.sparse_body_error",4);
    const std::vector<std::string> terms{"root_ang_vel_history","projected_gravity_history","joint_pos_history","joint_vel_history","prev_actions"};
    const auto policy=cfg["observation"]["policy"];
    if(policy.size()!=terms.size())throw std::invalid_argument("Relocate proprioception contract changed");
    std::size_t i=0;
    for(auto term:policy) {
      const auto& name=terms[i++];
      if(term.first.as<std::string>()!=name||term.second["_target_"].as<std::string>()!="mimic_lite."+name)
        throw std::invalid_argument("Relocate proprioception order changed");
      if(name=="prev_actions") {
        if(term.second["steps"].as<std::size_t>()!=action_steps)throw std::invalid_argument("Relocate action history changed");
      }else if(term.second["history_steps"].as<std::vector<int>>()!=history_steps)
        throw std::invalid_argument("Relocate history steps changed");
    }
  }

  std::vector<Pose> fk(const Joints& q) const {
    if(q.size()!=joints.size())throw std::invalid_argument("Relocate reference/state joint layout mismatch");
    std::vector<Pose> poses(links.size());
    for(std::size_t i=1;i<links.size();++i) {
      const auto& link=links[i];M3 r=link.rotation;V3 p=link.position;
      if(link.joint>=0) {
        if(!std::isfinite(q[link.joint]))throw std::invalid_argument("Nonfinite Relocate FK joint");
        r=link.rotation*Eigen::AngleAxisd(q[link.joint]-link.reference,link.axis).toRotationMatrix();
        p+=(link.rotation-r)*link.anchor;
      }
      poses[i].p=poses[link.parent].p+poses[link.parent].r*p;
      poses[i].r=poses[link.parent].r*r;
    }
    return poses;
  }

  void history(const RobotState& state,bool reset) {
    if(state.joint_pos.size()!=joints.size()||state.joint_vel.size()!=joints.size())
      throw std::invalid_argument("Relocate state joint layout mismatch");
    const V3 g=quat(state.root_quat_wxyz).conjugate()*V3(0,0,-1);
    std::array<float,3> grav{float(g.x()),float(g.y()),float(g.z())};
    Joints p(joints.size()),v(joints.size());
    for(std::size_t i=0;i<joints.size();++i) {p[i]=state.joint_pos[mapping[i]];v[i]=state.joint_vel[mapping[i]];}
    if(reset) {
      angular.fill(state.base_ang_vel_b);gravity.fill(grav);positions.fill(p);velocities.fill(v);
      for(auto& frame:actions)frame.fill(0);
      last.fill(0);
    }else {
      push(angular,state.base_ang_vel_b);push(gravity,grav);push(positions,p);push(velocities,v);push(actions,last);
    }
  }

  void validate_window(const LatestWindow& window) const {
    if(std::any_of(window.frames.begin(),window.frames.end(),[&](const auto& f){return f.joint_pos.size()!=joints.size();}))
      throw std::invalid_argument("Relocate reference joint layout differs from policy contract");
  }

  void start(const RobotState& state,const LatestWindow& window) {
    validate_window(window);
    alignment=
      Q4(Eigen::AngleAxisd(heading(quat(state.root_quat_wxyz))-heading(quat(window.frames[current_index].root_quat_wxyz)),V3::UnitZ()));
    if(command_kind==RelocateCommand::Dense)
      dense_yaw_offset=dense_reference_yaw_offset(state,window.frames[current_index]);
    generation=window.generation;hold=state.joint_pos;history(state,true);entered=true;first_step=true;
  }

  void observe(const RobotState& state,const LatestWindow& window) {
    validate_window(window);
    const M3 inverse=quat(state.root_quat_wxyz).toRotationMatrix().transpose();
    // Training starts each new sequence at its current root, then uses t-1.
    // enter() also builds observations, so consume this flag only after inference.
    const auto& anchor_frame=first_step?window.frames[current_index]:window.previous;
    const V3 anchor=alignment*vec(anchor_frame.root_pos_w);
    const auto actual=fk(state.joint_pos);
    command_obs.clear();feedback_obs.clear();policy_obs.clear();
    if(command_kind==RelocateCommand::Dense)
      build_dense_command(state,window.frames,dense_yaw_offset,mapping,true,command_obs);
    for(const auto& frame:window.frames) {
      const auto reference=fk(frame.joint_pos);
      const Q4 root=alignment*quat(frame.root_quat_wxyz);
      const V3 position=alignment*vec(frame.root_pos_w);
      auto target=[&](std::size_t body) {
        Pose result;result.p=inverse*(position+root*reference[body].p-anchor);
        result.r=inverse*root.toRotationMatrix()*reference[body].r;return result;
      };
      for(auto body:targets) {
        const auto pose=target(body);
        pose_values(command_obs,pose.p,pose.r);
      }
      for(auto body:ends) {
        const auto pose=target(body);
        pose_values(feedback_obs,pose.p-actual[body].p,pose.r*actual[body].r.transpose());
      }
    }
    for(auto i:history_steps)append(policy_obs,angular[i]);
    for(auto i:history_steps)append(policy_obs,gravity[i]);
    for(auto i:history_steps)append(policy_obs,positions[i]);
    for(auto i:history_steps)append(policy_obs,velocities[i]);
    for(std::size_t i=0;i<action_steps;++i)append(policy_obs,actions[i]);
    const Q4 q=alignment*quat(window.frames[current_index].root_quat_wxyz);
    safety=RootOrientation{float(q.w()),float(q.x()),float(q.y()),float(q.z())};
  }
};

RelocatePolicy::RelocatePolicy(const std::string& yaml,RelocateSource& reference,
                               RelocateCommand command,const std::string& robot)
    :impl_(std::make_unique<Impl>(yaml,reference,command,robot)) {}
RelocatePolicy::~RelocatePolicy()=default;
const Joints& RelocatePolicy::default_position() const {return impl_->defaults;}
const Joints& RelocatePolicy::kp() const {return impl_->kp;}
const Joints& RelocatePolicy::kd() const {return impl_->kd;}
bool RelocatePolicy::can_enter() {
  const auto window=impl_->source.sample();
  return window&&!window->holding;
}
void RelocatePolicy::enter(const RobotState& state) {
  const auto window=impl_->source.sample();
  // Core checks freshness via can_enter. A fresh lookahead can become a hold
  // between those two clock reads; retain that window instead of aborting WBC.
  if(!window)throw std::runtime_error("Relocate reference unavailable on entry");
  impl_->start(state,*window);impl_->paused=false;impl_->observe(state,*window);
}
std::optional<Command> RelocatePolicy::step(const RobotState& state,const Axes&) {
  auto& p=*impl_;const auto window=p.source.sample();
  Command command;command.kp=p.kp;command.kd=p.kd;
  for(auto* values:{&command.q_target,&command.dq_target,&command.tau_ff})values->resize(p.joints.size());
  if(!window) {p.paused=true;command.q_target=p.hold;return command;}
  if(!p.entered||p.generation!=window->generation)p.start(state,*window);
  p.paused=false;p.history(state,false);p.observe(state,*window);
  std::vector<Tensor> inputs;
  for(const auto& [name,size]:p.inputs) {
    const auto& values=name==p.command_input?p.command_obs:name=="policy"?p.policy_obs:p.feedback_obs;
    if(values.size()!=size||!std::all_of(values.begin(),values.end(),[](float v){return std::isfinite(v);}))
      throw std::runtime_error("Invalid Relocate observation");
    inputs.push_back({name,values});
  }
  const auto inference_start=std::chrono::steady_clock::now();
  const auto outputs=p.model.run(inputs);
  p.inference_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-inference_start).count();
  for(const auto& output:outputs)if(output.name=="action")p.raw_action=output.values;
  for(std::size_t i=0;i<p.joints.size();++i) {
    const float a=p.raw_action[i];
    if(!std::isfinite(a))throw std::runtime_error("Nonfinite Relocate action");
    p.last[i]=a;command.q_target[p.mapping[i]]=p.defaults[p.mapping[i]]+p.scale[i]*a;
  }
  p.first_step=false;p.hold=command.q_target;return command;
}
std::optional<RootOrientation> RelocatePolicy::safety_orientation() const {return impl_->safety;}
bool RelocatePolicy::paused() const {return impl_->paused;}
const std::vector<float>& RelocatePolicy::command_observation() const {return impl_->command_obs;}
const std::vector<float>& RelocatePolicy::policy_observation() const {return impl_->policy_obs;}
const std::vector<float>& RelocatePolicy::feedback_observation() const {return impl_->feedback_obs;}
const std::vector<float>& RelocatePolicy::action() const {return impl_->raw_action;}
double RelocatePolicy::inference_ms() const {return impl_->inference_ms;}

}  // namespace wbc
