#include "wbc/anchor.hpp"
#include "wbc/joint_layout.hpp"

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <set>
#include <stdexcept>

namespace wbc {
namespace {
using V3=Eigen::Vector3d;
using M3=Eigen::Matrix3d;
using Q4=Eigen::Quaterniond;
Q4 quat(const RootOrientation& q) {
  Q4 result(q[0],q[1],q[2],q[3]);
  if(!result.coeffs().allFinite()||result.norm()<1e-8)throw std::invalid_argument("Invalid Anchor quaternion");
  return result.normalized();
}
V3 vec(const std::array<float,3>& p) {
  V3 result(p[0],p[1],p[2]);
  if(!result.allFinite())throw std::invalid_argument("Nonfinite Anchor position");
  return result;
}
void finite(const std::vector<float>& values) {
  for(float v:values)if(!std::isfinite(v))throw std::runtime_error("Nonfinite Anchor tensor");
}
double heading(const Q4& q) {const auto r=q.toRotationMatrix();return std::atan2(r(1,0),r(0,0));}
std::string resource(const std::string& manifest,const char* filename) {
  return (std::filesystem::path(manifest).parent_path()/filename).string();
}
struct Pose {V3 p=V3::Zero();M3 r=M3::Identity();};
struct Link {std::size_t parent=0,joint=0;V3 p=V3::Zero(),axis=V3::UnitX();M3 r=M3::Identity();};
void append(std::vector<float>& out,const V3& p) {for(int i=0;i<3;++i)out.push_back(p[i]);}
void rows(std::vector<float>& out,const M3& r) {
  for(int i=0;i<2;++i)for(int j=0;j<3;++j)out.push_back(r(i,j));
}
}  // namespace

AnchorMotion::AnchorMotion(const std::string& path):motion_(path) {}
void AnchorMotion::reset_anchor() {frame_=0;++generation_;}
void AnchorMotion::advance_anchor() {if(frame_+1<motion_.frames().size())++frame_;}
std::optional<AnchorReferenceWindow> AnchorMotion::sample_anchor() {
  AnchorReferenceWindow result;result.generation=generation_;
  const auto& frames=motion_.frames();
  for(std::size_t i=0;i<4;++i)result.frames[i]=frames[std::min(frame_+i,frames.size()-1)];
  result.previous=frames[frame_?frame_-1:0];return result;
}

struct AnchorPolicy::Impl {
  AnchorReferenceSource& source;
  OnnxModel encoder,decoder;
  Joints defaults{},kp{},kd{},scale{},last{},hold{};
  std::array<std::size_t,29> mapping{};
  std::array<Link,29> links{};
  std::array<std::size_t,5> points{};
  std::array<std::array<float,93>,10> history{};
  std::vector<float> encoder_obs,decoder_obs,motion_token;
  std::vector<Tensor> result;
  Q4 alignment=Q4::Identity();
  std::optional<RootOrientation> safety;
  std::uint64_t generation=0;
  bool paused=true;
  float error_source=1;

  Impl(const std::string& manifest,AnchorReferenceSource& reference,const std::string& selected_error_source)
      :source(reference),
       encoder(resource(manifest,"encoder.onnx"),{{"obs_dict",327}},{{"encoded_tokens",64}},4,true),
       decoder(resource(manifest,"decoder.onnx"),{{"obs_dict",1319}},
         {{"action",29},{"feedback_reconstructed_near",180},{"feedback_selected_near",180},{"feedback_error",144}},4,true) {
    const auto cfg=YAML::LoadFile(manifest);
    if(cfg["contract"].as<std::string>()!="anchor_feedback_v1"||cfg["robot"].as<std::string>()!="g1"||
       cfg["control_hz"].as<int>()!=50||cfg["reference_frame"].as<std::string>()!="relocate"||
       cfg["reference_steps"].as<std::vector<int>>()!=std::vector<int>{0,1,2,3}||
       cfg["history_frames"].as<int>()!=10||cfg["action_clip"].as<float>()!=20)
      throw std::invalid_argument("Unsupported Anchor deployment contract");
    const auto feedback=selected_error_source.empty()?cfg["error_source"].as<std::string>():selected_error_source;
    if(feedback!="reference"&&feedback!="reconstructed")throw std::invalid_argument("Invalid Anchor error source");
    error_source=feedback=="reference"?1.f:0.f;
    const auto& names=joint_names("g1");
    if(cfg["joint_names"].as<std::vector<std::string>>()!=names)
      throw std::invalid_argument("Anchor hardware joint layout changed");
    const auto policy_names=cfg["policy_joint_names"].as<std::vector<std::string>>();
    const auto order=cfg["policy_to_robot"].as<std::vector<std::size_t>>();
    if(order.size()!=29||policy_names.size()!=29||std::set<std::size_t>(order.begin(),order.end()).size()!=29)
      throw std::invalid_argument("Invalid Anchor joint mapping");
    for(std::size_t i=0;i<29;++i) {
      if(order[i]>=29||policy_names[i]!=names[order[i]])throw std::invalid_argument("Anchor named joint mapping mismatch");
      mapping[i]=order[i];
      const auto joint=cfg["joints"][names[i]];
      defaults[i]=joint["default_pos"].as<float>();kp[i]=joint["kp"].as<float>();
      kd[i]=joint["kd"].as<float>();scale[i]=joint["action_scale"].as<float>();
      for(float v:{defaults[i],kp[i],kd[i],scale[i]})if(!std::isfinite(v))throw std::invalid_argument("Nonfinite Anchor motor parameter");
      if(kp[i]<=0||kd[i]<=0||scale[i]<=0)throw std::invalid_argument("Invalid Anchor motor parameter");
    }
    const auto kin=YAML::LoadFile(resource(manifest,"kinematics.yaml"));
    if(kin["root"].as<std::string>()!="pelvis"||kin["links"].size()!=29)
      throw std::invalid_argument("Invalid Anchor FK topology");
    std::map<std::string,std::size_t> ids{{"pelvis",0}};
    std::set<std::size_t> used_joints;
    std::size_t i=0;
    for(const auto& node:kin["links"]) {
      auto& link=links[i];const auto name=node["name"].as<std::string>();
      link.parent=ids.at(node["parent"].as<std::string>());
      if(ids.count(name))throw std::invalid_argument("Duplicate Anchor FK link");
      const auto found=std::find(names.begin(),names.end(),node["joint"].as<std::string>());
      if(found==names.end())throw std::invalid_argument("Unknown Anchor FK joint");
      link.joint=found-names.begin();
      if(!used_joints.insert(link.joint).second)throw std::invalid_argument("Duplicate Anchor FK joint");
      auto v=[&](const char* key) {
        const auto value=node[key].as<std::vector<float>>();
        if(value.size()!=3)throw std::invalid_argument("Invalid Anchor FK vector");
        return vec({value[0],value[1],value[2]});
      };
      link.p=v("position");link.axis=v("axis");
      const auto q=node["quaternion"].as<std::vector<float>>();
      if(q.size()!=4||std::abs(link.axis.norm()-1)>1e-5)throw std::invalid_argument("Invalid Anchor FK rotation");
      link.r=quat({q[0],q[1],q[2],q[3]}).toRotationMatrix();
      ids[name]=++i;
    }
    i=0;
    for(const char* name:{"pelvis","left_wrist_yaw_link","right_wrist_yaw_link","left_ankle_roll_link","right_ankle_roll_link"})
      points[i++]=ids.at(name);
    encoder_obs.reserve(327);decoder_obs.reserve(1319);
  }

  std::array<Pose,30> fk(const Joints& q) const {
    if(q.size()!=29)throw std::invalid_argument("Anchor requires 29 named G1 joints");
    std::array<Pose,30> result;
    for(std::size_t i=0;i<29;++i) {
      const auto& link=links[i];
      if(!std::isfinite(q[link.joint]))throw std::invalid_argument("Nonfinite Anchor joint state");
      result[i+1].p=result[link.parent].p+result[link.parent].r*link.p;
      result[i+1].r=result[link.parent].r*link.r*Eigen::AngleAxisd(q[link.joint],link.axis).toRotationMatrix();
    }
    return result;
  }

  std::array<float,93> observe(const RobotState& state) const {
    if(state.joint_pos.size()!=29||state.joint_vel.size()!=29)throw std::invalid_argument("Anchor state layout mismatch");
    std::array<float,93> out;
    std::copy(state.base_ang_vel_b.begin(),state.base_ang_vel_b.end(),out.begin());
    for(std::size_t i=0;i<29;++i) {
      const auto j=mapping[i];out[3+i]=state.joint_pos[j]-defaults[j];
      out[32+i]=state.joint_vel[j];out[61+i]=last[i];
    }
    const V3 g=quat(state.root_quat_wxyz).conjugate()*V3(0,0,-1);
    for(int i=0;i<3;++i)out[90+i]=g[i];
    for(float v:out)if(!std::isfinite(v))throw std::invalid_argument("Nonfinite Anchor proprioception");
    return out;
  }
  void start(const RobotState& state,const AnchorReferenceWindow& window) {
    alignment=Q4(Eigen::AngleAxisd(heading(quat(state.root_quat_wxyz))-
                                 heading(quat(window.frames[0].root_quat_wxyz)),V3::UnitZ()));
    last.fill(0);history.fill(observe(state));generation=window.generation;
    const Q4 q=alignment*quat(window.frames[0].root_quat_wxyz);
    safety=RootOrientation{float(q.w()),float(q.x()),float(q.y()),float(q.z())};
  }
  void targets(const RobotState& state,const AnchorReferenceWindow& window) {
    const M3 inverse=quat(state.root_quat_wxyz).toRotationMatrix().transpose();
    const V3 anchor=alignment*vec(window.previous.root_pos_w);
    const auto actual=fk(state.joint_pos);
    std::array<std::array<Pose,5>,4> target;
    for(std::size_t f=0;f<4;++f) {
      const auto& frame=window.frames[f];
      const auto ref=fk(frame.joint_pos);
      const M3 rotation=(alignment*quat(frame.root_quat_wxyz)).toRotationMatrix();
      const V3 position=alignment*vec(frame.root_pos_w)-anchor;
      for(std::size_t j=0;j<5;++j) {
        target[f][j].p=inverse*(position+rotation*ref[points[j]].p);
        target[f][j].r=inverse*rotation*ref[points[j]].r;
      }
    }
    encoder_obs.assign(3,0);
    for(const auto& frame:target)for(const auto& p:frame)append(encoder_obs,p.p);
    for(const auto& frame:target)for(std::size_t j=1;j<5;++j)append(encoder_obs,frame[j].p-actual[points[j]].p);
    for(const auto& frame:target)rows(encoder_obs,frame[0].r);
    for(const auto& frame:target)for(std::size_t j=1;j<5;++j)rows(encoder_obs,frame[j].r);
    // Source uses inverse(measured end-effector) * target, in that end-effector's
    // own frame.
    for(const auto& frame:target)for(std::size_t j=1;j<5;++j)rows(encoder_obs,actual[points[j]].r.transpose()*frame[j].r);
    finite(encoder_obs);
    const Q4 q=alignment*quat(window.frames[0].root_quat_wxyz);
    safety=RootOrientation{float(q.w()),float(q.x()),float(q.y()),float(q.z())};
  }
};

AnchorPolicy::AnchorPolicy(const std::string& manifest,AnchorReferenceSource& source,const std::string& error_source)
    :impl_(std::make_unique<Impl>(manifest,source,error_source)) {}
AnchorPolicy::~AnchorPolicy()=default;
const Joints& AnchorPolicy::default_position() const {return impl_->defaults;}
const Joints& AnchorPolicy::kp() const {return impl_->kp;}
const Joints& AnchorPolicy::kd() const {return impl_->kd;}
bool AnchorPolicy::can_enter() {return impl_->source.sample_anchor().has_value();}
void AnchorPolicy::enter(const RobotState& state) {
  auto& p=*impl_;p.source.reset_anchor();p.paused=true;p.hold=state.joint_pos;
  if(const auto window=p.source.sample_anchor())p.start(state,*window);
}
std::optional<Command> AnchorPolicy::step(const RobotState& state,const Axes&) {
  auto& p=*impl_;const auto window=p.source.sample_anchor();
  Command command;command.kp=p.kp;command.kd=p.kd;
  if(!window) {
    if(!p.paused)p.hold=state.joint_pos;
    p.paused=true;command.q_target=p.hold;return command;
  }
  if(p.paused||p.generation!=window->generation)p.start(state,*window);
  p.paused=false;
  std::move(p.history.begin()+1,p.history.end(),p.history.begin());p.history.back()=p.observe(state);
  p.targets(state,*window);
  p.motion_token=p.encoder.run({{"obs_dict",p.encoder_obs}})[0].values;finite(p.motion_token);
  p.decoder_obs=p.motion_token;
  p.decoder_obs.insert(p.decoder_obs.end(),p.encoder_obs.begin()+3,p.encoder_obs.end());
  std::size_t offset=0;
  for(const std::size_t width:{3u,29u,29u,29u,3u}) {
    for(const auto& frame:p.history)p.decoder_obs.insert(p.decoder_obs.end(),frame.begin()+offset,frame.begin()+offset+width);
    offset+=width;
  }
  p.decoder_obs.push_back(p.error_source);finite(p.decoder_obs);
  p.result=p.decoder.run({{"obs_dict",p.decoder_obs}});
  for(const auto& output:p.result)finite(output.values);
  for(std::size_t i=0;i<29;++i) {
    p.last[i]=std::clamp(p.result[0].values[i],-20.f,20.f);
    const auto j=p.mapping[i];command.q_target[j]=p.defaults[j]+p.scale[j]*p.last[i];
  }
  p.hold=command.q_target;p.source.advance_anchor();return command;
}
bool AnchorPolicy::paused() const {return impl_->paused;}
std::optional<RootOrientation> AnchorPolicy::safety_orientation() const {return impl_->safety;}
const std::vector<float>& AnchorPolicy::encoder_input() const {return impl_->encoder_obs;}
const std::vector<float>& AnchorPolicy::decoder_input() const {return impl_->decoder_obs;}
const std::vector<float>& AnchorPolicy::token() const {return impl_->motion_token;}
const std::vector<Tensor>& AnchorPolicy::outputs() const {return impl_->result;}
}  // namespace wbc
