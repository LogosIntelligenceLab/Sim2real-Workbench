#include "wbc/scalebfm.hpp"
#include "wbc/joint_layout.hpp"
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <set>
#include <stdexcept>

namespace wbc {
namespace {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;
struct Pose { Vec p=Vec::Zero(); Mat r=Mat::Identity(); };
struct Link { std::size_t parent,joint; Vec offset,axis; Mat rotation; };

Vec vec(const std::array<float,3>& a) { return Vec(a[0],a[1],a[2]); }
Mat rotation(const RootOrientation& a) {
  Quat q(a[0],a[1],a[2],a[3]);
  if(!q.coeffs().allFinite()||q.norm()<1e-8)throw std::invalid_argument("Invalid ScaleBFM orientation");
  return q.normalized().toRotationMatrix();
}
double yaw(const Mat& r) { return std::atan2(r(1,0),r(0,0)); }
void put(std::vector<float>& out, std::size_t i, const Vec& v) {
  for(int j=0;j<3;++j)out[i+j]=static_cast<float>(v[j]);
}
void tan_norm(std::vector<float>& out, std::size_t i, const Mat& r) {
  put(out,i,r.col(0));
  put(out,i+3,r.col(2));
}
void finite(const std::vector<float>& v) {
  for(float x:v)if(!std::isfinite(x))throw std::runtime_error("Nonfinite ScaleBFM inference");
}
}  // namespace

struct ScaleBFMPolicy::Impl {
  Sample sample;
  OnnxModel model;
  Joints defaults{},kp{},kd{},hold{};
  std::array<std::size_t,29> robot{};
  std::array<std::size_t,14> selected{};
  std::vector<Link> links;
  std::vector<Tensor> inputs{{"proprio",std::vector<float>(192)},{"actions",std::vector<float>(87)},
                             {"goals",std::vector<float>(1518)}};
  Mat align=Mat::Identity();
  std::optional<RootOrientation> safety;
  std::uint64_t generation=0;
  bool paused=true;

  Impl(const std::string& path,Sample source)
      : sample(std::move(source)),
        model((std::filesystem::path(path).parent_path()/"policy.onnx").string(),
              {{"proprio",192},{"actions",87},{"goals",1518}},{{"target",29},{"action",29}}) {
    const auto cfg=YAML::LoadFile(path);
    const auto& names=joint_names("g1");
    const auto contract=cfg["contract"].as<std::string>();
    if((contract!="scalebfm_m_22200_mode7" && contract!="scalebfm_xl_22200_mode7") ||
       cfg["links"].size()!=29||
       cfg["joint_names"].size()!=29)throw std::invalid_argument("Invalid ScaleBFM release");
    std::set<std::string> unique;
    for(std::size_t i=0;i<29;++i) {
      const auto name=cfg["joint_names"][i].as<std::string>();
      auto it=std::find(names.begin(),names.end(),name);
      if(it==names.end()||!unique.insert(name).second)throw std::invalid_argument("Invalid ScaleBFM joint");
      const auto j=robot[i]=it-names.begin();
      defaults[j]=cfg["default_pos"][i].as<float>();
      kp[j]=cfg["kp"][i].as<float>(); kd[j]=cfg["kd"][i].as<float>();
      if(!std::isfinite(defaults[j])||!std::isfinite(kp[j])||!std::isfinite(kd[j])||kp[j]<=0||kd[j]<=0)
        throw std::invalid_argument("Invalid ScaleBFM PD parameters");
    }
    for(const auto& node:cfg["links"]) {
      const auto parent=node["parent"].as<std::size_t>();
      const Vec axis=vec(node["axis"].as<std::array<float,3>>());
      const Vec p=vec(node["position"].as<std::array<float,3>>());
      if(parent>links.size()||!p.allFinite()||!axis.allFinite()||std::abs(axis.norm()-1)>1e-5)
        throw std::invalid_argument("Invalid ScaleBFM kinematics");
      links.push_back({parent,robot.at(node["joint"].as<std::size_t>()),p,axis,
                       rotation(node["rotation"].as<RootOrientation>())});
    }
    selected=cfg["selected"].as<decltype(selected)>();
    for(auto i:selected)if(i>links.size())throw std::invalid_argument("Invalid ScaleBFM body");
  }

  std::array<Pose,30> fk(const Joints& q,Pose base) const {
    if(q.size()!=29)throw std::invalid_argument("ScaleBFM requires 29 joints");
    std::array<Pose,30> body;
    body[0]=base;
    for(std::size_t i=0;i<links.size();++i) {
      const auto& l=links[i];
      const auto& parent=body[l.parent];
      body[i+1].p=parent.p+parent.r*l.offset;
      body[i+1].r=parent.r*l.rotation*Eigen::AngleAxisd(q[l.joint],l.axis);
    }
    return body;
  }

  void observe(const RobotState& state,const ScaleBFMWindow& window) {
    const Mat actual=rotation(state.root_quat_wxyz);
    const auto& first=window.frames.front();
    auto& prop=inputs[0].values;
    auto& actions=inputs[1].values;
    auto& goal=inputs[2].values;
    if(state.joint_pos.size()!=29||state.joint_vel.size()!=29)
      throw std::invalid_argument("ScaleBFM requires G1 feedback");
    const bool reset=paused||generation!=window.generation;
    if(reset) {
      generation=window.generation;
      align=Eigen::AngleAxisd(yaw(actual)-yaw(rotation(first.root_quat_wxyz)),Vec::UnitZ());
      std::fill(actions.begin(),actions.end(),0.f);
    }
    // ScaleBridge history is oldest first. Refill from feedback on every new segment.
    std::move(prop.begin()+64,prop.end(),prop.begin());
    put(prop,128,-actual.row(2).transpose());
    put(prop,131,vec(state.base_ang_vel_b));
    for(std::size_t i=0;i<29;++i) {
      const auto j=robot[i];
      prop[134+i]=state.joint_pos[j]-defaults[j];
      prop[163+i]=state.joint_vel[j]*.05f;
    }
    if(reset)for(int i:{0,64})std::copy_n(prop.begin()+128,64,prop.begin()+i);

    // Mode 7 with reference forcing uses the current reference pelvis as origin.
    // All future targets share the measured pelvis axes at this control step.
    const auto measured=fk(state.joint_pos,{});
    const Mat local=actual.transpose()*align;
    const Quat q(align*rotation(first.root_quat_wxyz));
    safety=RootOrientation{float(q.w()),float(q.x()),float(q.y()),float(q.z())};
    for(std::size_t k=0;k<6;++k) {
      const auto& ref=window.frames[k];
      const auto future=fk(ref.joint_pos,{local*(vec(ref.root_pos_w)-vec(first.root_pos_w)),
                                          local*rotation(ref.root_quat_wxyz)});
      const auto row=253*k;
      for(std::size_t i=0;i<selected.size();++i) {
        const auto& target=future[selected[i]];
        const auto& body=measured[selected[i]];
        put(goal,row+3*i,target.p);
        put(goal,row+42+3*i,target.p-body.p);
        tan_norm(goal,row+84+6*i,target.r);
        tan_norm(goal,row+168+6*i,target.r*body.r.transpose());
      }
      goal[row+252]=static_cast<float>(k);
    }
  }
};

ScaleBFMPolicy::ScaleBFMPolicy(const std::string& path,Sample sample)
    :impl_(std::make_unique<Impl>(path,std::move(sample))) {}
ScaleBFMPolicy::~ScaleBFMPolicy()=default;
const Joints& ScaleBFMPolicy::default_position() const {return impl_->defaults;}
const Joints& ScaleBFMPolicy::kp() const {return impl_->kp;}
const Joints& ScaleBFMPolicy::kd() const {return impl_->kd;}
bool ScaleBFMPolicy::can_enter() {return impl_->sample().has_value();}
bool ScaleBFMPolicy::paused() const {return impl_->paused;}
std::optional<RootOrientation> ScaleBFMPolicy::safety_orientation() const {return impl_->safety;}
void ScaleBFMPolicy::enter(const RobotState& state) {
  impl_->paused=true;
  impl_->hold=state.joint_pos;
  impl_->safety.reset();
}
std::optional<Command> ScaleBFMPolicy::step(const RobotState& state,const Axes&) {
  auto& p=*impl_;
  Command cmd;
  cmd.kp=p.kp;cmd.kd=p.kd;
  const auto window=p.sample();
  if(!window) {
    if(!p.paused)p.hold=state.joint_pos;
    p.paused=true;
    cmd.q_target=p.hold;
    return cmd;
  }
  p.observe(state,*window);
  for(const auto& in:p.inputs)finite(in.values);
  const auto out=p.model.run(p.inputs);
  for(const auto& tensor:out)finite(tensor.values);
  for(std::size_t i=0;i<29;++i)cmd.q_target[p.robot[i]]=out[0].values[i];
  auto& actions=p.inputs[1].values;
  std::move(actions.begin()+29,actions.end(),actions.begin());
  std::copy_n(out[1].values.begin(),29,actions.begin()+58);
  p.paused=false;
  return cmd;
}
}  // namespace wbc
