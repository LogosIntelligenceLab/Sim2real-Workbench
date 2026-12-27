#include "simulator/core.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace simulator {
Core::Core(const std::string& path, bool with_hands, const std::string& robot)
    : Core(path, with_hands ? robot::description::body_layout(robot)
                           : robot::description::assembly_layout(robot, "none")) {
  if (with_hands && !layout_.hand_assembly)
    throw std::invalid_argument("Robot has no default hand assembly");
}

Core::Core(const std::string& path, const robot::description::BodyLayout& layout)
    : layout_(layout), hands_(robot::description::hand_layout(layout)) {
  for (auto* values : {&command_.q, &command_.dq, &command_.tau, &command_.kp, &command_.kd})
    values->resize(layout_.size());
  qpos_.resize(layout_.size());dof_.resize(layout_.size());actuator_.resize(layout_.size());
  char error[1024]{};
  model_.reset(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
  if (!model_) throw std::runtime_error(std::string("MuJoCo model: ") + error);
  data_.reset(mj_makeData(model_.get()));
  if (!data_) throw std::runtime_error("MuJoCo data allocation failed");
  model_->opt.timestep = 0.005;
  model_->opt.integrator = mjINT_IMPLICITFAST;
  model_->vis.global.offwidth=640;
  model_->vis.global.offheight=480;
  model_->vis.quality.shadowsize=std::min(model_->vis.quality.shadowsize,2048);
  model_->vis.quality.offsamples=std::min(model_->vis.quality.offsamples,2);
  for (size_t i=0; i<layout_.size(); ++i) {
    const auto& name=layout_.joints[i];
    const int joint=mj_name2id(model_.get(),mjOBJ_JOINT,name.c_str());
    const int actuator=mj_name2id(model_.get(),mjOBJ_ACTUATOR,name.c_str());
    if (joint<0 || actuator<0 || model_->jnt_type[joint]!=mjJNT_HINGE ||
        model_->actuator_trntype[actuator]!=mjTRN_JOINT || model_->actuator_trnid[2*actuator]!=joint)
      throw std::runtime_error("missing simulator joint/actuator: "+name);
    qpos_[i]=model_->jnt_qposadr[joint];dof_[i]=model_->jnt_dofadr[joint];actuator_[i]=actuator;
    // All policies use the shared robot asset's inertia and effort limits.
    // Expose commanded PD derivatives to MuJoCo instead of sampling damping
    // explicitly at 200 Hz, which destabilizes the small wrist inertia.
    model_->actuator_ctrllimited[actuator]=0;
    model_->actuator_gaintype[actuator]=mjGAIN_FIXED;
    model_->actuator_gainprm[mjNGAIN*actuator]=1;
    model_->actuator_biastype[actuator]=mjBIAS_AFFINE;
    std::fill_n(model_->actuator_biasprm+mjNBIAS*actuator,mjNBIAS,0.);
  }
  const int root=mj_name2id(model_.get(),mjOBJ_JOINT,layout_.root_joint.c_str());
  if (root<0 || model_->jnt_type[root]!=mjJNT_FREE) throw std::runtime_error("missing free joint: " + layout_.root_joint);
  root_qpos_=model_->jnt_qposadr[root];root_dof_=model_->jnt_dofadr[root];
  // Match the Python G1 simulator's default elastic support. It is applied to
  // the torso before every MuJoCo step, including steps without a WBC command.
  elastic_band_body_=mj_name2id(model_.get(),mjOBJ_BODY,layout_.support_body.c_str());
  if(elastic_band_body_<0)throw std::runtime_error("missing elastic band attachment: " + layout_.support_body);
  std::vector<int> mapped=actuator_;
  for (size_t side=0; side<hands_.sides.size(); ++side) {
    const auto& hand=hands_.sides[side];
    for (size_t i=0; i<hand.joints.size(); ++i) {
      const auto& name=hand.joints[i];
      const int joint=mj_name2id(model_.get(),mjOBJ_JOINT,name.c_str());
      const int actuator=mj_name2id(model_.get(),mjOBJ_ACTUATOR,name.c_str());
      if (joint<0 || actuator<0 || model_->jnt_type[joint]!=mjJNT_HINGE ||
          model_->actuator_trntype[actuator]!=mjTRN_JOINT ||
          model_->actuator_trnid[2*actuator]!=joint ||
          std::find(mapped.begin(),mapped.end(),actuator)!=mapped.end())
        throw std::runtime_error("Missing or mismatched hand joint/actuator: "+name);
      // A target is a joint angle, never raw torque or a gear-scaled motor position.
      const auto* bias=model_->actuator_biasprm+mjNBIAS*actuator;
      const auto gain=model_->actuator_gainprm[mjNGAIN*actuator];
      if (model_->actuator_gear[6*actuator]!=1 || model_->actuator_biastype[actuator]!=mjBIAS_AFFINE ||
          model_->actuator_gaintype[actuator]!=mjGAIN_FIXED || gain<=0 || bias[0]!=0 || bias[1]!=-gain)
        throw std::runtime_error("Hand actuator requires a joint position servo: "+name);
      const auto outside=[&](const mjtNum* range) {
        return hand.lower[i]<static_cast<float>(range[0]) || hand.upper[i]>static_cast<float>(range[1]);
      };
      if ((model_->jnt_limited[joint] && outside(model_->jnt_range+2*joint)) ||
          (model_->actuator_ctrllimited[actuator] && outside(model_->actuator_ctrlrange+2*actuator)))
        throw std::runtime_error("Hand layout exceeds simulator limits: "+name);
      hand_qpos_[side].push_back(model_->jnt_qposadr[joint]);
      hand_dof_[side].push_back(model_->jnt_dofadr[joint]);
      hand_actuator_[side].push_back(actuator);
      mapped.push_back(actuator);
      model_->actuator_ctrllimited[actuator]=1;
      model_->actuator_ctrlrange[2*actuator]=hand.lower[i];
      model_->actuator_ctrlrange[2*actuator+1]=hand.upper[i];
    }
  }
  reset_hand_state();
  mj_forward(model_.get(),data_.get());
}
Core::~Core()=default;

void Core::set_command(const Command& value, uint64_t received_mono_ns) {
  if(value.q.size()!=layout_.size() || value.dq.size()!=layout_.size() || value.tau.size()!=layout_.size() || value.kp.size()!=layout_.size() || value.kd.size()!=layout_.size())throw std::invalid_argument("Simulator command joint layout mismatch");
  for(const auto* array:{&value.q,&value.dq,&value.tau,&value.kp,&value.kd})
    for(float x:*array) if(!std::isfinite(x)) throw std::invalid_argument("nonfinite simulator command");
  command_=value;command_received_ns_=received_mono_ns;has_command_=true;
}
void Core::clear_command() { has_command_=false;command_received_ns_=0; }
void Core::set_hand_command(size_t side,const HandArray& positions,uint64_t received_ns) {
  const auto& hand=hands_.sides.at(side);
  if (hand.joints.empty() || positions.size()!=hand.joints.size())
    throw std::invalid_argument("Invalid hand side or target length");
  for(size_t i=0;i<positions.size();++i)
    if(!std::isfinite(positions[i]) || positions[i]<hand.lower[i]-hand.tolerance ||
       positions[i]>hand.upper[i]+hand.tolerance)
      throw std::invalid_argument("Invalid hand target");
  for(size_t i=0;i<positions.size();++i)
    hand_command_[side][i]=std::clamp(positions[i],hand.lower[i],hand.upper[i]);
  hand_received_ns_[side]=received_ns;
  hand_hold_valid_[side]=false;
}
HandArray Core::hand_position(size_t side) const {
  const auto& indices=hand_qpos_.at(side);
  if (indices.empty()) throw std::logic_error("No hand on this side");
  HandArray result(indices.size());
  for(size_t i=0;i<indices.size();++i)result[i]=data_->qpos[indices[i]];
  return result;
}
HandArray Core::hand_velocity(size_t side) const {
  const auto& indices=hand_dof_.at(side);
  if (indices.empty()) throw std::logic_error("No hand on this side");
  HandArray result(indices.size());
  for(size_t i=0;i<indices.size();++i)result[i]=data_->qvel[indices[i]];
  return result;
}
void Core::reset_hand_state() {
  hand_received_ns_={};
  hand_hold_valid_={};
  for(size_t side=0;side<hands_.sides.size();++side) {
    const auto& rest=hands_.sides[side].rest;
    hand_command_[side]=rest;
    for(size_t i=0;i<rest.size();++i) {
      data_->qpos[hand_qpos_[side][i]]=rest[i];
      data_->qvel[hand_dof_[side][i]]=0;
      data_->ctrl[hand_actuator_[side][i]]=rest[i];
    }
  }
  for(int i=0;i<model_->neq;++i)if(model_->eq_type[i]==mjEQ_JOINT) {
    const int child=model_->eq_obj1id[i],parent=model_->eq_obj2id[i];
    if(child<0||parent<0)continue;
    for(size_t side=0;side<hands_.sides.size();++side)for(size_t j=0;j<hand_actuator_[side].size();++j)
      if(parent==model_->actuator_trnid[2*hand_actuator_[side][j]]) {
        const mjtNum* c=&model_->eq_data[mjNEQDATA*i];
        const auto qpos=model_->jnt_qposadr[child];
        const auto idx=hand_qpos_[side][j];
        const auto x=data_->qpos[idx]-model_->qpos0[idx];
        data_->qpos[qpos]=model_->qpos0[qpos]+c[0]+x*(c[1]+x*(c[2]+x*(c[3]+x*c[4])));
      }
  }
}
void Core::reset() {
  clear_command();mj_resetData(model_.get(),data_.get());
  reset_hand_state();
  mj_forward(model_.get(),data_.get());++reset_count_;
}
void Core::set_elastic_band(bool enabled,double length) {
  if(!std::isfinite(length)||length<0||length>2)
    throw std::invalid_argument("invalid elastic band length");
  elastic_band_enabled_=enabled;elastic_band_length_=length;
  if(!enabled)std::fill_n(data_->xfrc_applied+6*elastic_band_body_,6,0.);
}
void Core::step(uint64_t now_ns) {
  const bool fresh=has_command_ && now_ns>=command_received_ns_ && now_ns-command_received_ns_<=500'000'000ULL;
  for(size_t i=0;i<layout_.size();++i) {
    const int a=actuator_[i];
    const double kp=fresh?command_.kp[i]:0, kd=fresh?command_.kd[i]:0;
    model_->actuator_biasprm[mjNBIAS*a+1]=-kp;
    model_->actuator_biasprm[mjNBIAS*a+2]=-kd;
    // Limit the resulting PD torque, not the position-dependent excitation.
    data_->ctrl[a]=fresh?command_.tau[i]+kp*command_.q[i]+kd*command_.dq[i]:0;
  }
  for(size_t side=0;side<hands_.sides.size();++side) {
    const auto& hand=hands_.sides[side];
    if (hand.joints.empty()) continue;
    const bool fresh=hand_received_ns_[side]&&now_ns>=hand_received_ns_[side]&&
      now_ns-hand_received_ns_[side]<=300'000'000ULL;
    if(!fresh&&!hand_hold_valid_[side]) {
      for (size_t i=0;i<hand.joints.size();++i)
        hand_command_[side][i]=std::clamp(static_cast<float>(data_->qpos[hand_qpos_[side][i]]),
                                          hand.lower[i],hand.upper[i]);
      hand_hold_valid_[side]=true;
    }
    for(size_t i=0;i<hand.joints.size();++i)
      data_->ctrl[hand_actuator_[side][i]]=hand_command_[side][i];
  }
  auto* applied=data_->xfrc_applied+6*elastic_band_body_;
  std::fill_n(applied,6,0.);
  if(elastic_band_enabled_) {
    constexpr double stiffness=200.,damping=100.;
    const double* position=data_->xpos+3*elastic_band_body_;
    const double delta[3]={-position[0],-position[1],layout_.support_height-position[2]};
    const double distance=std::sqrt(delta[0]*delta[0]+delta[1]*delta[1]+delta[2]*delta[2]);
    if(distance>1e-12) {
      const double* velocity=data_->cvel+6*elastic_band_body_+3;
      const double along=(velocity[0]*delta[0]+velocity[1]*delta[1]+velocity[2]*delta[2])/distance;
      const double force=stiffness*(distance-elastic_band_length_)-damping*along;
      for(int axis=0;axis<3;++axis)applied[axis]=force*delta[axis]/distance;
    }
  }
  const auto previous_time = data_->time;
  mj_step(model_.get(),data_.get());
  // MuJoCo can silently reset a numerically unstable assembly and restart
  // its clock. Do not publish that state under the current stream ID.
  if (!std::isfinite(data_->time) || data_->time <= previous_time ||
      data_->warning[mjWARN_BADQPOS].number || data_->warning[mjWARN_BADQVEL].number ||
      data_->warning[mjWARN_BADQACC].number || data_->warning[mjWARN_BADCTRL].number)
    throw std::runtime_error("Unstable MuJoCo model or nonfinite simulation state");
}
void Core::snapshot(Snapshot& s) const {
  s.q.resize(layout_.size());s.dq.resize(layout_.size());s.torque.resize(layout_.size());s.sim_time=data_->time;s.reset_count=reset_count_;
  for(size_t i=0;i<layout_.size();++i) {
    s.q[i]=static_cast<float>(data_->qpos[qpos_[i]]);
    s.dq[i]=static_cast<float>(data_->qvel[dof_[i]]);
    s.torque[i]=static_cast<float>(data_->actuator_force[actuator_[i]]);
  }
  for(int i=0;i<3;++i){s.root_position[i]=data_->qpos[root_qpos_+i];s.root_velocity_w[i]=data_->qvel[root_dof_+i];}
  for(int i=0;i<4;++i)s.root_quat[i]=static_cast<float>(data_->qpos[root_qpos_+3+i]);
  for(int i=0;i<3;++i)s.root_gyro[i]=static_cast<float>(data_->qvel[root_dof_+3+i]);
}
}  // namespace simulator
