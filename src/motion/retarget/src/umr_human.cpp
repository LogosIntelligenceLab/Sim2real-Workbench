#include "umr_human.hpp"
#include <cmath>
namespace retarget {
namespace {
Eigen::Quaterniond rotation(const InputPose& p) {const auto& q=p.quaternion_xyzw;return Eigen::Quaterniond(q[3],q[0],q[1],q[2]).normalized();}
umr::Vec position(const InputPose& p) {return Eigen::Map<const umr::Vec>(p.position.data());}
}
UmrHuman::UmrHuman(const nlohmann::json& c,const umr::Assets& assets)
 :assets_(assets),human_(assets,c.at("umr").value("template_arm_scale",1.)),
 source_arm_positions_(c.at("umr").value("source_arm_positions",false)),
 source_arm_reach_scale_(c.at("umr").value("source_arm_reach_scale",1.)) {
 if(!std::isfinite(source_arm_reach_scale_)||source_arm_reach_scale_<1||source_arm_reach_scale_>1.5||(!source_arm_positions_&&source_arm_reach_scale_!=1.))
   throw std::invalid_argument("Invalid UMR source arm reach scale");
 robot_scale_=assets.manifest.at("robot_height_m").get<double>()/assets.manifest.at("template_height_m").get<double>();
}
std::shared_ptr<const UmrTargets> UmrHuman::prepare(const InputFrame& frame) {
  // Same SDK joint-axis basis used by the independently tested SONIC adapter.
  // A common world heading premultiplies every global rotation and cancels in
  // local rotations. This is fixed calibration, never a first-frame T-pose fit.
  static const std::array<int,22> parents={-1,0,0,0,1,2,3,4,5,6,7,8,9,9,9,12,13,14,16,17,18,19};
  const Eigen::Quaterniond basis(0,0,1,0);
  umr::Rotations local;
  for (auto &r:local) r.setIdentity();
  std::array<Eigen::Quaterniond,22> global;
  for (int i=0;i<22;++i) global[i]=rotation(frame.body[i])*basis;
  local[0]=global[0].toRotationMatrix();
  for (int i=1;i<22;++i) local[i]=(global[parents[i]].conjugate()*global[i]).normalized().toRotationMatrix();
  if (stream_!=frame.stream_id) {leg_scale_=0;stream_=frame.stream_id;}
  bool calibration=leg_scale_==0;
  if (calibration) {
    double leg=0;
    for (const auto chain: {std::array<int,3>{1,4,7},std::array<int,3>{2,5,8}})
      leg+=(position(frame.body[chain[0]])-position(frame.body[chain[1]])).norm()+
           (position(frame.body[chain[1]])-position(frame.body[chain[2]])).norm();
    leg*=.5;
    if (!std::isfinite(leg) || leg<.35 || leg>1.5) throw std::runtime_error("Invalid PICO leg-length calibration");
    leg_scale_=assets_.manifest.at("template_leg_length_m").get<double>()/leg;
    auto initial=human_.pose(local,position(frame.body[0])*leg_scale_);
    ground_offset_=human_.foot_bottom(initial);
  }
  umr::Vec root=position(frame.body[0])*leg_scale_;root.z()-=ground_offset_;
  umr::Points arms(6,3);
  if (source_arm_positions_) {
    for (int i=0;i<6;++i) {
      arms.row(i)=(position(frame.body[16+i])*leg_scale_).transpose();
      arms(i,2)-=ground_offset_;
    }
  }
  umr::Rotations fitted_global;
  auto surface=human_.pose(local,root,source_arm_positions_?&arms:nullptr,&fitted_global,source_arm_reach_scale_);
  surface.vertices*=robot_scale_;surface.joints*=robot_scale_;surface.points*=robot_scale_;
  umr::Mat3 smpl_to_robot;smpl_to_robot<<0,0,1,1,0,0,0,1,0;
  Eigen::Quaterniond robot_root(global[0]*Eigen::Quaterniond(smpl_to_robot).conjugate());
  auto target=std::make_shared<UmrTargets>();
  target->surface=std::move(surface);target->global=fitted_global;target->root=robot_root;
  target->reset=frame.reset||calibration;target->timestamp_ns=frame.sample_time_ns;
  return target;
}
}
