#pragma once
#include <Eigen/Geometry>
#include <array>
#include <vector>
#include <stdexcept>
#include <mujoco/mujoco.h>

namespace umr {
// G1's two pitch hinges share a pelvis-local Y axis. Rotate the pelvis about
// that axis and counter-rotate both hips: every downstream leg frame is fixed.
inline std::array<double,3> hip_bend_pivot(const mjModel* m) {
  Eigen::Vector3d centers[2];int parent=-1;
  const char* names[]={"left_hip_pitch_joint","right_hip_pitch_joint"};
  for(int i=0;i<2;++i) {
    const int j=mj_name2id(m,mjOBJ_JOINT,names[i]);
    if(j<0)throw std::invalid_argument("Hip bend requires G1 pitch hinges");
    const int b=m->jnt_bodyid[j],p=m->body_parentid[b];
    const Eigen::Quaterniond rotation(m->body_quat[4*b],m->body_quat[4*b+1],m->body_quat[4*b+2],m->body_quat[4*b+3]);
    if(m->jnt_type[j]!=mjJNT_HINGE||m->jnt_qposadr[j]!=7+6*i||
       std::abs(m->qpos0[m->jnt_qposadr[j]])>1e-12||
       rotation.angularDistance(Eigen::Quaterniond::Identity())>1e-12||
       (Eigen::Map<const Eigen::Vector3d>(m->jnt_axis+3*j)-Eigen::Vector3d::UnitY()).norm()>1e-12||
       (i&&p!=parent)||m->body_jntnum[p]!=1||m->jnt_type[m->body_jntadr[p]]!=mjJNT_FREE)
      throw std::invalid_argument("Hip bend requires coaxial G1 pitch hinges directly below the free pelvis");
    centers[i]=Eigen::Map<const Eigen::Vector3d>(m->body_pos+3*b)+Eigen::Map<const Eigen::Vector3d>(m->jnt_pos+3*j);parent=p;
  }
  if(std::abs(centers[0].x()-centers[1].x())+std::abs(centers[0].z()-centers[1].z())>1e-12)
    throw std::invalid_argument("Hip pitch axes are not coaxial");
  const Eigen::Vector3d center=.5*(centers[0]+centers[1]);return {center.x(),center.y(),center.z()};
}
inline void apply_hip_bend(std::vector<double>& q,double angle,const std::array<double,3>& pivot) {
  if(q.size()!=36||!std::isfinite(angle))throw std::invalid_argument("Hip bend requires finite G1 qpos36");
  if(angle==0.)return;
  const Eigen::Quaterniond before(q[3],q[4],q[5],q[6]);
  const Eigen::Quaterniond after=before.normalized()*Eigen::Quaterniond(Eigen::AngleAxisd(angle,Eigen::Vector3d::UnitY()));
  const Eigen::Vector3d center(pivot[0],pivot[1],pivot[2]);
  const Eigen::Vector3d translation=before.normalized()*center-after*center;
  for(int i=0;i<3;++i)q[i]+=translation[i];
  q[3]=after.w();q[4]=after.x();q[5]=after.y();q[6]=after.z();q[7]-=angle;q[13]-=angle;
}
}
