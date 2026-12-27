#pragma once
#include "reference/history.hpp"
#include <Eigen/Geometry>
#include <cmath>

namespace reference {
// Retarget solves against a horizontal ground plane. Only XY and heading may
// change between its calibrated frame and the shared publication frame.
class HeadingAlignment {
 public:
  void anchor(const Pose& from, const Pose& to) {
    source_={from.position[0],from.position[1],0};
    target_={to.position[0],to.position[1],0};
    rotation_=Eigen::AngleAxisd(yaw(to)-yaw(from),Eigen::Vector3d::UnitZ());
  }
  Pose apply(Pose p) const {
    const Eigen::Vector3d point(p.position[0],p.position[1],p.position[2]);
    const Eigen::Vector3d aligned=target_+rotation_*(point-source_);
    const auto q=rotation_*Eigen::Quaterniond(p.orientation[0],p.orientation[1],p.orientation[2],p.orientation[3]).normalized();
    p.position={float(aligned.x()),float(aligned.y()),float(aligned.z())};
    p.orientation={float(q.w()),float(q.x()),float(q.y()),float(q.z())};
    return p;
  }
 private:
  static double yaw(const Pose& p) {
    const auto q=Eigen::Quaterniond(p.orientation[0],p.orientation[1],p.orientation[2],p.orientation[3]).normalized();
    return std::atan2(2*(q.w()*q.z()+q.x()*q.y()),1-2*(q.y()*q.y()+q.z()*q.z()));
  }
  Eigen::Quaterniond rotation_=Eigen::Quaterniond::Identity();
  Eigen::Vector3d source_=Eigen::Vector3d::Zero(),target_=Eigen::Vector3d::Zero();
};
}
