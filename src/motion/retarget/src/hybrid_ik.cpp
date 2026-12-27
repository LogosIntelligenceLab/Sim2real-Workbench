#include "retarget/hybrid_ik.hpp"
#include <stdexcept>
#include "umr/hip_bend.hpp"
namespace retarget {
std::array<double,3> hip_bend_pivot(const mjModel* model) {
  return umr::hip_bend_pivot(model);
}
double HybridIk::correct(std::vector<double>& pose, const std::vector<std::array<double,2>>& limits,
                         double previous, double requested, double step, double maximum,
                         const std::array<double,3>& pivot) {
  if (pose.size() != joint_count + 7 || limits.size() != joint_count)
    throw std::invalid_argument("Hybrid correction layout mismatch");
  double lo = -maximum, hi = maximum;
  for (auto j : hip_pitch) {
    lo = std::max(lo, pose[j+7] - limits[j][1]);
    hi = std::min(hi, pose[j+7] - limits[j][0]);
  }
  if (lo > hi) throw std::invalid_argument("No feasible hip correction");
  const auto angle = std::clamp(std::clamp(requested, previous-step, previous+step), lo, hi);
  apply_hip_bend(pose, angle, pivot);
  return angle;
}
void apply_hip_bend(std::vector<double>& q,double angle,const std::array<double,3>& pivot){umr::apply_hip_bend(q,angle,pivot);}
}
#ifdef ROBOT_RETARGET_WITH_UMR
#include "umr_human.hpp"
#include "umr/solver.hpp"
#include <Eigen/Geometry>
#include <cmath>
namespace retarget {
namespace {
umr::Options solver_options() {
  umr::Options o;o.physical_joint_limits=true;o.ignore_hand_ground_contact=true;o.ground_cost=0;o.anchor_cost=0;
  return o;
}
double yaw(const Eigen::Quaterniond& q) {const auto r=q.normalized().toRotationMatrix();return std::atan2(r(1,0),r(0,0));}
}
struct HybridIk::Impl {
  umr::Assets assets;
  umr::Solver solver;
  umr::HybridOptions options;
  uint64_t epoch=0,start=0,duration=500000000;
  std::vector<double> entry;double entry_bend=0;
  Impl(const nlohmann::json& c,const nlohmann::json& o)
   :assets(c.at("umr").at("assets")),solver(c.at("umr").at("robot_model"),assets,solver_options()) {
    if(c.value("backend","")!=HybridIk::backend||c.value("robot",std::string(HybridIk::robot))!=HybridIk::robot||assets.manifest.at("robot_joint_names")!=c.at("reference_joint_names"))
      throw std::invalid_argument("Joint IK requires matching G1 UMR assets");
    options.joint_velocity=o.value("joint_velocity_rad_s",6.);
    options.posture_cost=o.value("posture_cost",.1);
    options.hip_velocity=o.value("hip_pitch_velocity_rad_s",1.5);
    options.hip_max=o.value("hip_pitch_max_offset_rad",.6);
    options.hip_cost=o.value("hip_pitch_cost",.5);
    options.iterations=o.value("iterations",1);
    const double seconds=o.value("transition_s",.5);
    for(double x:{options.joint_velocity,options.posture_cost,options.hip_velocity,options.hip_max,options.hip_cost,seconds})
      if(!std::isfinite(x)||x<=0)throw std::invalid_argument("Invalid joint IK option");
    if(options.hip_max>1.||seconds>10||options.iterations<1||options.iterations>15)
      throw std::invalid_argument("Joint IK configuration outside supported bounds");
    duration=seconds*1e9;
  }
};
HybridIk::HybridIk(const nlohmann::json& c,const nlohmann::json& o):impl_(std::make_unique<Impl>(c,o)){}
HybridIk::~HybridIk()=default;
HybridResult HybridIk::solve(const std::vector<double>& planned,const std::vector<double>& published,
    const UmrTargets* human,uint64_t epoch,uint64_t now,double hip_bend) {
  if(planned.size()!=36||published.size()!=36)throw std::invalid_argument("Joint IK requires G1 qpos36");
  auto& m=*impl_;
  if(m.epoch!=epoch||m.entry.empty()){m.epoch=epoch;m.start=now;m.entry=published;m.entry_bend=human?hip_bend:0.;}
  const double u=now>=m.start?std::min(1.,double(now-m.start)/m.duration):0.;
  const double weight=u*u*u*(10+u*(-15+6*u));
  // Heading alignment preserves pelvis tilt. Null human means all targets
  // come from robot FK, used when transitioning back to pure Planner.
  umr::Surface source;
  if(human){
    const Eigen::Quaterniond root(planned[3],planned[4],planned[5],planned[6]);
    const auto rotation=Eigen::AngleAxisd(yaw(root)-yaw(human->root),Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d origin=human->surface.joints.row(0).transpose(),anchor(planned[0],planned[1],planned[2]);
    source=human->surface;
    for(int i=0;i<source.points.rows();++i){source.points.row(i)=(anchor+rotation*(source.points.row(i).transpose()-origin)).transpose();source.normals.row(i)=(rotation*source.normals.row(i).transpose()).transpose();}
  }
  umr::HybridStats stats;HybridResult result;
  result.qpos=m.solver.solve_hybrid(source,planned,published,m.options,stats,m.entry,weight,human?hip_bend:0.,m.entry_bend);
  result.foot_position_error=stats.foot_position_error;result.foot_rotation_error=stats.foot_rotation_error;
  result.floor_clearance=stats.floor_clearance;result.weight=weight;
  result.root_position_error=stats.root_position_error;result.root_rotation_error=stats.root_rotation_error;result.leg_joint_error=stats.leg_joint_error;result.hip_bend=stats.hip_bend;result.hip_pivot=stats.hip_pivot;return result;
}
}
#else
namespace retarget {
struct HybridIk::Impl {};
HybridIk::HybridIk(const nlohmann::json&,const nlohmann::json&){throw std::invalid_argument("Joint IK requires ROBOT_RETARGET_WITH_UMR=ON");}
HybridIk::~HybridIk()=default;
HybridResult HybridIk::solve(const std::vector<double>&,const std::vector<double>&,const UmrTargets*,uint64_t,uint64_t,double){throw std::runtime_error("UMR unavailable");}
}
#endif
