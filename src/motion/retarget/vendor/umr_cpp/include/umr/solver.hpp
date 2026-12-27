#pragma once
#include "umr/smplh.hpp"
#include <memory>
#include <array>
#include <mujoco/mujoco.h>
#include <unordered_map>

namespace umr {
struct Options {
  double damping=.01,smooth=1.,temporal_smooth=.5,step_radius=.4;
  double ground_cost=10.,anchor_cost=5.,contact_threshold=.1,snap_threshold=.005;
  double self_contact_cost=500.,self_contact_threshold=.1;
  double hand_point_cost_scale=1.;
  int iterations=1,initial_iterations=15;
  int max_ground_points=128;
  bool ignore_hand_floor_collision=false;
  bool ignore_hand_ground_contact=false;
  bool flat_ground_constraints=true;
  bool physical_joint_limits=false;
};
struct HybridOptions {
  double joint_velocity=6.,posture_cost=.1;
  double hip_velocity=1.5,hip_max=.6,hip_cost=.5;
  int iterations=1;
};
struct HybridStats {double foot_position_error=0,foot_rotation_error=0,floor_clearance=0;
  double root_position_error=0,root_rotation_error=0,leg_joint_error=0,hip_bend=0;
  std::array<double,3> hip_pivot{};};
struct Problem {
  Eigen::MatrixXd jacobian, inequalities;
  Eigen::VectorXd residual, lower, upper, bounds;
};
// Same damped constrained GN step as upstream, with local-pose L2 trust region.
Eigen::VectorXd conic_step(const Problem &,double damping,double radius);

class Solver {
public:
  Solver(const std::string &model_path,const Assets &,const Options &);
  // fixed_base preserves root and the manifest lower_body_joint_names group.
  std::vector<double> solve(const Surface &,const std::vector<double> &seed,bool reset,
                            const std::vector<double> *fixed_base=nullptr);
  std::vector<double> solve_hybrid(const Surface& human,const std::vector<double>& planner,
      const std::vector<double>& published,const HybridOptions&,HybridStats&,
      const std::vector<double>& entry,double weight,double hip_bend,double entry_bend);
  void set_pose(const std::vector<double> &);
  Problem linearize(const Surface &,bool history) const;
  Points points() const;
  std::vector<double> pose() const;
  double floor_clearance() const;
  bool ignores_hand_floor_collision() const { return opt_.ignore_hand_floor_collision; }
  bool ignores_hand_ground_contact() const { return opt_.ignore_hand_ground_contact; }
  double hand_point_cost_scale() const { return opt_.hand_point_cost_scale; }
  bool flat_ground_constraints() const { return opt_.flat_ground_constraints; }
  double last_cost=0;
  int last_anchor_count=0;
private:
  struct Slot { int geom;Vec position,normal;double point_cost,normal_cost;int part; };
  struct Pair { int a,b,group; };
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model_;
  std::unique_ptr<mjData,decltype(&mj_deleteData)> data_;
  Options opt_;
  std::vector<Slot> slots_;
  std::vector<Pair> nonadjacent_pairs_;
  std::vector<int> fixed_joints_;
  std::vector<int> qi_,vi_,columns_,ground_geoms_;
  std::vector<bool> hand_bodies_;
  std::vector<bool> ground_slots_;
  int floor_=-1;
  std::vector<std::pair<double,double>> limits_;
  std::vector<std::string> parts_;
  std::vector<double> previous_,previous2_;
  std::unordered_map<int,Vec> anchors_;
  void forward();
  Eigen::MatrixXd point_jac(int slot,const Vec &point) const;
};
} // namespace umr
