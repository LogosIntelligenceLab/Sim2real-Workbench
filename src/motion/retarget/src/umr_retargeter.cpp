#include "umr_retargeter.hpp"
#include "retarget/core.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace retarget {
namespace {
umr::Options options(const nlohmann::json &config) {
  auto c=config.at("umr");umr::Options o;
  o.damping=c.value("damping",o.damping);o.smooth=c.value("smooth_cost",o.smooth);
  o.temporal_smooth=c.value("temporal_smooth_cost",o.temporal_smooth);
  o.step_radius=c.value("global_step_size",o.step_radius);
  o.ground_cost=c.value("ground_contact_map_cost",o.ground_cost);
  o.anchor_cost=c.value("ground_contact_anchor_cost",o.anchor_cost);
  o.self_contact_cost=c.value("self_contact_map_cost",o.self_contact_cost);
  o.hand_point_cost_scale=c.value("hand_point_cost_scale",o.hand_point_cost_scale);
  o.iterations=c.value("iters",o.iterations);o.initial_iterations=c.value("pose_init_iters",o.initial_iterations);
  o.max_ground_points=c.value("ground_contact_map_max_points",o.max_ground_points);
  o.ignore_hand_floor_collision=c.value("ignore_hand_floor_collision",false);
  o.ignore_hand_ground_contact=c.value("ignore_hand_ground_contact",false);
  o.flat_ground_constraints=c.value("flat_ground_constraints",true);
  if (o.iterations<1 || o.initial_iterations<1 || o.damping<=0 || o.step_radius<=0 ||
      o.smooth<0 || o.temporal_smooth<0 || o.ground_cost<0 || o.anchor_cost<0 || o.self_contact_cost<0)
    throw std::invalid_argument("Invalid UMR solver settings");
  return o;
}

}
UmrRetargeter::UmrRetargeter(const nlohmann::json &c)
    :assets_(c.at("umr").at("assets")),human_(c,assets_),
     solver_(c.at("umr").at("robot_model"),assets_,options(c)),
     source_arm_positions_(c.at("umr").value("source_arm_positions",false)),
     source_arm_reach_scale_(c.at("umr").value("source_arm_reach_scale",1.)),
     defaults_(c.at("default_joint_pos").get<std::vector<double>>()) {
  if (!std::isfinite(source_arm_reach_scale_) || source_arm_reach_scale_<1. || source_arm_reach_scale_>1.5 ||
      (!source_arm_positions_ && source_arm_reach_scale_!=1.))
    throw std::invalid_argument("UMR source_arm_reach_scale requires source_arm_positions and a value in [1, 1.5]");
  if (c.at("reference_joint_names")!=assets_.manifest.at("robot_joint_names"))
    throw std::runtime_error("UMR output joint order differs from the asset manifest");
  robot_scale_=assets_.manifest.at("robot_height_m").get<double>()/
               assets_.manifest.at("template_height_m").get<double>();
  if (c.at("umr").value("preserve_base_pose",false)) {
    if (human_.human().arm_scale()!=1. || assets_.manifest.value("template_arm_scale",1.)!=1.)
      throw std::invalid_argument("UMR preserve_base_pose requires the original neutral template");
    // Independent original UMR history: enhanced arm targets and their weights
    // must never feed back into the baseline pelvis, legs or waist.
    auto baseline_options=umr::Options{};
    baseline_options.flat_ground_constraints=solver_.flat_ground_constraints();
    auto baseline_config=c;baseline_config["umr"]["source_arm_positions"]=false;baseline_config["umr"]["source_arm_reach_scale"]=1.;
    baseline_human_=std::make_unique<UmrHuman>(baseline_config,assets_);
    baseline_solver_=std::make_unique<umr::Solver>(c.at("umr").at("robot_model"),assets_,baseline_options);
  }
}
void UmrRetargeter::seed(const std::vector<double> &qpos) {
  solver_.set_pose(qpos);if (baseline_solver_) baseline_solver_->set_pose(qpos);seed_=qpos;
}
Output UmrRetargeter::compute(const InputFrame &frame) {
  const auto target=human_.prepare(frame);
  const auto& surface=target->surface;
  const auto& robot_root=target->root;
  std::vector<double> seed={surface.joints(0,0),surface.joints(0,1),surface.joints(0,2),
      robot_root.w(),robot_root.x(),robot_root.y(),robot_root.z()};
  seed.insert(seed.end(),defaults_.begin(),defaults_.end());
  if (!seed_.empty()) {seed=seed_;seed_.clear();}
  const bool reset=target->reset;
  Output output;output.human_targets=target;
  if (targets_only_) {output.qpos=seed;output.robot_pose_valid=false;}
  else if (baseline_solver_) {
    auto baseline_surface=baseline_human_->prepare(frame)->surface;
    const auto baseline=baseline_solver_->solve(baseline_surface,seed,reset);
    output.qpos=solver_.solve(surface,baseline,reset,&baseline);
  } else output.qpos=solver_.solve(surface,seed,reset);
  output.joint_pos.assign(output.qpos.begin()+7,output.qpos.end());
  for (int i=0;i<22;++i) {
    output.viewer_joint_names.push_back(names[i]);
    for (int k=0;k<3;++k) output.viewer_body[i].position[k]=surface.joints(i,k);
    const Eigen::Quaterniond fitted(target->global[i]);
    output.viewer_body[i].quaternion_xyzw={fitted.x(),fitted.y(),fitted.z(),fitted.w()};
  }
  output.viewer_body_valid=true;return output;
}
nlohmann::json UmrRetargeter::metadata() const {
  return {{"backend","umr"},{"solver","clarabel"},{"source_template","smplh_neutral"},
          {"template_height_m",assets_.manifest.at("template_height_m")},
          {"template_betas","zero"},
          {"template_arm_scale",assets_.manifest.value("template_arm_scale",1.)*human_.human().arm_scale()},
          {"runtime_template_arm_scale",human_.human().arm_scale()},
          {"source_arm_positions",source_arm_positions_},
          {"preserve_base_pose",bool(baseline_solver_)},
          {"source_arm_reach_scale",source_arm_reach_scale_},
          {"ignore_hand_floor_collision",solver_.ignores_hand_floor_collision()},
          {"ignore_hand_ground_contact",solver_.ignores_hand_ground_contact()},
          {"flat_ground_constraints",solver_.flat_ground_constraints()},
          {"hand_point_cost_scale",solver_.hand_point_cost_scale()},
          {"template_leg_length_m",assets_.manifest.at("template_leg_length_m")},
          {"source_leg_scale",human_.leg_scale()},
          {"template_ground_offset_m",human_.ground_offset()},
          {"robot_surface_scale",robot_scale_},{"human_scale_table",nlohmann::json::object()},
          {"umr_source_commit",assets_.manifest.at("upstream_commit")},
          {"umr_asset_sha256",assets_.manifest.at("asset_sha256")},
          {"contact_kind",solver_.flat_ground_constraints()?
              "surface height inferred; no measured human force":"disabled; direct 3D surface tracking"},
          {"trajectory_filter_mode","off"},{"runtime_language","cpp"}};
}
} // namespace retarget
