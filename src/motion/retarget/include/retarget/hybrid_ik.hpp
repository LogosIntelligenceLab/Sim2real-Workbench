#pragma once
#include "retarget/retargeter.hpp"
#include <mujoco/mujoco.h>
namespace retarget {
// Geometry shared by reference-space fusion and the optional UMR solver.
std::array<double,3> hip_bend_pivot(const mjModel* model);
struct HybridResult {
  std::vector<double> qpos;
  double foot_position_error=0,foot_rotation_error=0,floor_clearance=0,weight=0;
  double root_position_error=0,root_rotation_error=0,leg_joint_error=0,hip_bend=0;
  std::array<double,3> hip_pivot{};
};
// Coupled pelvis/hip bend preserves Planner leg FK while waist/arms follow UMR.
void apply_hip_bend(std::vector<double>& qpos,double angle,const std::array<double,3>& pivot);
class HybridIk {
public:
  // Contract of the installed solver. The UMR model loader also verifies
  // joint order, training model identity and the two coaxial hip hinges.
  static constexpr auto robot = "g1";
  static constexpr auto backend = "umr";
  static constexpr size_t joint_count = 29, upper_begin = 12;
  static constexpr std::array<size_t,2> hip_pitch{0,6};
  static bool supports(const std::string& id, size_t count, const std::string& solver) {
    return id == robot && count == joint_count && solver == backend;
  }
  static double correct(std::vector<double>& pose, const std::vector<std::array<double,2>>& limits,
                        double previous, double requested, double step, double maximum,
                        const std::array<double,3>& pivot);
  HybridIk(const nlohmann::json& retarget_config,const nlohmann::json& options);
  ~HybridIk();
  HybridResult solve(const std::vector<double>& planned,const std::vector<double>& published,
      const UmrTargets*,uint64_t epoch,uint64_t now,double hip_bend=0);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
