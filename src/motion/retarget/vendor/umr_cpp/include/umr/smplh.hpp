#pragma once
#include <Eigen/Dense>
#include <array>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace umr {
using Vec = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Points = Eigen::Matrix<double,Eigen::Dynamic,3,Eigen::RowMajor>;
using FloatMatrix = Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
using IntMatrix = Eigen::Matrix<int,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
using Rotations = std::array<Mat3,52>;

class Assets {
public:
  explicit Assets(const std::string &manifest_path);
  FloatMatrix floats(const std::string &name) const;
  IntMatrix integers(const std::string &name) const;
  nlohmann::json manifest;
private:
  std::vector<char> bytes_;
};

struct Surface {
  Points vertices, joints, points, normals;
};

class Smplh {
public:
  explicit Smplh(const Assets &assets,double arm_scale=1.);
  // Optional world-space shoulders, elbows and wrists (SMPL indices 16..21).
  // Fits the source skin to measured arms; contains no floor/contact target.
  Surface pose(const Rotations &local, const Vec &pelvis_world,
               const Points *arm_positions=nullptr, Rotations *fitted_global=nullptr,
               double arm_reach_scale=1.) const;
  double foot_bottom(const Surface &surface) const;
  const Points &rest_joints() const { return joints_; }
  double arm_scale() const { return arm_scale_; }
private:
  double arm_scale_;
  Points vertices_,joints_;
  FloatMatrix posedirs_,bary_,normal_coeff_;
  IntMatrix faces_;
  std::array<int,52> parents_;
  struct Influence { int joint; double weight; };
  std::vector<std::vector<Influence>> weights_;
  std::vector<int> foot_vertices_;
};
} // namespace umr
