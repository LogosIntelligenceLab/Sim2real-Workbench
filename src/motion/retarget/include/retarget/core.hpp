#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <array>
#include <memory>
#include <ik_common/model.hpp>
#include "human_input/sample.hpp"
#include <string>
#include <vector>
namespace retarget {
// Solvers receive the canonical human sample types before robot-specific scaling.
using human_input::Body;
using human_input::Json;
using human_input::Pose;
using human_input::Quat;
using human_input::Vec;
using human_input::body_index;
using human_input::body_json;
using human_input::json_quat;
using human_input::json_vec;
using human_input::names;
using human_input::parse_body;
using human_input::quat;
using human_input::unity_body;
using human_input::vec;

using ik_common::Model;
using ik_common::Data;
using ik_common::Matrix;
using ik_common::load_model;
class IK {
public:
  explicit IK(const Json &config);
  void height(double height);
  void targets(const Body &body);
  void reset();
  void solve();
  void set_qpos(const std::vector<double> &q);
  std::vector<double> qpos() const;
  std::vector<double> joints() const;
  Json scales() const;
  const Body &scaled() const { return scaled_; }
  const mjModel *model() const { return model_.get(); }

private:
  struct Task {
    int body, human;
    Eigen::Matrix<double, 6, 1> cost;
  };
  void update();
  double error(const std::vector<Task> &tasks);
  void step(const std::vector<Task> &tasks);
  void solve_table(const std::vector<Task> &tasks);
  void task_error(const Task &, double *frame, double *target, double *error);
  Json config_, ik_;
  Model model_;
  Data data_;
  std::vector<Task> tasks_[2];
  std::vector<int> joint_addresses_, limits_;
  std::array<double, 24> scales_{};
  std::array<Pose, 24> offsets_{};
  Body scaled_;
  Matrix constraint_;
};
} // namespace retarget
