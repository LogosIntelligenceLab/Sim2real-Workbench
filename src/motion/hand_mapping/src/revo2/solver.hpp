#pragma once
#include <ik_common/model.hpp>
#include <human_input/sample.hpp>
namespace hand_mapping {
using ik_common::Data;
using ik_common::Model;
using ik_common::Matrix;
using ik_common::load_model;
using human_input::Json;
using human_input::Quat;
using human_input::Vec;
using human_input::quat;
using human_input::vec;
struct HandResult {
  std::array<float, 90> pose{};
  std::vector<double> joints;
  bool valid = false;
};
class Hands {
public:
  explicit Hands(const Json &config);
  void reset();
  HandResult solve(int side, double closure, bool valid);
  HandResult solve_pose(int side, const std::array<float,90>& pose, bool valid);

private:
  struct Hand {
    Json config;
    int palm;
    std::array<int, 5> tips;
    std::vector<int> addresses;
    std::vector<std::array<double, 4>> couplings;
    Matrix expansion;
    Eigen::VectorXd lower, upper, previous;
  };
  std::pair<Matrix, Matrix> forward(Hand &, const Eigen::VectorXd &,
                                    bool jacobian);
  Matrix targets(Hand &, const std::array<float, 90> &pose);
  Model model_;
  Data data_;
  std::array<Hand, 2> hands_;
};
} // namespace hand_mapping
