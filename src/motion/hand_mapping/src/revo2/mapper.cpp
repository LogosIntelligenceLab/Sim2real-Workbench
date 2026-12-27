#include "solver.hpp"
#include "hand_mapping/mapper.hpp"
#include "api.h"
#include <robot_description/body.hpp>
#include <robot_description/hands.hpp>
#include <cmath>
#include <stdexcept>
namespace hand_mapping {
namespace {
// This IK model has two Revo2 hands. Validate all matrix shapes before
// writing fixed-size vectors or invoking Eigen with unchecked dimensions.
void check_hand_matrix(const Json& rows, size_t count, size_t width = 3) {
  if (!rows.is_array() || rows.size() != count)
    throw std::invalid_argument("Invalid hand calibration rows");
  for (const auto& row : rows) {
    if (!row.is_array() || row.size() != width)
      throw std::invalid_argument("Invalid hand calibration columns");
    for (const auto& value : row)
      if (!value.is_number() || !std::isfinite(value.get<double>()))
        throw std::invalid_argument("Invalid hand calibration value");
  }
}
void check_hand(const Json& hand, size_t side) {
  if (hand.at("name") != (side ? "right_hand" : "left_hand"))
    throw std::invalid_argument("Invalid Revo2 hand side");
  if (hand.at("joint_names") != robot::description::Revo2Layout::joint_names(side))
    throw std::invalid_argument("Invalid Revo2 joint order");
  if (!hand.at("tip_bodies").is_array() || hand.at("tip_bodies").size() != 5 ||
      !hand.at("calibration").is_array() || hand.at("calibration").size() != 2)
    throw std::invalid_argument("Invalid Revo2 fingertip or calibration count");
  for (const auto key : {"offsets", "relative"}) check_hand_matrix(hand.at(key), 15);
  for (const auto key : {"tip_offsets", "neutral", "robot_neutral"}) check_hand_matrix(hand.at(key), 5);
  for (const auto key : {"alignment", "thumb_alignment"}) check_hand_matrix(hand.at(key), 3);
  for (const auto& rows : hand.at("calibration")) check_hand_matrix(rows, 5);
  check_hand_matrix(hand.at("opened"), 15, 4);
  for (const auto& q : hand.at("opened"))
    if (quat(q).norm() < 1e-8) throw std::invalid_argument("Invalid open hand quaternion");
  for (const auto key : {"length", "scale", "thumb_scale"}) {
    const auto value = hand.at(key).get<double>();
    if (!std::isfinite(value) || value <= 0) throw std::invalid_argument("Invalid hand scale");
  }
}
Eigen::Matrix3d mat3(const Json &v) {
  Eigen::Matrix3d m;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      m(i, j) = v.at(i).at(j);
  return m;
}
Matrix matrix(const Json &v) {
  Matrix m(v.size(), v.at(0).size());
  for (int i = 0; i < m.rows(); ++i)
    for (int j = 0; j < m.cols(); ++j)
      m(i, j) = v.at(i).at(j);
  return m;
}
Quat rotvec(const Vec &v) {
  double a = v.norm();
  return a < 1e-15 ? Quat::Identity() : Quat(Eigen::AngleAxisd(a, v / a));
}
class Revo2IK final : public HandMapper {
  Hands solver_;
 public:
  explicit Revo2IK(const HandMapperConfig& settings) : solver_(validate(settings)) {}
  static const Json& validate(const HandMapperConfig& settings) {
    if (!settings.body.hand_assembly || settings.body.hand_id != "revo2")
      throw std::invalid_argument("Revo2 IK requires a Revo2 assembly");
    for (size_t i = 0; i < settings.hands.sides.size(); ++i)
      if (settings.hands.sides[i].joints != robot::description::Revo2Layout::joint_names(i))
        throw std::invalid_argument("Revo2 IK requires its registered joint order");
    return settings.parameters;
  }
  void reset() override { solver_.reset(); }
  std::optional<HandTarget> map(const HandInput& input) override {
    auto result = input.pose ? solver_.solve_pose(input.side, *input.pose, true)
                             : solver_.solve(input.side, input.closure, true);
    if (!result.valid) return {};
    return HandTarget{std::move(result.joints), result.pose};
  }
};

} // namespace

Hands::Hands(const Json &config)
    : model_(load_model(config.at("hand_model"))),
      data_(mj_makeData(model_.get()), mj_deleteData) {
  if (config.value("hand_id", "revo2") != "revo2" ||
      !config.at("hands").is_array() || config.at("hands").size() != hands_.size())
    throw std::invalid_argument("Hand IK requires a matching pair of Revo2 hands");
  for (int side = 0; side < 2; ++side) {
    auto &h = hands_[side];
    h.config = config.at("hands").at(side);
    check_hand(h.config, side);
    h.palm = mj_name2id(model_.get(), mjOBJ_BODY,
                        h.config.at("palm_body").get<std::string>().c_str());
    for (int i = 0; i < 5; ++i)
      h.tips[i] = mj_name2id(
          model_.get(), mjOBJ_BODY,
          h.config.at("tip_bodies").at(i).get<std::string>().c_str());
    if (h.palm < 0 || *std::min_element(h.tips.begin(), h.tips.end()) < 0)
      throw std::runtime_error("Invalid hand bodies");
    h.lower.resize(6);
    h.upper.resize(6);
    h.expansion = Matrix::Zero(model_->nv, 6);
    std::vector<int> joints;
    for (auto &n : h.config.at("joint_names")) {
      int j =
          mj_name2id(model_.get(), mjOBJ_JOINT, n.get<std::string>().c_str());
      if (j < 0 || model_->jnt_type[j] != mjJNT_HINGE)
        throw std::runtime_error("Invalid hand joint");
      int i = joints.size();
      joints.push_back(j);
      h.addresses.push_back(model_->jnt_qposadr[j]);
      h.lower[i] = model_->jnt_range[2 * j];
      h.upper[i] = model_->jnt_range[2 * j + 1];
      h.expansion(model_->jnt_dofadr[j], i) = 1;
    }
    for (int e = 0; e < model_->neq; ++e) {
      if (model_->eq_type[e] != mjEQ_JOINT)
        continue;
      int child = model_->eq_obj1id[e], parent = model_->eq_obj2id[e];
      auto it = std::find(joints.begin(), joints.end(), parent);
      if (it == joints.end())
        continue;
      int i = it - joints.begin();
      double offset = model_->eq_data[e * mjNEQDATA],
             mult = model_->eq_data[e * mjNEQDATA + 1];
      if (mult <= 0)
        throw std::runtime_error("Unsupported hand coupling");
      for (int k = 2; k < 5; ++k)
        if (model_->eq_data[e * mjNEQDATA + k] != 0)
          throw std::runtime_error("Nonlinear hand coupling");
      h.couplings.push_back(
          {double(model_->jnt_qposadr[child]), double(i), offset, mult});
      h.expansion(model_->jnt_dofadr[child], i) = mult;
      h.lower[i] =
          std::max(h.lower[i], (model_->jnt_range[2 * child] - offset) / mult);
      h.upper[i] = std::min(h.upper[i],
                            (model_->jnt_range[2 * child + 1] - offset) / mult);
    }
  }
  reset();
}
void Hands::reset() {
  for (auto &h : hands_)
    h.previous = Eigen::VectorXd::Zero(6);
}
std::pair<Matrix, Matrix> Hands::forward(Hand &h, const Eigen::VectorXd &q,
                                         bool jacobian) {
  for (int i = 0; i < 6; ++i)
    data_->qpos[h.addresses[i]] = q[i];
  for (auto c : h.couplings)
    data_->qpos[int(c[0])] = c[2] + c[3] * q[int(c[1])];
  mj_kinematics(model_.get(), data_.get());
  mj_comPos(model_.get(), data_.get());
  Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> R(data_->xmat +
                                                                   9 * h.palm);
  Eigen::Map<const Vec> origin(data_->xpos + 3 * h.palm);
  Matrix tips(5, 3), J(15, 6), full(3, model_->nv);
  for (int i = 0; i < 5; ++i) {
    tips.row(i) =
        (R.transpose() *
         (Eigen::Map<const Vec>(data_->xpos + 3 * h.tips[i]) - origin))
            .transpose();
    if (jacobian) {
      mj_jacBody(model_.get(), data_.get(), full.data(), nullptr, h.tips[i]);
      J.middleRows(3 * i, 3) = R.transpose() * full * h.expansion;
    }
  }
  return {tips, J};
}
Matrix Hands::targets(Hand &h, const std::array<float, 90> &pose) {
  constexpr int parents[15] = {-1, 0,  1, -1, 3,  4,  -1, 6,
                               7,  -1, 9, 10, -1, 12, 13},
                terminal[5] = {14, 2, 5, 11, 8};
  std::array<Eigen::Matrix3f, 15> rotations;
  std::array<Vec, 15> positions;
  for (int i = 0; i < 15; ++i) {
    Eigen::Vector3f a(pose[6 * i], pose[6 * i + 1], pose[6 * i + 2]),
        b(pose[6 * i + 3], pose[6 * i + 4], pose[6 * i + 5]);
    a.normalize();
    b = (b - a * a.dot(b)).normalized();
    Eigen::Matrix3f local;
    local.col(0) = a;
    local.col(1) = b;
    local.col(2) = a.cross(b);
    auto parent = parents[i] < 0 ? Eigen::Matrix3f::Identity().eval()
                                 : rotations[parents[i]];
    positions[i] =
        (parents[i] < 0 ? Vec::Zero().eval() : positions[parents[i]]) +
        parent.cast<double>() * vec(h.config.at("offsets").at(i));
    rotations[i] = parent * local;
  }
  Matrix human(5, 3);
  for (int i = 0; i < 5; ++i)
    human.row(i) =
        (positions[terminal[i]] + rotations[terminal[i]].cast<double>() *
                                      vec(h.config.at("tip_offsets").at(i)))
            .transpose();
  Matrix delta = human - matrix(h.config.at("neutral")),
         neutral = matrix(h.config.at("robot_neutral"));
  Matrix target = neutral + h.config.at("scale").get<double>() * delta *
                                mat3(h.config.at("alignment")).transpose();
  target.row(0) =
      neutral.row(0) + h.config.at("thumb_scale").get<double>() * delta.row(0) *
                           mat3(h.config.at("thumb_alignment")).transpose();
  Matrix axis = matrix(h.config.at("calibration").at(0)),
         correction = matrix(h.config.at("calibration").at(1));
  for (int i = 0; i < 5; ++i)
    target.row(i) +=
        (target.row(i) - neutral.row(i)).dot(axis.row(i)) * correction.row(i);
  return target;
}
HandResult Hands::solve(int side, double closure, bool valid) {
  auto &h = hands_.at(side);
  HandResult result;
  result.joints = {h.previous.data(), h.previous.data() + 6};
  if (!valid)
    return result;
  for (int i = 0; i < 15; ++i) {
    double p = i < 12 ? closure : std::pow(closure, 1.5);
    p = p * p * (3 - 2 * p);
    auto R = (quat(h.config.at("opened").at(i)) *
              rotvec(p * vec(h.config.at("relative").at(i))))
                 .toRotationMatrix();
    for (int k = 0; k < 6; ++k)
      result.pose[6 * i + k] = float(R(k % 3, k / 3));
  }
  return solve_pose(side,result.pose,valid);
}
HandResult Hands::solve_pose(int side,const std::array<float,90>& pose,bool valid) {
  auto& h=hands_.at(side);HandResult result;result.pose=pose;
  result.joints={h.previous.data(),h.previous.data()+6};
  if(!valid)return result;
  for(float x:pose)if(!std::isfinite(x))return result;
  Matrix target = targets(h, result.pose);
  double length = h.config.at("length");
  auto residual = [&](const Eigen::VectorXd &q, const Matrix &tips) {
    Eigen::VectorXd r(21);
    Matrix diff = (tips - target) / length;
    for (int i = 0; i < 15; ++i)
      r[i] = diff.data()[i];
    r.tail(6) = std::sqrt(.001) * (q - h.previous);
    return r;
  };
  Eigen::VectorXd q =
      h.previous
          .cwiseMax(h.lower.array().matrix() +
                    Eigen::VectorXd::Constant(6, 1e-4))
          .cwiseMin(h.upper - Eigen::VectorXd::Constant(6, 1e-4));
  double damping = 1e-6;
  bool success = false;
  for (int iteration = 0; iteration < 40; ++iteration) {
    auto fk = forward(h, q, true);
    auto r = residual(q, fk.first);
    Matrix J(21, 6);
    J.topRows(15) = fk.second / length;
    J.bottomRows(6) = std::sqrt(.001) * Matrix::Identity(6, 6);
    Eigen::VectorXd gradient = J.transpose() * r;
    Eigen::VectorXd scale = Eigen::VectorXd::Ones(6);
    for (int i = 0; i < 6; ++i)
      scale[i] = gradient[i] < 0 ? h.upper[i] - q[i] : q[i] - h.lower[i];
    if ((gradient.cwiseProduct(scale)).lpNorm<Eigen::Infinity>() < 1e-7) {
      success = true;
      break;
    }
    Matrix H = J.transpose() * J;
    H.diagonal().array() += damping;
    // Solve the bound-constrained local least-squares step with the same QP
    // engine.
    Eigen::VectorXd low = h.lower - q, high = h.upper - q, step(6), lam(6);
    std::array<int, 6> sense{};
    DAQPProblem problem{};
    problem.n = 6;
    problem.m = 6;
    problem.ms = 6;
    problem.H = H.data();
    problem.f = gradient.data();
    problem.blower = low.data();
    problem.bupper = high.data();
    problem.sense = sense.data();
    DAQPSettings settings;
    daqp_default_settings(&settings);
    settings.eps_prox = 0;
    DAQPResult solved{};
    solved.x = step.data();
    solved.lam = lam.data();
    daqp_quadprog(&solved, &problem, &settings);
    if (solved.exitflag <= 0 || !step.allFinite())
      break;
    double old = r.squaredNorm(), alpha = 1;
    bool accepted = false;
    for (int trial = 0; trial < 12; ++trial) {
      Eigen::VectorXd next =
          (q + alpha * step).cwiseMax(h.lower).cwiseMin(h.upper);
      double cost = residual(next, forward(h, next, false).first).squaredNorm();
      if (cost < old) {
        double change = (next - q).norm();
        q = next;
        accepted = true;
        damping = std::max(1e-10, damping * .3);
        if (change < 1e-7 * (1e-7 + q.norm()) || old - cost < 1e-7 * old)
          success = true;
        break;
      }
      alpha *= .5;
    }
    if (success)
      break;
    if (!accepted) {
      damping *= 10;
      if (damping > 1e8)
        break;
    }
  }
  if (success && q.allFinite()) {
    h.previous = q;
    result.joints = {q.data(), q.data() + 6};
    result.valid = true;
  }
  return result;
}
} // namespace hand_mapping

ROBOT_HAND_MAPPING_REGISTER_MAPPER("revo2_ik", hand_mapping::Revo2IK)
