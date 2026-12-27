#include "retarget/core.hpp"
#include "api.h"
#include "mink/lie.hpp"
#include <algorithm>
#include <stdexcept>
namespace retarget {
IK::IK(const Json &c)
    : config_(c), ik_(c.at("ik")), model_(load_model(c.at("ik_model"))),
      data_(mj_makeData(model_.get()), mj_deleteData) {
  if (!model_->njnt || model_->jnt_type[0] != mjJNT_FREE ||
      model_->nq != 7 + static_cast<int>(c.at("reference_joint_names").size()) ||
      c.at("default_joint_pos").size() != c.at("reference_joint_names").size())
    throw std::invalid_argument("IK needs a free root, one scalar per output joint and a matching rest pose");
  for (auto &item : ik_.at("human_scale_table").items())
    scales_[body_index(item.key())] = item.value();
  for (int table = 0; table < 2; ++table) {
    auto key = "ik_match_table" + std::to_string(table + 1);
    for (auto &item : ik_.at(key).items()) {
      auto &a = item.value();
      double pc = a.at(1), rc = a.at(2);
      if (pc == 0 && rc == 0)
        continue;
      int h = body_index(a.at(0));
      int id = mj_name2id(model_.get(), mjOBJ_BODY, item.key().c_str());
      if (id < 0)
        throw std::runtime_error("Missing IK body " + item.key());
      Task t;
      t.body = id;
      t.human = h;
      t.cost << pc, pc, pc, rc, rc, rc;
      if (ik_.at("use_" + key).get<bool>())
        tasks_[table].push_back(t);
      if (table == 0) {
        offsets_[h].p = vec(a.at(3)) - Vec(0, 0, ik_.at("ground_height"));
        offsets_[h].q = quat(a.at(4));
      }
    }
  }
  for (auto &name : c.at("reference_joint_names")) {
    int j =
        mj_name2id(model_.get(), mjOBJ_JOINT, name.get<std::string>().c_str());
    if (j < 0 || model_->jnt_type[j] != mjJNT_HINGE)
      throw std::runtime_error("Missing revolute output joint " + name.get<std::string>());
    joint_addresses_.push_back(model_->jnt_qposadr[j]);
  }
  for (int j = 0; j < model_->njnt; ++j)
    if (model_->jnt_limited[j] && model_->jnt_type[j] != mjJNT_FREE) {
      if (model_->jnt_type[j] != mjJNT_HINGE &&
          model_->jnt_type[j] != mjJNT_SLIDE)
        throw std::runtime_error("Only scalar limited joints supported");
      limits_.push_back(j);
    }
  constraint_ = Matrix::Zero(2 * limits_.size(), model_->nv);
  for (size_t i = 0; i < limits_.size(); ++i) {
    int d = model_->jnt_dofadr[limits_[i]];
    constraint_(i, d) = 1;
    constraint_(i + limits_.size(), d) = -1;
  }
  update();
}
void IK::height(double h) {
  if (!std::isfinite(h) || h <= 0)
    throw std::runtime_error("Invalid human height");
  double ratio = ik_.at("human_height_assumption").get<double>() / h;
  for (auto &item : ik_.at("human_scale_table").items())
    scales_[body_index(item.key())] = item.value().get<double>() * ratio;
}
Json IK::scales() const {
  Json r;
  for (auto &item : ik_.at("human_scale_table").items())
    r[item.key()] = scales_[body_index(item.key())];
  return r;
}
void IK::targets(const Body &b) {
  int root = body_index(ik_.at("human_root_name"));
  Vec p = b[root].p * scales_[root];
  for (int i = 0; i < 24; ++i)
    if (scales_[i]) {
      scaled_[i].q = (b[i].q.normalized() * offsets_[i].q).normalized();
      scaled_[i].p =
          (b[i].p - b[root].p) * scales_[i] + p + scaled_[i].q * offsets_[i].p;
    }
}
void IK::update() {
  mj_kinematics(model_.get(), data_.get());
  mj_comPos(model_.get(), data_.get());
  if (model_->neq)
    mj_makeConstraint(model_.get(), data_.get());
}
void IK::reset() {
  mju_copy(data_->qpos, model_->qpos0, model_->nq);
  auto &p = scaled_[body_index(ik_.at("human_root_name"))];
  for (int i = 0; i < 3; ++i)
    data_->qpos[i] = p.p[i];
  data_->qpos[3] = p.q.w();
  data_->qpos[4] = p.q.x();
  data_->qpos[5] = p.q.y();
  data_->qpos[6] = p.q.z();
  for (size_t i = 0; i < joint_addresses_.size(); ++i)
    data_->qpos[joint_addresses_[i]] = config_.at("default_joint_pos").at(i);
  update();
}
void IK::set_qpos(const std::vector<double> &q) {
  if (q.size() != size_t(model_->nq))
    throw std::runtime_error("qpos size");
  mju_copy(data_->qpos, q.data(), model_->nq);
  update();
}
std::vector<double> IK::qpos() const {
  return {data_->qpos, data_->qpos + model_->nq};
}
std::vector<double> IK::joints() const {
  std::vector<double> q;
  for (int i : joint_addresses_)
    q.push_back(data_->qpos[i]);
  return q;
}
void IK::task_error(const Task &t, double *frame, double *target, double *e) {
  mink_math::mat33_to_quat(frame, data_->xmat + 9 * t.body);
  mju_copy(frame + 4, data_->xpos + 3 * t.body, 3);
  auto &p = scaled_[t.human];
  target[0] = p.q.w();
  target[1] = p.q.x();
  target[2] = p.q.y();
  target[3] = p.q.z();
  for (int i = 0; i < 3; ++i)
    target[4 + i] = p.p[i];
  mink_math::_se3_rminus(e, target, frame);
}
double IK::error(const std::vector<Task> &tasks) {
  double sum = 0;
  for (auto &t : tasks) {
    double f[7], g[7], e[6];
    task_error(t, f, g, e);
    for (double x : e)
      sum += x * x;
  }
  return std::sqrt(sum);
}
void IK::step(const std::vector<Task> &tasks) {
  int n = model_->nv;
  Matrix H = Matrix::Identity(n, n) * .5;
  Eigen::VectorXd c = Eigen::VectorXd::Zero(n);
  Matrix jac(6, n);
  Eigen::Matrix<double, 6, 6, Eigen::RowMajor> adj, jlog;
  for (auto &t : tasks) {
    double f[7], g[7], e[6], relative[7];
    task_error(t, f, g, e);
    mj_jacBody(model_.get(), data_.get(), jac.data(), jac.data() + 3 * n,
               t.body);
    mink_math::_se3_rotation_adjoint_from_xmat(adj.data(),
                                               data_->xmat + 9 * t.body);
    mink_math::_se3_inverse_multiply(relative, g, f);
    mink_math::_se3_jlog(jlog.data(), relative);
    Matrix J = t.cost.asDiagonal() * (-jlog * adj * jac);
    Eigen::Matrix<double, 6, 1> we =
        t.cost.cwiseProduct(Eigen::Map<Eigen::Matrix<double, 6, 1>>(e));
    H.noalias() += J.transpose() * J;
    H.diagonal().array() += we.squaredNorm();
    c.noalias() += J.transpose() * we;
  }
  int m = constraint_.rows();
  Eigen::VectorXd upper(m), lower = Eigen::VectorXd::Constant(m, -1e30), x(n),
                            lam(m);
  std::vector<int> sense(m, 0);
  for (size_t i = 0; i < limits_.size(); ++i) {
    int j = limits_[i];
    double q = data_->qpos[model_->jnt_qposadr[j]];
    upper[i] = .95 * (model_->jnt_range[2 * j + 1] - q);
    upper[i + limits_.size()] = .95 * (q - model_->jnt_range[2 * j]);
  }
  DAQPProblem problem{};
  problem.n = n;
  problem.m = m;
  problem.H = H.data();
  problem.f = c.data();
  problem.A = constraint_.data();
  problem.bupper = upper.data();
  problem.blower = lower.data();
  problem.sense = sense.data();
  DAQPSettings settings;
  daqp_default_settings(&settings);
  settings.eps_prox = 0.;
  DAQPResult result{};
  result.x = x.data();
  result.lam = lam.data();
  daqp_quadprog(&result, &problem, &settings);
  if (result.exitflag <= 0 || !x.allFinite())
    throw std::runtime_error("IK QP failed: " +
                             std::to_string(result.exitflag));
  mj_integratePos(model_.get(), data_->qpos, x.data(), 1.);
  update();
}
void IK::solve_table(const std::vector<Task> &t) {
  if (t.empty())
    return;
  double previous = error(t);
  step(t);
  double next = error(t);
  int i = 0;
  while (previous - next > .001 && i < 10) {
    previous = next;
    step(t);
    next = error(t);
    ++i;
  }
}
void IK::solve() {
  solve_table(tasks_[0]);
  solve_table(tasks_[1]);
}
} // namespace retarget
