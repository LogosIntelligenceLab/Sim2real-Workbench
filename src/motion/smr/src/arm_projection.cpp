#include "arm_projection.hpp"
#include "api.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace retarget {
namespace {
constexpr double margin = .002, dt = .02, rate = 6., offset = .45;
}

ArmProjection::ArmProjection(ik_common::Model model,
                             const std::vector<std::string> &names)
    : model_(std::move(model)), data_(mj_makeData(model_.get()), mj_deleteData),
      arm_body_(model_->nbody) {
  auto *m = model_.get();
  if (!data_ || names.size() != 29 || m->nq != 36 || m->nv != 35 ||
      m->jnt_type[0] != mjJNT_FREE)
    throw std::invalid_argument(
        "SMR arm projection requires a floating G1 body");
  int count = 0;
  for (size_t i = 0; i < names.size(); ++i) {
    const auto &name = names[i];
    const int id = mj_name2id(m, mjOBJ_JOINT, name.c_str());
    if (id < 1 || !m->jnt_limited[id] || m->jnt_type[id] != mjJNT_HINGE)
      throw std::invalid_argument("Invalid SMR joint " + name);
    address_[i] = m->jnt_qposadr[id];
    if (name.find("_shoulder_") == std::string::npos &&
        name.find("_elbow_") == std::string::npos &&
        name.find("_wrist_") == std::string::npos)
      continue;
    arm_.at(count) = i;
    dof_[count] = m->jnt_dofadr[id];
    lower_[count] = m->jnt_range[2 * id];
    upper_[count] = m->jnt_range[2 * id + 1];
    arm_body_[m->jnt_bodyid[id]] = true;
    ++count;
  }
  if (count != 14)
    throw std::invalid_argument("Expected two seven-axis arms");
  for (int i = 0; i < 2; ++i) {
    const std::string side = i ? "right_" : "left_";
    const auto geom = [&](const std::string &part) {
      const auto name = side + part + "_collision";
      const int id = mj_name2id(m, mjOBJ_GEOM, name.c_str());
      if (id < 0)
        throw std::invalid_argument("Missing SMR capsule " + name);
      return id;
    };
    auto roll = std::find_if(arm_.begin(), arm_.end(), [&](int j) {
      return names[j] == side + "shoulder_roll_joint";
    });
    if (roll == arm_.end())
      throw std::invalid_argument("Missing shoulder roll");
    legs_[i] = {int(roll - arm_.begin()), geom("shoulder_yaw"), geom("thigh"),
                geom("shin")};
  }
  // Ignore the simulation ground and use only body-to-body contacts in the root
  // frame.
  for (int i = 0; i < m->ngeom; ++i) {
    if (!m->geom_bodyid[i])
      m->geom_contype[i] = m->geom_conaffinity[i] = 0;
    m->geom_margin[i] = margin + .006;
  }
  m->opt.disableflags |= mjDSBL_MIDPHASE;
  reset();
}
void ArmProjection::reset() {
  previous_.clear();
  correction_.setZero();
  gap_ = std::numeric_limits<double>::infinity();
}
double ArmProjection::contacts(const Arm &q) {
  auto *m = model_.get();
  auto *d = data_.get();
  for (int i = 0; i < 14; ++i)
    d->qpos[address_[arm_[i]]] = q[i];
  mj_kinematics(m, d);
  mj_collision(m, d);
  hits_.clear();
  double gap = std::numeric_limits<double>::infinity();
  for (int i = 0; i < d->ncon; ++i) {
    const auto &c = d->contact[i];
    if (c.geom1 < 0 || c.geom2 < 0)
      continue;
    const int a = m->geom_bodyid[c.geom1], b = m->geom_bodyid[c.geom2];
    if (!a || !b || (!arm_body_[a] && !arm_body_[b]))
      continue;
    hits_.push_back(i);
    gap = std::min(gap, c.dist);
  }
  return gap;
}

ArmProjection::Arm ArmProjection::solve(const Arm &q, const Arm &lo,
                                        const Arm &hi) {
  auto *m = model_.get();
  auto *d = data_.get();
  mj_comPos(m, d);
  // Minimize joint correction with a penalized nonnegative slack per contact.
  const int k = hits_.size(), n = 14 + k, rows = n + k;
  ik_common::Matrix H = ik_common::Matrix::Identity(n, n),
                    A = ik_common::Matrix::Zero(k, n);
  H.diagonal().tail(k).setConstant(1.e5);
  A.rightCols(k).diagonal().setConstant(-1.);
  Eigen::VectorXd lower = Eigen::VectorXd::Zero(rows),
                  upper = Eigen::VectorXd::Ones(rows);
  lower.head(14) = (lo - q).cwiseMax(-.15);
  upper.head(14) = (hi - q).cwiseMin(.15);
  lower.tail(k).setConstant(-DAQP_INF);
  Eigen::Matrix<double, 3, 35, Eigen::RowMajor> j0, j1;
  for (int i = 0; i < k; ++i) {
    const auto &c = d->contact[hits_[i]];
    mj_jac(m, d, j0.data(), nullptr, c.pos, m->geom_bodyid[c.geom1]);
    mj_jac(m, d, j1.data(), nullptr, c.pos, m->geom_bodyid[c.geom2]);
    Eigen::Map<const Eigen::Vector3d> normal(c.frame);
    for (int j = 0; j < 14; ++j)
      A(i, j) = normal.dot(j0.col(dof_[j]) - j1.col(dof_[j]));
    upper[n + i] = c.dist - margin - .0002;
  }
  Eigen::VectorXd x(n), lam(rows), f = Eigen::VectorXd::Zero(n);
  std::vector<int> sense(rows);
  DAQPProblem p{};
  p.n = p.ms = n;
  p.m = rows;
  p.H = H.data();
  p.f = f.data();
  p.A = A.data();
  p.blower = lower.data();
  p.bupper = upper.data();
  p.sense = sense.data();
  DAQPSettings settings;
  daqp_default_settings(&settings);
  settings.primal_tol = 1.e-8;
  DAQPResult result{};
  result.x = x.data();
  result.lam = lam.data();
  daqp_quadprog(&result, &p, &settings);
  if (result.exitflag != 1 || !x.allFinite())
    return q;
  return (q + x.head(14)).cwiseMax(lo).cwiseMin(hi);
}

void ArmProjection::apply(std::vector<double> &joints) {
  auto *d = data_.get();
  if (joints.size() != 29)
    throw std::invalid_argument("Invalid SMR projection input");
  for (size_t i = 0; i < joints.size(); ++i)
    d->qpos[address_[i]] = joints[i];
  Arm src;
  for (int i = 0; i < 14; ++i)
    src[i] = std::clamp(joints[arm_[i]], lower_[i], upper_[i]);
  Arm lo = (src.array() - offset).matrix().cwiseMax(lower_);
  Arm hi = (src.array() + offset).matrix().cwiseMin(upper_);
  if (!previous_.empty()) {
    lo = ((src + correction_).array() - rate * dt)
             .matrix()
             .cwiseMax(lo)
             .cwiseMin(hi);
    hi = ((src + correction_).array() + rate * dt)
             .matrix()
             .cwiseMin(hi)
             .cwiseMax(lo);
  }
  Arm q = (src + std::exp(-dt / .04) * correction_).cwiseMax(lo).cwiseMin(hi);
  double gap = contacts(q);
  if (gap < margin) {
    // Predict the lateral escape direction before a knee passes an elbow.
    std::array<bool, 2> seed{};
    for (int id : hits_) {
      const auto &c = d->contact[id];
      if (c.dist >= margin)
        continue;
      for (int i = 0; i < 2; ++i) {
        auto &leg = legs_[i];
        int other = c.geom1 == leg.shoulder   ? c.geom2
                    : c.geom2 == leg.shoulder ? c.geom1
                                              : -1;
        if (other == leg.thigh || other == leg.shin)
          seed[i] = true;
      }
    }
    if (seed[0] || seed[1]) {
      for (size_t j = 0; j < joints.size(); ++j)
        d->qpos[address_[j]] =
            joints[j] +
            (previous_.empty()
                 ? 0.
                 : std::clamp((joints[j] - previous_[j]) * .12 / dt, -.4, .4));
      mj_kinematics(model_.get(), d);
      for (int i = 0; i < 2; ++i)
        if (seed[i]) {
          const auto &leg = legs_[i];
          double side = d->geom_xpos[3 * leg.shoulder + 1] -
                        d->geom_xpos[3 * leg.thigh + 1];
          if (std::abs(correction_[leg.roll]) > .12)
            side = correction_[leg.roll];
          q[leg.roll] += ((side > 0) - (side < 0)) * .12;
        }
      for (size_t j = 0; j < joints.size(); ++j)
        d->qpos[address_[j]] = joints[j];
      q = q.cwiseMax(lo).cwiseMin(hi);
      gap = contacts(q);
    }
  }
  previous_ = joints;
  Arm best = q;
  gap_ = gap;
  for (int i = 0; i < 5 && gap < margin; ++i) {
    Arm next = solve(q, lo, hi);
    if ((next - q).cwiseAbs().maxCoeff() < 1.e-6)
      break;
    q = next;
    gap = contacts(q);
    if (gap > gap_) {
      gap_ = gap;
      best = q;
    }
  }
  correction_ = best - src;
  for (int i = 0; i < 14; ++i)
    joints[arm_[i]] = best[i];
}
} // namespace retarget
