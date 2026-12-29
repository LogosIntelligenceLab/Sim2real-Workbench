#include "smr_retargeter.hpp"
#include "common/hash.hpp"
#include "contract.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <ik_common/model.hpp>
#include <retarget/backend.hpp>
#include <robot_description/body.hpp>
#include <stdexcept>

namespace retarget {
namespace {
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using Q = Eigen::Quaterniond;
V position(const InputPose &p) { return {p.position[0], p.position[1], p.position[2]}; }
Q rotation(const InputPose &p) {
  const auto &q = p.quaternion_xyzw;
  return Q(q[3], q[0], q[1], q[2]).normalized();
}
M matrix(const nlohmann::json &a) {
  M m;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      m(i, j) = a.at(i).at(j).get<double>();
  if (!m.allFinite() || (m.transpose() * m - M::Identity()).norm() > 1e-5 || m.determinant() < .999)
    throw std::invalid_argument("Invalid SMR asset rotation");
  return m;
}
V vector(const nlohmann::json &a) {
  V v(a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>());
  if (!v.allFinite())
    throw std::invalid_argument("Invalid SMR asset position");
  return v;
}
V logarithm(const M &m) {
  Eigen::AngleAxisd a(m);
  return a.angle() * a.axis();
}
} // namespace
SmrRetargeter::SmrRetargeter(const nlohmann::json &config) {
  const std::filesystem::path path = config.at("artifact").get<std::string>();
  std::ifstream file(path);
  if (!file)
    throw std::runtime_error("Cannot open SMR manifest: " + path.string());
  file >> manifest_;
  manifest_hash_ = robot::common::sha256(path);
  smr::validate_contract(manifest_, config.at("robot"));
  const auto &source = manifest_.at("source");
  if (robot::common::sha256(path.parent_path() / source.at("model").get<std::string>()) !=
      source.at("sha256"))
    throw std::invalid_argument("SMR release SHA256 mismatch");
  const auto model_path = path.parent_path() / manifest_.at("model").get<std::string>();
  if (robot::common::sha256(model_path) != manifest_.at("model_sha256").get<std::string>())
    throw std::invalid_argument("SMR model SHA256 mismatch");
  const auto names = manifest_.at("joint_names").get<std::vector<std::string>>();
  const auto target = config.at("reference_joint_names").get<std::vector<std::string>>();
  if (names.size() != 29 || target.size() != 29)
    throw std::invalid_argument("SMR requires 29 joints");
  const auto &layout = robot::description::assembly_layout(config.at("robot"), "none");
  if (target != layout.joints)
    throw std::invalid_argument("SMR joint order differs from robot layout");
  auto model = ik_common::load_model(layout.simulation_model);
  const auto mapping = robot::description::joint_mapping(names, target);
  for (const auto &name : target) {
    const int id = mj_name2id(model.get(), mjOBJ_JOINT, name.c_str());
    if (id < 0 || !model->jnt_limited[id] || model->jnt_type[id] != mjJNT_HINGE)
      throw std::invalid_argument("Missing SMR hinge limits for " + name);
    const auto *range = model->jnt_range + 2 * id;
    if (!std::isfinite(range[0]) || !std::isfinite(range[1]) || range[0] >= range[1])
      throw std::invalid_argument("Invalid SMR joint range for " + name);
    joint_map_.push_back({mapping.at(joint_map_.size()), range[0], range[1]});
  }
  if (config.value("arm_projection", true))
    projection_ = std::make_unique<ArmProjection>(std::move(model), target);
  for (int i = 0; i < 15; ++i) {
    points_[i] = vector(manifest_.at("points").at(i));
    frames_[i] = matrix(manifest_.at("frames").at(i));
  }
  waist_ = vector(manifest_.at("waist"));
  adjustment_ = matrix(manifest_.at("smpl_to_robot"));
  if (!std::isfinite(manifest_.at("root_z_offset_m").get<double>()) ||
      !(manifest_.at("robot_leg_length_m").get<double>() > .1))
    throw std::invalid_argument("Invalid SMR scaling asset");
  auto &cache = inputs_[1].values;
  cache.resize(4 * 2 * 16 * 127 * 32);
  model_ = std::make_unique<robot::common::OnnxModel>(
      model_path.string(),
      std::vector<std::pair<std::string, std::size_t>>{
          {"features", 85}, {"cache", cache.size()}, {"length", 1}},
      std::vector<std::pair<std::string, std::size_t>>{
          {"prediction", 35}, {"cache_out", cache.size()}, {"length_out", 1}});
}
void SmrRetargeter::reset(const InputBody &body) {
  double leg = 0;
  for (auto c : {std::array<int, 3>{1, 4, 7}, std::array<int, 3>{2, 5, 8}})
    leg += (position(body[c[0]]) - position(body[c[1]])).norm() +
           (position(body[c[1]]) - position(body[c[2]])).norm();
  leg *= .5;
  if (!std::isfinite(leg) || leg < .35 || leg > 1.5)
    throw std::invalid_argument("Invalid SMR human leg calibration");
  scale_ = manifest_.at("robot_leg_length_m").get<double>() / leg;
  auto &cache = inputs_[1].values;
  std::fill(cache.begin(), cache.end(), 0.f);
  inputs_[2].values[0] = 0;
  if (projection_) projection_->reset();
  root_valid_ = false;
  restart_ = false;
  ++resets_;
}
Output SmrRetargeter::step(const InputBody &body) {
  // PICO global joint axes -> SMPL axes -> training morphology. Head uses torso.
  constexpr std::array<int, 15> indices{0, 1, 2, 4, 5, 7, 8, 9, 15, 16, 17, 18, 19, 20, 21};
  std::array<M, 15> rotations, delta;
  std::array<V, 15> points;
  const Q basis(0, 0, 1, 0);
  for (int i = 0; i < 15; ++i) {
    rotations[i] =
        (rotation(body[indices[i]]) * basis).toRotationMatrix() * adjustment_ * frames_[i];
    delta[i] = rotations[i] * frames_[i].transpose();
  }
  points[0] = position(body[0]) * scale_;
  points[0].z() += manifest_.at("root_z_offset_m").get<double>();
  points[7] = points[0] + delta[0] * (waist_ - points_[0]) + delta[7] * (points_[7] - waist_);
  constexpr int edges[][3] = {{0, 1, 0},  {0, 2, 0},    {1, 3, 1},    {2, 4, 2},
                              {3, 5, 3},  {4, 6, 4},    {7, 9, 7},    {7, 10, 7},
                              {9, 11, 9}, {10, 12, 10}, {11, 13, 11}, {12, 14, 12}};
  for (auto &e : edges)
    points[e[1]] = points[e[0]] + delta[e[2]] * (points_[e[1]] - points_[e[0]]);
  points[8] = points[7] + delta[7] * (points_[8] - points_[7]);
  rotations[8] = delta[7] * frames_[8];
  const double yaw = std::atan2(rotations[0](1, 0), rotations[0](0, 0));
  const M heading = Eigen::AngleAxisd(-yaw, V::UnitZ()).toRotationMatrix();
  auto &features = inputs_[0].values;
  features.clear();
  features.reserve(85);
  auto add = [&](const V &v) {
    for (int k = 0; k < 3; ++k)
      features.push_back(float(v[k]));
  };
  auto rot6 = [&](const M &r) {
    add(r.col(0));
    add(r.col(1));
  };
  for (int i = 1; i < 15; ++i)
    add(heading * (points[i] - points[0]));
  features.push_back(float(points[0].z()));
  rot6(heading * rotations[0]);
  features[44] = 0;
  for (int i : {7, 13, 14, 5, 6})
    rot6(heading * rotations[i]);
  if (root_valid_) {
    add(previous_rotation_.transpose() * (points[0] - previous_root_) * 50.);
    add(logarithm(previous_rotation_.transpose() * rotations[0]) * 50.);
  } else {
    add(V::Zero());
    add(V::Zero());
  }
  auto result = model_->run(inputs_);
  for (const auto &tensor : result)
    for (float v : tensor.values)
      if (!std::isfinite(v))
        throw std::runtime_error("Nonfinite SMR inference result");
  prediction_ = std::move(result[0].values);
  inputs_[1].values = std::move(result[1].values);
  inputs_[2].values = std::move(result[2].values);
  previous_root_ = points[0];
  previous_rotation_ = rotations[0];
  root_valid_ = true;
  ++steps_;
  const V root = points[0] + rotations[0] * V(prediction_[29], prediction_[30], prediction_[31]);
  const V aa(prediction_[32], prediction_[33], prediction_[34]);
  const double angle = aa.norm();
  Q orientation(rotations[0]);
  if (angle > 1e-12)
    orientation = orientation * Q(Eigen::AngleAxisd(angle, aa / angle));
  orientation.normalize();
  Output output;
  output.qpos = {root.x(),        root.y(),        root.z(),       orientation.w(),
                 orientation.x(), orientation.y(), orientation.z()};
  // Postprocessing never feeds back into the neural state.
  output.joint_pos.reserve(joint_map_.size());
  for (const auto &joint : joint_map_)
    output.joint_pos.push_back(
        std::clamp(double(prediction_[joint.prediction_index]), joint.lower, joint.upper));
  if (projection_) projection_->apply(output.joint_pos);
  output.qpos.insert(output.qpos.end(), output.joint_pos.begin(), output.joint_pos.end());
  return output;
}
Output SmrRetargeter::compute(const InputFrame &frame) {
  // Resample the observed input interval; never invent future sensor samples.
  constexpr std::uint64_t period_ns = 20000000;
  const auto time = frame.sample_time_ns;
  if (restart_ || frame.reset || !previous_input_ || time < previous_input_->sample_time_ns ||
      time - previous_input_->sample_time_ns > 150000000) {
    reset(frame.body);
    output_ = step(frame.body);
    last_step_ns_ = time;
  } else if (!time) {
    throw std::invalid_argument("SMR requires monotonic input timestamps");
  } else {
    while (time - last_step_ns_ >= period_ns) {
      const auto next = last_step_ns_ + period_ns;
      const auto &previous = *previous_input_;
      const double alpha =
          double(next - previous.sample_time_ns) / double(time - previous.sample_time_ns);
      InputBody body;
      for (int i = 0; i < 24; ++i) {
        const V p = (1 - alpha) * position(previous.body[i]) + alpha * position(frame.body[i]);
        const Q q = rotation(previous.body[i]).slerp(alpha, rotation(frame.body[i]));
        body[i].position = {p.x(), p.y(), p.z()};
        body[i].quaternion_xyzw = {q.x(), q.y(), q.z(), q.w()};
      }
      output_ = step(body);
      last_step_ns_ = next;
    }
  }
  previous_input_ = frame;
  return output_;
}
nlohmann::json SmrRetargeter::metadata() const {
  nlohmann::json result = {{"backend", "smr"},
                           {"contract", manifest_.at("contract")},
                           {"manifest_sha256", manifest_hash_},
                           {"model_sha256", manifest_.at("model_sha256")},
                           {"checkpoint_step", manifest_.at("source").at("step")},
                           {"geometry_fingerprint", manifest_.at("geometry_fingerprint")},
                           {"fps", 50},
                           {"source_to_robot_scale", scale_},
                           {"inference_steps", steps_},
                           {"resets", resets_},
                           {"root_z_offset_m", manifest_.at("root_z_offset_m")}};
  result["arm_projection"] = bool(projection_);
  if (projection_ && std::isfinite(projection_->gap()))
    result["arm_min_gap_m"] = projection_->gap();
  result["runtime"] = "onnx_cpu";
  result["source_sha256"] = manifest_.at("source").at("sha256");
  result["onnx_status"] = manifest_.at("source").at("status");
  return result;
}
} // namespace retarget

ROBOT_RETARGET_REGISTER_BACKEND("smr", retarget::SmrRetargeter)
