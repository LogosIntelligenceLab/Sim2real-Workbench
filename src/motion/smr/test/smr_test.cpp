#include "../src/smr_retargeter.hpp"
#include "retarget/core.hpp"
#include "retarget/model_paths.hpp"
#include <algorithm>
#include <cassert>
#include <filesystem>
#include <fstream>
#include <iostream>

using retarget::InputFrame;
InputFrame frame(int step) {
  InputFrame f;
  f.sample_time_ns = 1000000000ULL + step * 20000000ULL;
  f.stream_id = "test";
  const Eigen::Quaterniond q =
      Eigen::Quaterniond(
          Eigen::AngleAxisd(.002 * step, Eigen::Vector3d::UnitZ())) *
      Eigen::Quaterniond(
          Eigen::AngleAxisd(std::acos(-1.) / 2, Eigen::Vector3d::UnitX())) *
      Eigen::Quaterniond(0, 0, 1, 0);
  for (auto &p : f.body) {
    p.position = {.001 * step, 0, 1.};
    p.quaternion_xyzw = {q.x(), q.y(), q.z(), q.w()};
  }
  for (auto chain : {std::array<int, 3>{1, 4, 7}, std::array<int, 3>{2, 5, 8}})
    for (int i = 0; i < 3; ++i)
      f.body[chain[i]].position = {.001 * step, chain[0] == 1 ? .1 : -.1,
                                   .9 - .4 * i};
  return f;
}
void equal(const retarget::Output &a, const retarget::Output &b,
           double tol = 1e-5) {
  assert(a.qpos.size() == 36 && b.qpos.size() == 36);
  for (int i = 0; i < 36; ++i)
    assert(std::abs(a.qpos[i] - b.qpos[i]) < tol);
}
int main(int argc, char **argv) {
  if (argc != 2)
    return 1;
  const std::filesystem::path root = argv[1],
                              manifest =
                                  root / "checkpoints/smr/g1/manifest.json";
  if (!std::filesystem::exists(manifest)) {
    std::cerr << "SMR assets unavailable\n";
    return 77;
  }
  const auto profile = root / "configs/robots/g1/retarget/smr.json";
  retarget::Json c;
  std::ifstream(profile) >> c;
  retarget::resolve_model_paths(c, false, profile.string(), "none");
  assert(std::filesystem::equivalent(c.at("artifact").get<std::string>(),
                                     manifest));
  retarget::Json metadata;
  std::ifstream(manifest) >> metadata;
  retarget::SmrRetargeter fine(c), coarse(c);
  const auto first = fine.solve(frame(0));
  equal(first, coarse.solve(frame(0)));
  assert(fine.metadata().at("arm_projection") == true);
  for (int i = 1; i <= 150; ++i) {
    const auto out = fine.solve(frame(i));
    if (i % 2 == 0)
      equal(out, coarse.solve(frame(i)), 2e-5);
  }
  assert(fine.metadata()["inference_steps"] == 151 &&
         coarse.metadata()["inference_steps"] == 151);
  assert(fine.metadata()["resets"] == 1 && coarse.metadata()["resets"] == 1);
  // Exercise the entire initial window and the next overlapping suffix.
  // Compare all 35 raw channels before projection or joint limits.
  auto diagnostic = c;
  diagnostic["arm_projection"] = false;
  retarget::SmrRetargeter raw_solver(diagnostic);
  std::vector<float> features, predictions;
  for (int i = 0; i < 764; ++i) {
    auto input = frame(i);
    for (int j : {4, 5, 7, 8, 16, 17, 18, 19, 20, 21}) {
      Eigen::Map<Eigen::Quaterniond> q(input.body[j].quaternion_xyzw.data());
      q = Eigen::AngleAxisd(.34 * std::sin(i * .037 + j),
                            Eigen::Vector3d::UnitY()) *
          q;
    }
    raw_solver.solve(input);
    features.insert(features.end(), raw_solver.features().begin(),
                    raw_solver.features().end());
    predictions.insert(predictions.end(), raw_solver.prediction().begin(),
                       raw_solver.prediction().end());
  }
  const auto release = manifest.parent_path() /
                       metadata.at("source").at("model").get<std::string>();
  robot::common::OnnxModel window(release.string(), {{"features", 636 * 85}},
                                  {{"prediction", 636 * 35}});
  float peak = 0;
  for (int start : {0, 128}) {
    const auto from = features.begin() + start * 85;
    const auto expected =
        window.run({{"features", std::vector<float>(from, from + 636 * 85)}});
    for (int j = (start ? 508 : 0) * 35; j < 636 * 35; ++j) {
      const float diff =
          std::abs(expected[0].values.at(j) - predictions.at(start * 35 + j));
      assert(std::isfinite(diff));
      peak = std::max(peak, diff);
    }
  }
  std::cout << "SMR window parity (764 frames) max_abs=" << peak << std::endl;
  assert(peak < 1.e-4f);
  auto reset = frame(0);
  reset.reset = true;
  equal(first, fine.solve(reset));
  const auto count = fine.metadata()["inference_steps"];
  equal(first, fine.solve(frame(0)));
  assert(fine.metadata()["inference_steps"] == count);
  auto pause = frame(20);
  pause.paused = true;
  equal(first, fine.solve(pause));
  assert(fine.metadata()["inference_steps"] == count);
  // Long gaps reset twist and memory; same pose as an independent cold stream.
  auto resumed = frame(30);
  retarget::SmrRetargeter cold(c);
  equal(fine.solve(resumed), cold.solve(resumed));
  auto changed = frame(31);
  changed.stream_id = "new";
  retarget::SmrRetargeter new_stream(c);
  equal(fine.solve(changed), new_stream.solve(changed));
  fine.handover(first.qpos);
  retarget::SmrRetargeter takeover(c);
  equal(fine.solve(frame(32)), takeover.solve(frame(32)));
  bool rejected = false;
  auto bad = frame(33);
  bad.body[0].quaternion_xyzw = {0, 0, 0, 0};
  try {
    fine.solve(bad);
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  assert(rejected);
  auto wrong = c;
  wrong["reference_joint_names"][1] = wrong["reference_joint_names"][0];
  rejected = false;
  try {
    retarget::SmrRetargeter invalid(wrong);
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  assert(rejected);

  // Opposite ankle rotations drive the model past both roll limits.
  auto tilted = frame(0);
  tilted.reset = true;
  for (int foot : {7, 8}) {
    auto &xyzw = tilted.body[foot].quaternion_xyzw;
    Eigen::Map<Eigen::Quaterniond> q(xyzw.data());
    q = Eigen::AngleAxisd(foot == 7 ? -1.6 : 1.6, Eigen::Vector3d::UnitY()) * q;
  }
  const auto limited = raw_solver.solve(tilted);
  const auto projected = fine.solve(tilted);
  assert(fine.prediction() == raw_solver.prediction());
  assert(std::equal(limited.qpos.begin(), limited.qpos.begin() + 7,
                    projected.qpos.begin()));
  const auto model = retarget::load_model(
      robot::description::assembly_layout("g1", "none").simulation_model);
  const auto mapping = robot::description::joint_mapping(
      metadata.at("joint_names"), c.at("reference_joint_names"));
  bool below = false, above = false, inside = false;
  for (std::size_t i = 0; i < mapping.size(); ++i) {
    const auto name = c.at("reference_joint_names").at(i).get<std::string>();
    const int id = mj_name2id(model.get(), mjOBJ_JOINT, name.c_str());
    assert(id >= 0);
    const double raw = fine.prediction().at(mapping[i]);
    const auto *range = model->jnt_range + 2 * id;
    below |= raw < range[0];
    above |= raw > range[1];
    inside |= raw > range[0] && raw < range[1];
    assert(limited.joint_pos.at(i) == std::clamp(raw, range[0], range[1]));
    assert(limited.qpos.at(7 + i) == limited.joint_pos.at(i));
  }
  assert(below && above && inside);
  auto late = frame(0);
  late.sample_time_ns = UINT64_MAX - 20000000;
  equal(first, fine.solve(late));
  late.sample_time_ns = UINT64_MAX;
  fine.solve(late);
  equal(first, fine.solve(reset));
  std::cout << "SMR reset, stream change, handover, pause, duplicate and "
               "25-to-50Hz resampling passed\n";
  return 0;
}
