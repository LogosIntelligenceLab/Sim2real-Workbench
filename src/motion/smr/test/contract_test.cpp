#include "contract.hpp"
#include <cassert>
#include <utility>

int main() {
  auto manifest = smr::contract();
  const auto pairs = manifest.at("window_to_stream_sha256");
  manifest.erase("window_to_stream_sha256");
  manifest.erase("robot");
  manifest["model"] = "stream.onnx";
  for (auto it = pairs.begin(); it != pairs.end(); ++it) {
    manifest["source"] = {{"model", "window.onnx"}, {"sha256", it.key()}};
    manifest["model_sha256"] = it.value();
    smr::validate_contract(manifest, "g1");
  }
  const auto reject = [](const nlohmann::json &invalid, const std::string &robot = "g1") {
    try {
      smr::validate_contract(invalid, robot);
    } catch (const std::invalid_argument &) {
      return;
    }
    assert(false && "Invalid SMR contract accepted");
  };
  reject(manifest, "other");
  auto swapped = manifest;
  std::swap(swapped["joint_names"][0], swapped["joint_names"][1]);
  reject(swapped);
  for (const auto &key : {"geometry_fingerprint", "model_sha256", "model"}) {
    auto bad = manifest;
    bad[key] = "unexpected";
    reject(bad);
  }
  auto scaled = manifest;
  scaled["robot_leg_length_m"] = 2.0;
  reject(scaled);
  auto offset = manifest;
  offset["points"][0][0] = 0.1;
  reject(offset);
  auto missing = manifest;
  missing.erase("frames");
  reject(missing);
}
