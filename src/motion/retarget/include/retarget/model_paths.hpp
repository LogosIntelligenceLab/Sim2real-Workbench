#pragma once
#include <robot_description/defaults.hpp>
#include "retarget/core.hpp"
#include <robot_description/body.hpp>
#include <cstdlib>
#include <filesystem>
#include <hand_mapping/mapper.hpp>
#include <optional>
#include <string>

namespace retarget {
struct AssetSpec {
  const char* variable;
  const char* manifest;
  const char* robot;
};
inline const AssetSpec* asset_spec(const std::string& backend) {
  static constexpr AssetSpec umr{"ROBOT_RETARGET_UMR_ASSETS","umr-g1-smplh/manifest.json","g1"};
  if (backend=="umr") return &umr;
  return nullptr;
}

inline const robot::description::BodyLayout& selected_layout(
    const std::string& robot, const std::optional<std::string>& hand_id) {
  return hand_id ? robot::description::assembly_layout(robot, *hand_id)
                 : robot::description::body_layout(robot);
}

inline void resolve_model_paths(Json &config, bool viewer_with_hands = false,
                                const std::string &config_path = "",
                                const std::optional<std::string>& hand_id = {}) {
  namespace fs = std::filesystem;
  const auto& layout = selected_layout(config.value("robot", std::string(robot::description::legacy_robot)), hand_id);
  const auto backend = config.value("backend", std::string("ik"));
  if (viewer_with_hands && !layout.hand_assembly)
    throw std::invalid_argument("No hand assembly for " + layout.robot);
  const auto resolve = [&](Json& field, const std::string& fallback, const char* variable = nullptr) {
    const auto path = field.is_null() ? std::string() : field.get<std::string>();
    if (path.empty() || path.rfind("${", 0) == 0) {
      const auto* env = variable && !path.empty() ? std::getenv(variable) : nullptr;
      field = env && *env ? std::string(env) : fallback;
    } else if (!config_path.empty() && fs::path(path).is_relative()) {
      // Installed profile directories can be symlinks. Resolve the directory
      // before applying ".." in a profile-relative checkpoint path.
      const auto directory = fs::weakly_canonical(fs::absolute(config_path).parent_path());
      field = (directory / path).lexically_normal().string();
    }
  };
  // The layout owns the model paths. A solver can omit the IK model entirely.
  resolve(config["ik_model"], layout.ik_model.empty() ? layout.simulation_model : layout.ik_model,
          "ROBOT_RETARGET_IK_MODEL");
  const auto& ik = config.at("ik_model").get_ref<const std::string&>();
  if (ik.empty() && (backend == "gmr" || backend == "ik"))
    throw std::invalid_argument("Missing IK model for " + layout.robot);
  resolve(config["mjcf_path"], viewer_with_hands ? layout.simulation_model : ik,
          "ROBOT_RETARGET_VIEWER_MODEL");
  if (!config.contains("viewer_track_body_names"))
    config["viewer_track_body_names"] = Json::array({layout.root_body});
  if (layout.hand_assembly) {
    resolve(config["hand_model"], layout.hand_model, "ROBOT_RETARGET_HAND_MODEL");
    hand_mapping::load_defaults(layout, config);
  }
  if (config.contains("artifact")) {
    resolve(config["artifact"], {});
    if (config["artifact"] == "") throw std::invalid_argument("Missing Retarget artifact path");
  }

  const auto* spec = asset_spec(backend);
  if (!spec) return;
  auto& parameters = config.at(backend);
  auto& assets = parameters.at("assets");
  // The launcher supplies a workspace root, never a model for another robot.
  // Explicit paths and backend-specific overrides take precedence.
  const char* root = std::getenv("ROBOT_RETARGET_CHECKPOINT_ROOT");
  const bool bundled = layout.robot == spec->robot;
  std::string manifest;
  if (bundled && root && *root) manifest = (fs::path(root) / spec->manifest).string();
  // An explicit asset path is mandatory outside the bundled UMR profile.
  resolve(assets, manifest, bundled ? spec->variable : nullptr);
  if (assets == "")
    throw std::runtime_error("Set the UMR assets path to the matching manifest.json");
  // The UMR correspondence manifest pins the training MJCF, regardless
  // of the currently attached hands. Explicit solver paths still take precedence.
  const auto& training_layout = robot::description::body_layout(layout.robot);
  resolve(parameters.at("robot_model"), training_layout.simulation_model);
}
}  // namespace retarget
