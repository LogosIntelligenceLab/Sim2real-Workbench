#include "retarget/ik_retargeter.hpp"
#include "retarget/backend.hpp"
#include <robot_description/body.hpp>
#ifdef ROBOT_RETARGET_WITH_UMR
#include "umr_retargeter.hpp"
#endif
#include <stdexcept>

namespace retarget {
namespace {
template<class T>
std::unique_ptr<Retargeter> create(const Json& config) {
  return std::make_unique<T>(config);
}
struct Backend {
  const char* name;
  HeightMode height;
  std::unique_ptr<Retargeter> (*create)(const Json&);
};
constexpr Backend backends[] = {
    {"ik", IKRetargeter::height_mode, create<IKRetargeter>},
    {"gmr", IKRetargeter::height_mode, create<IKRetargeter>},
#ifdef ROBOT_RETARGET_WITH_UMR
    {"umr", UmrRetargeter::height_mode, create<UmrRetargeter>},
#endif
};
}  // namespace

HeightMode height_mode(const std::string& id) {
  for (const auto& backend : backends)
    if (id == backend.name) return backend.height;
  // Older plugins used automatic estimation. Never mix an overlay's factory
  // with the height declaration of a different installation.
  std::string abi, version_prefix, mode, mode_prefix;
  const auto* prefixes = std::getenv("AMENT_PREFIX_PATH");
  if (!prefixes || !*prefixes || !robot::common::backend_identifier(id) ||
      !ament_index_cpp::get_resource("robot_retarget_backends", id, abi, &version_prefix) ||
      !ament_index_cpp::get_resource("robot_retarget_height_modes", id, mode, &mode_prefix) ||
      version_prefix != mode_prefix)
    return HeightMode::optional;
  if (!mode.empty() && mode.back() == '\n') mode.pop_back();
  for (auto value : {HeightMode::none, HeightMode::optional, HeightMode::required})
    if (mode == height_mode_name(value)) return value;
  throw std::invalid_argument("Invalid Retarget height mode for " + id);
}

std::vector<std::string> available_retargeters() {
  std::vector<std::string> result;
  for (const auto& backend : backends) result.emplace_back(backend.name);
  for (const auto& id : robot::common::backend_ids("robot_retarget"))
    if (id != "ik" && id != "gmr" && id != "umr") result.push_back(id);
  return result;
}
std::unique_ptr<Retargeter> make_retargeter(const Json& config) {
  const auto name = config.value("backend", std::string("ik"));
  for (const auto& backend : backends)
    if (name == backend.name) return backend.create(config);
  if (name == "umr") throw std::invalid_argument("UMR backend requires ROBOT_RETARGET_WITH_UMR=ON at build time");
  const auto robot_id = config.at("robot").get<std::string>();
  const auto& layout = robot::description::body_layout(robot_id);
  if (layout.robot != robot_id || config.at("reference_joint_names") != layout.joints)
    throw std::invalid_argument("Retarget backend and robot layout disagree");
  return robot::common::load_backend<Retargeter>("robot_retarget", name, config);
}
}  // namespace retarget
