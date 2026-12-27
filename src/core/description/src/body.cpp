#include <robot_description/body.hpp>
#include <robot_description/defaults.hpp>
#include "bundled.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ament_index_cpp/get_resource.hpp>
#include <ament_index_cpp/get_resources.hpp>
#include <nlohmann/json.hpp>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>

namespace robot::description {
namespace {
namespace fs = std::filesystem;
using Json = nlohmann::json;
using List = std::vector<std::string>;

void require(bool ok, const std::string& message) {
  if (!ok) throw std::invalid_argument("Robot profile: " + message);
}
bool identifier(const std::string& value) {
  return !value.empty() && value.size() <= 64 && value.front() >= 'a' && value.front() <= 'z' &&
      value.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") == std::string::npos;
}

Json read_profile(std::istream& file) {
  std::vector<std::set<std::string>> keys;
  return Json::parse(file, [&](int, Json::parse_event_t event, Json& value) {
    if (event == Json::parse_event_t::object_start) keys.emplace_back();
    if (event == Json::parse_event_t::object_end) keys.pop_back();
    if (event == Json::parse_event_t::key) {
      const auto key = value.get<std::string>();
      require(keys.back().insert(key).second, "duplicate field " + key);
    }
    return true;
  });
}

std::string resource(const Json& j, const fs::path& directory, const char* field, bool builtin) {
    if (!j.contains(field) || directory.empty()) return {};
    const fs::path path(j.at(field).get<std::string>());
    require(!path.empty() && !path.is_absolute() && std::find(path.begin(), path.end(), "..") == path.end() &&
            path.string().find('\0') == std::string::npos, "invalid relative path in " + std::string(field));
    const auto absolute = (directory / path).lexically_normal();
    if (!builtin) require(fs::is_regular_file(absolute), "missing file " + absolute.string());
    return absolute.string();
}

BodyLayout parse(const Json& j, const fs::path& directory, bool builtin) {
  static const std::set<std::string> fields{
      "schema_version", "robot", "vendor", "label", "asset", "joints", "motor_ids", "root_body",
      "root_joint", "support_body", "lower_body", "feet", "hands", "support_height", "driver",
      "simulation_model", "scene_model", "ik_model", "hand_model", "reference_config", "retarget_config", "planner_config", "vla_config", "wbc_config", "voice_provider", "temperature_provider", "smpl",
      "require_wbc", "require_velocity", "pico_guide", "voice_dependency", "dataset_export"};
  static const std::set<std::string> bundled_features{
      "planner", "vla", "raw_recording"};
  require(j.at("schema_version").is_number_integer() && j.at("schema_version") == 1, "unsupported schema");
  for (const auto& item : j.items())
    require(fields.count(item.key()) || (builtin && bundled_features.count(item.key())),
            "unsupported field " + item.key());
  BodyLayout body;
  body.robot = j.at("robot").get<std::string>();
  body.vendor = j.at("vendor").get<std::string>();
  body.asset = j.at("asset").get<std::string>();
  body.driver = j.value("driver", "");
  body.label = j.value("label", body.robot);
  require(identifier(body.robot) && identifier(body.asset) && identifier(body.vendor) &&
          (body.driver.empty() || identifier(body.driver)) && !body.label.empty(), "invalid ID or label");
  body.joints = j.at("joints").get<List>();
  require(!body.joints.empty(), "expected at least one controlled joint");
  std::set<std::string> names;
  for (const auto& name : body.joints)
    require(!name.empty() && name.find('\0') == std::string::npos && names.insert(name).second,
            "empty or duplicate joint " + name);
  if (j.contains("motor_ids")) {
    require(j.at("motor_ids").is_array() && j.at("motor_ids").size() == body.size(), "motor count mismatch");
    std::set<std::size_t> motors;
    for (const auto& motor : j.at("motor_ids")) {
      require(motor.is_number_unsigned() && motors.insert(motor.get<std::size_t>()).second, "invalid motor ID");
      body.motor_ids.push_back(motor.get<std::size_t>());
    }
  }
  body.root_body = j.at("root_body").get<std::string>();
  body.root_joint = j.value("root_joint", "floating_base_joint");
  body.support_body = j.value("support_body", body.root_body);
  body.support_height = j.value("support_height", 3.);
  require(!body.root_body.empty() && !body.root_joint.empty() && !body.support_body.empty() &&
          std::isfinite(body.support_height) && body.support_height > 0., "invalid root or support");
  body.lower_body = j.value("lower_body", List{});
  body.feet = j.value("feet", List{});
  body.hands = j.value("hands", List{});
  for (const auto& joint : body.lower_body)
    require(names.count(joint), "unknown lower-body joint " + joint);
  auto provider = [&](const char* field) {
    const auto value = j.value(field, "");
    if (value.empty()) return value;
    const auto slash = value.find('/');
    require(slash != std::string::npos && identifier(value.substr(0, slash)) &&
            identifier(value.substr(slash + 1)), std::string("expected package/executable in ") + field);
    return value;
  };
  body.voice_provider = provider("voice_provider");
  body.temperature_provider = j.value("temperature_provider", "");
  require(body.temperature_provider.empty() || identifier(body.temperature_provider), "invalid temperature driver ID");
  body.voice = !body.voice_provider.empty();
  body.voice_dependency = provider("voice_dependency");
  body.require_velocity = j.value("require_velocity", false);
  body.require_wbc = j.value("require_wbc", false);
  body.pico_guide = j.value("pico_guide", false);
  body.raw_recording = j.value("raw_recording", false);
  body.planner = j.value("planner", false) || j.contains("planner_config");
  body.vla = j.value("vla", false) || j.contains("vla_config");
  body.smpl = j.value("smpl", false);
  body.dataset_export = j.value("dataset_export", false);
  auto resolve = [&](const char* field) { return resource(j, directory, field, builtin); };
  body.ik_model = resolve("ik_model");
  body.hand_model = resolve("hand_model");
  body.simulation_model = resolve("simulation_model");
  body.reference_config = resolve("reference_config");
  body.retarget_config = resolve("retarget_config");
  body.planner_config = resolve("planner_config");
  body.vla_config = resolve("vla_config");
  body.wbc_config = resolve("wbc_config");
  return body;
}

struct Assembly {
  BodyLayout body;
  HandLayout hands;
};

Assembly bare(const Json& profile, const fs::path& directory, bool builtin) {
  Assembly result;
  result.body = parse(profile, directory, builtin);
  result.hands.scene_model = resource(profile, directory, "scene_model", builtin);
  return result;
}

HandSide parse_side(const Json& side, const BodyLayout& body) {
  static const std::set<std::string> fields{"joints","lower","upper","rest","tolerance"};
  for (const auto& item : side.items())
    require(fields.count(item.key()), "unsupported hand field " + item.key());
  HandSide result{side.at("joints").get<List>(), side.at("lower").get<std::vector<float>>(),
                  side.at("upper").get<std::vector<float>>(), side.at("rest").get<std::vector<float>>(),
                  side.value("tolerance", 0.f)};
  const auto n = result.joints.size();
  require(n && result.lower.size() == n && result.upper.size() == n && result.rest.size() == n,
          "inconsistent hand joint counts");
  require(std::isfinite(result.tolerance) && result.tolerance >= 0, "invalid hand tolerance");
  std::set<std::string> names(body.joints.begin(), body.joints.end());
  for (size_t i = 0; i < n; ++i) {
    const auto& name = result.joints[i];
    require(!name.empty() && name.find('\0') == std::string::npos && names.insert(name).second,
            "invalid hand joint " + name);
    const auto lo = result.lower[i], hi = result.upper[i], rest = result.rest[i];
    require(std::isfinite(lo) && std::isfinite(hi) && std::isfinite(rest) &&
            lo < hi && lo <= rest && rest <= hi, "invalid hand limits for " + name);
  }
  return result;
}

Assembly attach(const BodyLayout& base, const Json& j, const fs::path& directory, bool builtin) {
  static const std::set<std::string> fields{
      "schema_version","robot","body_asset","id","asset","label","driver","left","right",
      "simulation_model","scene_model","hand_model","hand_mapping",
      "reference_config","retarget_config","planner_config","vla_config","wbc_config"};
  for (const auto& item : j.items())
    require(fields.count(item.key()) || (builtin && item.key() == "legacy_default"),
            "unsupported assembly field " + item.key());
  require(j.at("schema_version").is_number_integer() && j.at("schema_version") == 1 &&
          j.at("robot") == base.robot && j.at("body_asset") == base.asset,
          "hand assembly requires a matching body and asset");
  Assembly assembly{base, {}};
  auto& body = assembly.body;
  auto& hands = assembly.hands;
  body.hand_id = j.at("id").get<std::string>();
  body.hand_label = j.value("label", body.hand_id);
  body.hand_asset = j.at("asset").get<std::string>();
  body.hand_assembly = true;
  hands.driver = j.value("driver", "");
  require(identifier(body.hand_id) && body.hand_id != "none" && identifier(body.hand_asset) &&
          !body.hand_label.empty() && (hands.driver.empty() || identifier(hands.driver)),
          "invalid hand identity");
  auto resolve = [&](const char* field) { return resource(j, directory, field, builtin); };
  body.simulation_model = resolve("simulation_model");
  body.hand_model = resolve("hand_model");
  hands.mapping = resolve("hand_mapping");
  hands.scene_model = resolve("scene_model");
  if (j.contains("reference_config")) body.reference_config = resolve("reference_config");
  if (j.contains("retarget_config")) body.retarget_config = resolve("retarget_config");
  if (j.contains("planner_config")) body.planner_config = resolve("planner_config");
  if (j.contains("wbc_config")) body.wbc_config = resolve("wbc_config");
  body.planner = base.planner || !body.planner_config.empty();
  // Platform export derives dimensions from recorded joints. Raw body transport and VLA remain explicit.
  if (!builtin || !j.value("legacy_default", false)) {
    body.raw_recording = false;
    body.vla_config = resolve("vla_config");
    body.vla = !body.vla_config.empty();
  }
  require(j.contains("left") || j.contains("right"), "empty hand assembly");
  if (j.contains("left")) hands.sides[0] = parse_side(j.at("left"), base);
  if (j.contains("right")) hands.sides[1] = parse_side(j.at("right"), base);
  return assembly;
}

struct Catalog {
  std::map<std::string, Assembly> by_asset;
  std::map<std::string, std::string> robots, tools, errors;

  const Assembly* find(const std::string& name) const {
    auto r = robots.find(name);
    auto it = by_asset.find(r == robots.end() ? name : r->second);
    return it == by_asset.end() ? nullptr : &it->second;
  }
  bool reserved(const std::string& name) const {
    return find(name) || tools.count(name);
  }
  void add(Assembly assembly) {
    const auto& body = assembly.body;
    auto asset = body.reference_asset(body.hand_assembly);
    if (body.hand_assembly) tools.emplace(body.robot + "_" + body.hand_id, asset);
    else robots.emplace(body.robot, asset);
    by_asset.emplace(asset, std::move(assembly));
  }
};

const Catalog& defaults() {
  static const auto catalog = [] {
    Catalog result;
    fs::path directory;
    try { directory = ament_index_cpp::get_package_share_directory("robot_description"); }
    catch (const std::exception&) {}
    for (const auto* text : bundled) result.add(bare(Json::parse(text), directory, true));
    for (const auto* text : bundled_hands) {
      const auto profile = Json::parse(text);
      const auto robot = profile.at("robot").get<std::string>();
      const auto& current = result.by_asset.at(result.robots.at(robot)).body;
      const auto& base = result.by_asset.at(current.asset).body;
      auto assembly = attach(base, profile, directory, true);
      require(!result.reserved(assembly.body.hand_asset) &&
              !result.reserved(robot + "_" + assembly.body.hand_id), "duplicate bundled assembly");
      if (profile.value("legacy_default", false)) {
        require(!current.hand_assembly, "multiple default hands for " + robot);
        result.robots.at(robot) = assembly.body.hand_asset;
      }
      result.add(std::move(assembly));
    }
    return result;
  }();
  return catalog;
}

fs::path package_dir(const std::string& type, const std::string& id, const std::string& prefix) {
  std::string package;
  require(ament_index_cpp::get_resource(type, id, package), "invalid registration " + id);
  if (!package.empty() && package.back() == '\n') package.pop_back();
  require(identifier(package), "invalid registering package for " + id);
  return fs::absolute(fs::path(prefix) / "share" / package);
}

const Catalog& extensions() {
  static const auto catalog = [] {
    Catalog result;
    const char* path = std::getenv("AMENT_PREFIX_PATH");
    if (!path || !*path) return result;
    for (const bool hand : {false, true}) {
      const std::string type = hand ? "robot_hand_assemblies" : "robot_bodies";
      const auto registrations = ament_index_cpp::get_resources(type);
      std::map<std::string, Assembly> candidates;
      std::map<std::string, std::string> owners;
      for (const auto& entry : registrations) owners.emplace(entry.first, entry.first);
      for (const auto& [id, prefix] : registrations) {
        try {
          require((hand ? id.size() <= 129 && id.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") == std::string::npos
                        : identifier(id)) && !defaults().reserved(id) && !result.reserved(id),
                  "invalid or reserved registration " + id);
          const auto directory = package_dir(type, id, prefix);
          const auto file = hand ? directory / "hands" / (id + ".json") : directory / "robot.json";
          std::ifstream input(file);
          require(input.good(), "cannot read " + file.string());
          const auto profile = read_profile(input);
          Assembly candidate;
          if (hand) {
            const auto robot = profile.at("robot").get<std::string>();
            const auto* base = defaults().find(robot);
            if (base) base = defaults().find(base->body.asset);
            else base = result.find(robot);
            require(base && base->body.robot == robot && !base->body.hand_assembly, "unknown robot " + robot);
            candidate = attach(base->body, profile, directory, false);
          } else {
            candidate = bare(profile, directory, false);
            // Built-in transports depend on their compiled motor maps, even
            // when this installation has omitted the actual SDK.
            if (!candidate.body.driver.empty())
              for (const auto& [key, item] : defaults().by_asset)
                require(item.body.driver != candidate.body.driver, "reserved built-in transport");
          }
          const auto& body = candidate.body;
          const auto& asset = body.reference_asset(hand);
          require(id == (hand ? body.robot + "_" + body.hand_id : body.robot) &&
                  !defaults().reserved(asset) && !result.reserved(asset),
                  "registration mismatch or reserved asset " + id);
          const auto& owner = owners.emplace(asset, id).first->second;
          if (owner != id) result.errors[id] = result.errors[owner] = "name collision: " + asset;
          candidates.emplace(id, std::move(candidate));
        } catch (const std::exception& error) {
          result.errors[id] = error.what();
        }
      }
      for (auto& [id, candidate] : candidates)
        if (!result.errors.count(id)) result.add(std::move(candidate));
    }
    return result;
  }();
  return catalog;
}
}  // namespace

const BodyLayout& body_layout(const std::string& name) {
  if (const auto* found = defaults().find(name)) return found->body;
  if (const auto* found = extensions().find(name)) return found->body;
  if (auto error = extensions().errors.find(name); error != extensions().errors.end())
    throw std::invalid_argument("Robot " + name + ": " + error->second);
  throw std::invalid_argument("Unknown robot body layout: " + name);
}

const BodyLayout& assembly_layout(const std::string& robot, const std::string& hand_id) {
  const auto& base = body_layout(robot);
  require(base.robot == robot, "expected a robot ID");
  if (hand_id.empty() || hand_id == "none") return body_layout(base.asset);
  const auto key = robot + "_" + hand_id;
  for (const auto* catalog : {&defaults(), &extensions()}) {
    if (const auto found = catalog->tools.find(key); found != catalog->tools.end()) {
      const auto& body = catalog->by_asset.at(found->second).body;
      if (body.robot == robot && body.hand_id == hand_id) return body;
    }
  }
  if (auto error = extensions().errors.find(key); error != extensions().errors.end())
    throw std::invalid_argument("Hand " + key + ": " + error->second);
  throw std::invalid_argument("Unknown hand assembly " + key);
}

const HandLayout& hand_layout(const BodyLayout& layout) {
  const auto& asset = layout.reference_asset(layout.hand_assembly);
  if (const auto* found = defaults().find(asset)) return found->hands;
  return extensions().by_asset.at(asset).hands;
}

std::string startup_driver(const std::string& robot) {
  const auto* builtin = defaults().find(robot);
  return builtin && builtin->body.robot == robot ? builtin->body.driver : "";
}

std::vector<std::string> body_ids() {
  List ids;
  for (const auto* catalog : {&defaults(), &extensions()})
    for (const auto& entry : catalog->robots) ids.push_back(entry.first);
  return ids;
}

std::vector<std::string> hand_ids(const std::string& robot) {
  List ids;
  for (const auto* catalog : {&defaults(), &extensions()})
    for (const auto& entry : catalog->by_asset) {
      const auto& b = entry.second.body;
      if (b.robot == robot && b.hand_assembly) ids.push_back(b.hand_id);
    }
  return ids;
}
}  // namespace robot::description
