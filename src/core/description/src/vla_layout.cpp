#include <robot_description/vla_layout.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <set>
#include <map>

namespace robot::description {
namespace {
using Names = VlaLayout::Names;
using F = VlaLayout::Field;
void require(bool ok, const std::string& reason) {
  if (!ok) throw std::invalid_argument("Inference io: " + reason);
}
template<class T>
T option(const YAML::Node& node, const std::string& key, const T& fallback) {
  // YAML::as<T>(fallback) can silently accept an invalid channel declaration.
  return node[key] ? node[key].as<T>() : fallback;
}
void unique(const Names& names) {
  require(std::set<std::string>(names.begin(), names.end()).size() == names.size() &&
          std::find(names.begin(), names.end(), "") == names.end(), "duplicate or empty names");
}
std::vector<size_t> permutation(const Names& physical, const Names& model) {
  unique(model);
  require(physical.size() == model.size(), "joint count differs from assembly");
  return joint_mapping(physical, model);
}
void fields(const YAML::Node& list, VlaLayout& io, bool output) {
  struct Entry { F id; const char* label; size_t width; };
  const size_t body = io.joints.size(), left = io.sides[0].names.size(), right = io.sides[1].names.size();
  const std::map<std::string, Entry> known{
    {"body.joint_pos",{F::q,"q",body}}, {"body.joint_vel",{F::dq,"dq",body}},
    {"body.angular_velocity",{F::gyro,"angular_velocity_b",3}},
    {"body.projected_gravity",{F::gravity,"projected_gravity_b",3}},
    {"root.position",{F::position,io.world ? "world_xyz" : "heading_xy_absolute_z",3}},
    {"root.orientation",{F::orientation,io.world ? "world_wxyz" : "yaw_relative_wxyz",4}},
    {"left_hand.joint_pos",{F::left,"left_q",left}}, {"left_hand.joint_vel",{F::left_dq,"left_dq",left}},
    {"right_hand.joint_pos",{F::right,"right_q",right}}, {"right_hand.joint_vel",{F::right_dq,"right_dq",right}}
  };
  require(list.IsSequence() && list.size(), "expected ordered inputs and outputs");
  std::set<F> seen;
  for (const auto& item : list) {
    const auto name = item.as<std::string>();
    const auto it = known.find(name);
    require(it != known.end(), "unknown field " + name);
    const auto [id, label, width] = it->second;
    const bool pose = id == F::position || id == F::orientation;
    require(width && seen.insert(id).second &&
            (output ? pose || id == F::q || id == F::left || id == F::right : !pose),
            "invalid, missing or repeated channel " + name);
    (output ? io.outputs : io.inputs).push_back(id);
    (output ? io.action_layout : io.state_layout).push_back(label + std::to_string(width));
    (output ? io.action_dim : io.state_dim) += width;
  }
  if (output) require(seen.count(F::q) && seen.count(F::position) && seen.count(F::orientation),
                      "outputs must include a complete body and root pose");
}
}  // namespace

VlaLayout read_vla_layout(const YAML::Node& config, const BodyLayout& body,
                          const HandLayout* attached, const std::string& target) {
  // Old local profiles contain only connection settings. Use the shipped model contract.
  const auto spec = config["io"] ? config["io"] : YAML::LoadFile(
      ament_index_cpp::get_package_share_directory("robot_description") +
      "/configs/robots/" + body.robot + "/inference/" + target + ".yaml")["io"];
  require(spec.IsMap(), "missing model specification");
  const std::set<std::string> keys{"representation","stat_key","data_id","body_joints","hands","missing_hands",
      "inputs","outputs","images","history","instruction","root_frame"};
  std::set<std::string> seen;
  for (const auto& kv : spec) {
    const auto key = kv.first.as<std::string>();
    require(keys.count(key) && seen.insert(key).second, "unknown or duplicate key " + key);
  }
  VlaLayout io;
  io.robot = body.robot;
  io.joints = option(spec, "body_joints", body.joints);
  io.body_indices = permutation(body.joints, io.joints);
  io.representation = spec["representation"].as<std::string>();
  io.data_id = option(spec, "data_id", 0);
  io.stat_key = option<std::string>(spec, "stat_key", std::to_string(io.data_id) + "_" + io.representation);
  io.instruction = option(spec, "instruction", true);
  io.history = option<size_t>(spec, "history", 0);
  io.images = option(spec, "images", Names{});
  unique(io.images);
  require(io.images.size() <= 3 && !io.representation.empty() && !io.stat_key.empty() && io.history <= 4096,
          "invalid images, representation or history");
  const auto frame = option<std::string>(spec, "root_frame", "heading_xy_absolute_z");
  require(frame == "world" || frame == "heading_xy_absolute_z", "unknown root_frame");
  io.world = frame == "world";
  const auto missing = option<std::string>(spec, "missing_hands", "reject");
  require(missing == "reject" || missing == "zeros", "invalid missing_hands");
  const auto model = spec["hands"];
  const HandLayout* registered = nullptr;
  if (model && model.IsScalar()) {
    const auto id = model.as<std::string>();
    if (id == "attached") registered = attached;
    else if (id != "none") registered = &hand_layout(assembly_layout(body.robot, id));
  } else if (model) {
    require(model.IsMap(), "hands must select a registered assembly or side names");
    for (const auto& p : model) require(p.first.Scalar()=="left" || p.first.Scalar()=="right", "invalid hand side");
  }
  for (size_t i = 0; i < io.sides.size(); ++i) {
    auto& side = io.sides[i];
    if (attached) side.device = attached->sides[i];
    side.attached = !side.device.joints.empty();
    if (registered) side.names = registered->sides[i].joints;
    if (model && model.IsMap()) side.names = option(model, i ? "right" : "left", Names{});
    if (side.attached) {
      const auto& d = side.device;
      require(d.lower.size() == d.joints.size() && d.upper.size() == d.joints.size(), "missing hand limits");
    }
    if (side.names.empty()) continue;
    if (!side.attached) {
      require(missing == "zeros", "model requires measured " + std::string(i ? "right" : "left") + " hand");
      if (registered) side.device = registered->sides[i];
      else side.device.joints = side.names; // Virtual channels never drive a device.
    }
    side.indices = permutation(side.device.joints, side.names);
  }
  fields(spec["inputs"], io, false);
  fields(spec["outputs"], io, true);
  return io;
}
}  // namespace robot::description
