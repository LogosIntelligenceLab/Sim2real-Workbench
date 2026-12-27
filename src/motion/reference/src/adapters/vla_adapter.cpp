#include "reference/vla_adapter.hpp"
#include "reference/vla_backend.hpp"
#include <yaml-cpp/yaml.h>

namespace reference {
VlaHands validated_hands(const Effectors& effectors, const robot::description::HandLayout* layout) {
  VlaHands result;
  size_t expected = 0;
  if (layout) for (size_t side = 0; side < result.size(); ++side) {
    const auto& spec = layout->sides[side];
    if (spec.joints.empty()) continue;
    ++expected;
    const auto name = side ? "right_hand" : "left_hand";
    const auto it = std::find_if(effectors.begin(), effectors.end(), [&](const auto& h){ return h.name == name; });
    if (it == effectors.end() || !it->valid || it->joint_names != spec.joints ||
        it->joint_pos.size() != spec.joints.size())
      throw std::invalid_argument("Invalid VLA hand layout");
    result[side] = it->joint_pos;
    for (size_t i = 0; i < result[side].size(); ++i) {
      auto& q = result[side][i];
      if (!std::isfinite(q) || q < spec.lower[i] - spec.tolerance || q > spec.upper[i] + spec.tolerance)
        throw std::invalid_argument("Invalid VLA hand target");
      q = std::clamp(q, spec.lower[i], spec.upper[i]);
    }
  }
  if (effectors.size() != expected)
    throw std::invalid_argument("VLA hand assembly mismatch");
  return result;
}

namespace {
constexpr char builtin[] = "sim2real_g1_vla_v1";
constexpr char endpoint_robot[] = "g1";
using Limits = std::vector<std::array<double, 2>>;

class Extension final : public VlaWorker {
 public:
  Extension(std::string id, VlaBackendConfig config, const rclcpp::Node::SharedPtr& node,
            const robot::description::HandLayout* layout)
      : id_(std::move(id)), config_(std::move(config)), layout_(layout),
        backend_(robot::common::load_backend<VlaBackend>("robot_reference", id_, config_)) {
    if (node) backend_->start(node);
  }
  bool observations_ready() const override { return backend_->observations_ready(); }
  std::optional<VlaHands> measured_hands() const override {
    if (config_.hand_id.empty() || !observations_ready()) return {};
    try {
      const auto sample = backend_->measured_hands();
      if (sample.empty()) return {};
      return validated_hands(sample, layout_);
    } catch (const std::exception& e) {
      error_ = e.what();
      return {};
    }
  }
  bool submit(uint64_t epoch, const Pose& anchor, const std::string& instruction, const RtcRequest&) override {
    if (pending_ || !observations_ready() || !backend_->submit(epoch, anchor, instruction)) return false;
    pending_ = epoch;
    ++requests_;
    return true;
  }
  std::optional<VlaResult> take() override {
    if (!pending_) return {};
    try {
      auto response = backend_->take();
      if (!response || response->epoch != *pending_) return {};
      if (response->frames.empty() || response->frames.size() > 4096 ||
          !std::isfinite(response->fps) || response->fps < 1 || response->fps > 50)
        throw std::invalid_argument("Invalid VLA prediction horizon or rate");
      VlaResult out{};
      out.epoch = *pending_;
      out.contract = {response->frames.size(), 0, response->fps};
      for (auto& frame : response->frames) {
        auto& body = frame.body;
        if (body.q.size() != config_.limits.size()) throw std::invalid_argument("VLA joint count mismatch");
        validate(body);
        for (size_t i = 0; i < body.q.size(); ++i)
          if (body.q[i] < config_.limits[i][0] || body.q[i] > config_.limits[i][1])
            throw std::invalid_argument("VLA joint outside limits: " + config_.joint_names[i]);
        body.orientation = normalize(body.orientation);
        out.frames.push_back({std::move(body), validated_hands(frame.hands, layout_)});
      }
      error_.clear();
      pending_.reset();
      ++completed_;
      return out;
    } catch (const std::exception& e) {
      error_ = e.what();
      invalidate();
      return {};
    }
  }
  bool awaiting_result() const override { return pending_.has_value(); }
  void record_published(const robot_interfaces::msg::RobotReference& m) override { backend_->record_published(m); }
  void invalidate() override { pending_.reset(); backend_->invalidate(); }
  nlohmann::json status() const override {
    return {{"protocol", id_}, {"rtc", false}, {"requests", requests_}, {"completed", completed_},
            {"in_flight", awaiting_result()}, {"error", error_}};
  }

 private:
  std::string id_;
  mutable std::string error_;
  VlaBackendConfig config_;
  const robot::description::HandLayout* layout_;
  std::unique_ptr<VlaBackend> backend_;
  std::optional<uint64_t> pending_;
  uint64_t requests_ = 0, completed_ = 0;
};
}  // namespace

// The built-in remote client exposes editable connection and RTC settings.
// Independent policy plugins retain their own configuration contract.
nlohmann::json vla_endpoint() {
  if (!SIM2REAL_WITH_VLA) return nlohmann::json::object();
  return {{"protocol", builtin}, {"robot", endpoint_robot},
          {"configurable_io", true}};
}

std::vector<std::string> available_vla_backends() {
  auto ids = robot::common::backend_ids("robot_reference");
  ids.erase(std::remove(ids.begin(), ids.end(), builtin), ids.end());
  if (SIM2REAL_WITH_VLA) ids.insert(ids.begin(), builtin);
  return ids;
}

VlaAdapter load_vla(const std::string& path, const robot::description::BodyLayout& layout,
                    const Limits& limits, bool hands, const std::string& target,
                    const VlaOverrides& options, rclcpp::Node::SharedPtr node, bool inspect_only) {
  const auto v = YAML::LoadFile(path);
  const auto protocol = v["protocol"].as<std::string>(builtin);
  VlaAdapter adapter;
  const auto hand_id = hands ? layout.hand_id : std::string{};
  const auto* hand_layout = hands ? &robot::description::hand_layout(layout) : nullptr;
  if (v["allowed_targets"]) {
    const auto targets = v["allowed_targets"].as<std::vector<std::string>>();
    if (std::find(targets.begin(), targets.end(), target) == targets.end())
      throw std::invalid_argument("VLA configuration forbids this target");
  }
  if ((v["robot"] && v["robot"].as<std::string>() != layout.robot) ||
      (v["asset"] && v["asset"].as<std::string>() != layout.reference_asset(hands)) ||
      (v["joint_names"] && v["joint_names"].as<std::vector<std::string>>() != layout.joints) ||
      (v["hand_id"] && v["hand_id"].as<std::string>() != hand_id))
    throw std::invalid_argument("VLA configuration disagrees with robot, hand assembly or joint order");
  if (protocol != builtin) {
    const auto ids = available_vla_backends();
    if (std::find(ids.begin(), ids.end(), protocol) == ids.end())
      throw std::invalid_argument("Unknown remote policy protocol: " + protocol);
    if (v["schema_version"].as<int>() != 1 || !v["robot"] || !v["joint_names"] ||
        !v["allowed_targets"] || (!hand_id.empty() && !v["hand_id"]))
      throw std::invalid_argument("External VLA needs an explicit robot, joint order, assembly and allowed targets");
    if (options.rtc || options.prefix || options.execution || options.host || options.port ||
        v["enable_rtc"].as<bool>(false))
      throw std::invalid_argument("Configure the external VLA backend in its own YAML");
    VlaBackendConfig config{path, layout.robot, layout.reference_asset(hands), target, hand_id,
                            layout.joints, limits};
    adapter.endpoint = protocol;
    adapter.instruction = v["instruction"].as<std::string>("");
    if (!inspect_only) adapter.worker = std::make_unique<Extension>(protocol, std::move(config), node, hand_layout);
    return adapter;
  }
#if SIM2REAL_WITH_VLA
  if (layout.robot != endpoint_robot || limits.size() != layout.joints.size())
    throw std::invalid_argument("G1 protocol requires a registered G1 body");
  VlaConfig c;
  c.io = robot::description::read_vla_layout(v, layout, hand_layout, target);
  c.simulator = target == "simulator";
  c.state_format = v["state_format"].as<std::string>(c.state_format);
  c.rtc_prefix_steps = v["rtc_prefix_steps"].as<size_t>(c.rtc_prefix_steps);
  c.rtc_execution_steps = v["rtc_execution_steps"].as<size_t>(c.rtc_execution_steps);
  c.enable_rtc = v["enable_rtc"].as<bool>(false);
  if (options.rtc) {
    if (*options.rtc < 0 || *options.rtc > 1) throw std::invalid_argument("Invalid RTC switch");
    c.enable_rtc = *options.rtc;
  }
  if (options.execution) {
    if (*options.execution < 1) throw std::invalid_argument("Invalid execution steps");
    c.rtc_execution_steps = *options.execution;
  }
  if (options.prefix) {
    if (*options.prefix < 0) throw std::invalid_argument("Invalid prefix steps");
    c.rtc_prefix_steps = *options.prefix;
  }
  if (c.rtc_prefix_steps > 4095 || !c.rtc_execution_steps || c.rtc_execution_steps > 4096 - c.rtc_prefix_steps)
    throw std::invalid_argument("Invalid VLA RTC configuration");
  c.host = options.host ? *options.host : v["host"].as<std::string>();
  c.port = options.port ? *options.port : v["port"].as<unsigned short>();
  c.timeout_s = v["timeout_s"].as<double>();
  c.max_age_s = v["max_age_s"].as<double>();
  c.max_skew_s = v["max_skew_s"].as<double>();
  c.image_topic = v["image_topic"].as<std::string>(c.image_topic);
  if (v["wrist_image_topics"]) c.wrist_image_topics = v["wrist_image_topics"].as<decltype(c.wrist_image_topics)>();
  c.state_topic = v["state_topic"].as<std::string>();
  if (v["hand_topics"]) c.hand_topics = v["hand_topics"].as<decltype(c.hand_topics)>();
  if (c.simulator && c.state_format != "robot_state")
    throw std::invalid_argument("Simulation requires robot_state observations");
  adapter.rtc = c.enable_rtc;
  adapter.prefix = c.rtc_prefix_steps;
  adapter.execution = c.rtc_execution_steps;
  adapter.endpoint = "ws://" + c.host + ":" + std::to_string(c.port);
  adapter.instruction = v["instruction"].as<std::string>("");
  if (node) adapter.worker = make_vla_worker(node, std::move(c), limits);
  return adapter;
#else
  throw std::invalid_argument("Built-in sim2real_g1_vla_v1 is disabled");
#endif
}
}  // namespace reference
