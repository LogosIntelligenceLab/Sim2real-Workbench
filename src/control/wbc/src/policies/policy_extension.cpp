#include "policy_extension.hpp"
#include "factory.hpp"

#include <ament_index_cpp/get_resources.hpp>
#include <ament_index_cpp/get_resource.hpp>
#include "wbc/joint_layout.hpp"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <dlfcn.h>
#include <filesystem>
#include <set>
#include <stdexcept>

namespace wbc {
namespace {
bool valid_values(const Joints& values, std::size_t count, bool gains = false) {
  return values.size() == count && std::all_of(values.begin(), values.end(), [gains](float value) {
    return std::isfinite(value) && (!gains || value >= 0);
  });
}

bool valid_command(const Command& command, std::size_t count) {
  return valid_values(command.q_target, count) && valid_values(command.dq_target, count) &&
         valid_values(command.tau_ff, count) && valid_values(command.kp, count, true) &&
         valid_values(command.kd, count, true);
}

// Keep the host's admission, reference and damping checks independent of an
// adapter's own handling of missing observations or model failures.
class GuardedTrackingPolicy final : public Policy {
 public:
  GuardedTrackingPolicy(std::unique_ptr<Policy> policy, PolicyExtension& reader, ReferenceBuffer& buffer)
      : policy_(std::move(policy)), reader_(reader), buffer_(buffer),
        pose_(policy_->default_position()), kp_(policy_->kp()), kd_(policy_->kd()) {}

  const Joints& default_position() const override { return pose_; }
  const Joints& kp() const override { return kp_; }
  const Joints& kd() const override { return kd_; }
  bool can_enter(const RobotState& state, const SafetyConfig& safety) override {
    generation_ = buffer_.live_generation();
    if (!generation_) return false;
    try {
      return policy_->can_enter(state, safety);
    } catch (...) {
      return false;
    }
  }
  void enter(const RobotState& state) override {
    fault_.clear();
    try {
      policy_->enter(state);
    } catch (...) {
      fault_ = "external_policy_exception";
    }
  }
  std::optional<Command> step(const RobotState& state, const Axes& axes) override {
    if (!fault_.empty()) return {};
    if (!generation_ || generation_ != buffer_.live_generation()) {
      fault_ = "external_reference_lost";
      return {};
    }
    reader_.begin_step();
    try {
      auto command = policy_->step(state, axes);
      fault_ = policy_->abort_reason();
      if (!fault_.empty()) return {};
      orientation_ = policy_->safety_orientation();
      paused_ = policy_->paused();
      if (reader_.sampled_generation() != generation_ || buffer_.live_generation() != generation_)
        fault_ = "external_reference_lost";
      else if (!command || !valid_command(*command, pose_.size()))
        fault_ = "invalid_external_command";
      else
        return command;
    } catch (...) {
      fault_ = "external_policy_exception";
    }
    return {};
  }
  std::optional<RootOrientation> safety_orientation() const override { return orientation_; }
  bool paused() const override { return paused_; }
  std::string abort_reason() const override { return fault_; }

 private:
  std::unique_ptr<Policy> policy_;
  PolicyExtension& reader_;
  ReferenceBuffer& buffer_;
  // A faulty model step must never change the gains used by passive damping.
  const Joints pose_, kp_, kd_;
  std::uint64_t generation_ = 0;
  std::optional<RootOrientation> orientation_;
  bool paused_ = false;
  std::string fault_;
};
}  // namespace

PolicyCatalog installed_policies() {
  auto result = builtin_policies();
  // A disabled built-in must not be replaced by a plugin with the same ID.
  std::set<std::string> reserved;
  policies::register_builtins([&](const char* id, const Backend&, auto) { reserved.emplace(id); });
  const auto* prefixes = std::getenv("AMENT_PREFIX_PATH");
  if (!prefixes || !*prefixes) return result;
  for (const auto& [id, prefix] : ament_index_cpp::get_resources("robot_wbc_policy")) {
    // Discover metadata only. Never load code for --describe or an unused backend.
    if (reserved.count(id) || id.empty() || id.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") != std::string::npos)
      continue;
    const auto path = std::filesystem::path(prefix) / "lib" / ("lib" + id + ".so");
    std::string marker;
    if (!std::filesystem::is_regular_file(path) ||
        !ament_index_cpp::get_resource("robot_wbc_policy", id, marker)) continue;
    Backend backend{"tracking", "any", true, false, path.string()};
    backend.live_reference_guard = true;
    if (marker != "2" && marker != "2\n") {
      // An invalid overlay must not affect unrelated policies. Numeric ABI 2
      // markers have no hardware declaration and remain simulation-only.
      const auto descriptor = nlohmann::json::parse(marker, nullptr, false);
      if (!descriptor.is_object() || !descriptor.contains("abi_version") || !descriptor.contains("hardware") ||
          !descriptor["abi_version"].is_number_integer() || descriptor["abi_version"] != 2 ||
          !descriptor["hardware"].is_array()) continue;
      try {
        for (const auto& entry : descriptor["hardware"]) {
          HardwareLayout layout{entry.at("robot").get<std::string>(), entry.at("asset").get<std::string>(),
                                entry.at("joint_names").get<std::vector<std::string>>()};
          if (!layout.robot.empty() && !layout.asset.empty() && !layout.joint_names.empty())
            backend.hardware.push_back(std::move(layout));
        }
      } catch (const nlohmann::json::exception&) {
        continue;
      }
    }
    result.emplace(id, std::move(backend));
  }
  return result;
}

PolicyExtension::PolicyExtension(const Backend& backend, ReferenceBuffer& buffer, const std::string& robot)
    : buffer_(buffer), layout_{robot, joint_names(robot)} {
  handle_ = dlopen(backend.library.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (!handle_) throw std::runtime_error(dlerror());
  create_ = reinterpret_cast<CreatePolicyV2>(dlsym(handle_, "sim2real_wbc_create_v2"));
  if (!create_) {
    dlclose(handle_);
    throw std::runtime_error("Missing sim2real_wbc_create_v2: " + backend.library);
  }
}

PolicyExtension::~PolicyExtension() { dlclose(handle_); }

void PolicyExtension::require_inline(const PolicyRegistration& policy) {
  const auto accept = reinterpret_cast<AllowInlineV2>(dlsym(handle_, "sim2real_wbc_allow_inline_v2"));
  const auto& body = robot::description::body_layout(layout_.robot);
  if (!accept || !accept(policy.policy_config.c_str(), &layout_, policy.motion_ros_asset.c_str(), body.driver.c_str()))
    throw std::runtime_error("WBC plugin did not authorize this hardware configuration: " + policy.backend);
}

std::unique_ptr<Policy> PolicyExtension::create(const std::string& yaml) {
  std::unique_ptr<Policy> policy(create_(yaml.c_str(), this, &layout_));
  if (!policy) throw std::runtime_error("WBC plugin returned no policy");
  const auto count = layout_.joints.size();
  if (!valid_values(policy->default_position(), count) || !valid_values(policy->kp(), count, true) ||
      !valid_values(policy->kd(), count, true))
    throw std::runtime_error("Invalid WBC plugin default pose or gains");
  return policy;
}

bool PolicyExtension::sample(unsigned delay_ms, ReferenceFrame* frames, std::size_t count,
                             std::uint64_t& generation) {
  if (delay_ms > 10000) return false;
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  const auto base = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count()
                  - static_cast<std::int64_t>(delay_ms) * 1000000;
  if (!buffer_.sample_window(base, frames, count, generation)) return false;
  sampled_ = generation;
  return true;
}

void PolicyExtension::check(const std::string& yaml, const RobotState& neutral,
                            const SafetyConfig& safety, bool inline_io) {
  struct Offline final : ReferenceReader {
    ReferenceFrame frame;
    bool sampled = false;
    bool sample(unsigned, ReferenceFrame* dest, std::size_t count, std::uint64_t& generation) override {
      if (!dest || !count || count > 512) return false;
      generation = 1;
      sampled = true;
      std::fill_n(dest, count, frame);
      return true;
    }
  } reader;
  reader.frame.joint_pos = neutral.joint_pos;
  reader.frame.root_pos_w = {0, 0, .8f};
  std::unique_ptr<Policy> policy(create_(yaml.c_str(), &reader, &layout_));
  if (!policy || !policy->can_enter(neutral, safety))
    throw std::runtime_error("WBC plugin refused offline entry");
  policy->enter(neutral);
  reader.sampled = false;
  auto result = policy->step(neutral, {});
  const auto orientation = policy->safety_orientation();
  const auto error = orientation ? gravity_orientation_error(neutral.root_quat_wxyz, *orientation) : std::nullopt;
  if (!result || policy->paused() || !policy->abort_reason().empty() || !error ||
      (inline_io && (!reader.sampled || *error > safety.max_orientation_error_rad)))
    throw std::runtime_error("WBC plugin offline step failed");
  if (!valid_command(*result, neutral.joint_pos.size()))
    throw std::runtime_error("Invalid WBC plugin command");
}
namespace policies {
Factory extension_factory() {
  return {
    [](const Request& request) {
      auto& extension = request.runtime.keep<PolicyExtension>(request.backend, *request.runtime.buffer, request.robot);
      const bool hardware = request.runtime.inline_io;
      if (hardware) extension.require_inline(request.policy);
      auto policy = extension.create(request.policy.policy_config);
      if (request.checking || hardware)
        extension.check(request.policy.policy_config, neutral_state(*policy), request.safety, hardware);
      if (hardware || request.policy.require_live_reference)
        policy = std::make_unique<GuardedTrackingPolicy>(std::move(policy), extension, *request.runtime.buffer);
      return policy;
    },
    [](const PolicyRegistration&) { return Artifacts{}; }
  };
}
}  // namespace policies
}  // namespace wbc
