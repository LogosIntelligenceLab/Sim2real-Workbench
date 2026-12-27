#include "wbc/core.hpp"
#include "wbc/joint_layout.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace wbc {
namespace {
void check_command(const Command& command) {
  for (const Joints* values : {&command.q_target, &command.dq_target,
                                &command.tau_ff, &command.kp, &command.kd}) {
    for (float value : *values) {
      if (!std::isfinite(value)) throw std::invalid_argument("Invalid WBC joint command");
    }
  }
}
}  // namespace

Core::Core(Config config, RobotIO& io, std::map<std::string, Policy*> policies,
           OutputObserver* observer)
    : config_(std::move(config)), joint_count_(joint_names(config_.robot).size()), io_(io), policies_(std::move(policies)),
      observer_(observer), safety_(config_.safety) {
  if (config_.rate_hz != 50 || !config_.states.count("passive") ||
      !policies_.count(config_.reference_policy) ||
      policies_.at(config_.reference_policy) == nullptr) {
    throw std::invalid_argument("Invalid WBC configuration");
  }
  entry_position_.resize(joint_count_);
  for (auto* command : {&passive_, &stand_}) {
    for (auto* values : {&command->q_target, &command->dq_target, &command->tau_ff, &command->kp, &command->kd})
      values->resize(joint_count_);
  }
  for (const auto& [name, policy] : policies_) {
    if (!policy) throw std::invalid_argument("Missing WBC policy " + name);
    for (const auto* values : {&policy->default_position(), &policy->kp(), &policy->kd()})
      if (values->size() != joint_count_)
        throw std::invalid_argument("WBC policy and robot joint layout disagree: " + name);
  }
  for (const auto& [name, state] : config_.states) {
    if (state.type == StateType::policy &&
        (!policies_.count(state.policy) || policies_.at(state.policy) == nullptr)) {
      throw std::invalid_argument("Missing WBC policy for state " + name);
    }
  }
}

bool Core::transition(const std::string& target, const RobotState* state) {
  if (target == state_name_) return false;
  auto current = config_.states.find(state_name_);
  auto next = config_.states.find(target);
  if (next == config_.states.end() || current == config_.states.end()) return false;
  if (target != "passive" && !current->second.transitions.count(target)) return false;
  if (target != "passive" &&
      (state == nullptr || (state_name_ == "fixstand" && !stand_complete_))) return false;
  if (state && (state->joint_pos.size() != joint_count_ || state->joint_vel.size() != joint_count_))
    throw std::invalid_argument("WBC transition state and robot joint layout disagree");
  if (next->second.type == StateType::policy) {
    if (!policies_.at(next->second.policy)->can_enter(*state, config_.safety)) return false;
    policies_.at(next->second.policy)->enter(*state);
  }
  tick_transitioned_ = true;
  state_name_ = target;
  state_steps_ = 0;
  stand_complete_ = false;
  if (state != nullptr) entry_position_ = state->joint_pos;
  // Explicit FixStand resumes the normal flow after either kind of stop.
  // Policy handovers cannot clear an in-progress error confirmation.
  if (target == "fixstand") { safety_.reset(); last_safety_tick_.reset(); }
  return true;
}

void Core::write_passive(const RobotState* state) {
  auto& command = passive_;
  command.kd = policies_.at(config_.reference_policy)->kd();
  write(command, state);
}

void Core::observe_safety(const RobotState& state,
                          const std::optional<RootOrientation>& expected,
                          OrientationSafety::Clock::time_point now) {
  if (state.source_tick_valid) {
    const bool repeated = last_safety_tick_ && state.tick <= *last_safety_tick_;
    last_safety_tick_ = state.tick;
    if (repeated) {
      safety_.reset_confirmation();
      // A missing/invalid target is an adapter fault, independent of whether
      // the physical state has advanced since the preceding control tick.
      if (!expected || !gravity_orientation_error(state.root_quat_wxyz, *expected))
        safety_.observe(state.root_quat_wxyz, expected, now);
      return;
    }
  }
  safety_.observe(state.root_quat_wxyz, expected, now);
}

void Core::write(Command& selected, const RobotState* state) {
  const auto& active = config_.states.at(state_name_);
  selected.active_control=active.type!=StateType::passive;
  for(const auto* values:{&selected.q_target,&selected.dq_target,&selected.tau_ff,&selected.kp,&selected.kd})
    if(!values->valid() || values->size()!=joint_count_)throw std::invalid_argument("WBC command and robot joint layout disagree");
  check_command(selected);
  io_.write_command(selected);
  const Policy* policy = active.type == StateType::policy
                             ? policies_.at(active.policy) : nullptr;
  const double ramp = policy == nullptr ? 0 : config_.policies.at(active.policy).entry_ramp_s;
  Status status;
  status.control_step = control_step_;
  status.source_tick = state == nullptr ? 0 : state->tick;
  status.source_tick_valid = state != nullptr && state->source_tick_valid;
  status.fsm_state = state_name_;
  status.policy_registration = policy == nullptr ? "" : active.policy;
  status.fsm_transitioned = tick_transitioned_;
  status.policy_paused = policy != nullptr && policy->paused();
  status.entry_ramp_complete = policy == nullptr ||
                               state_steps_ / config_.rate_hz >= ramp;
  if (observer_ != nullptr) observer_->written(selected, status);
  ++control_step_;
  ++state_steps_;
}

void Core::step(const std::optional<std::string>& requested, const Axes& axes,
                OrientationSafety::Clock::time_point now) {
  tick_transitioned_ = false;
  if (requested == "passive") transition("passive");
  if (state_name_ == "passive" && requested != "fixstand") {
    if (requested && *requested != "passive") transition(*requested);
    if (!io_.requires_feedback() && !(observer_ && observer_->observes_measurements())) {
      write_passive(nullptr);
      return;
    }
  }
  auto state = io_.read_state();
  if (!state) {
    safety_.reset_confirmation();
    if (state_name_ == "passive" && requested != "fixstand" && !io_.requires_feedback()) write_passive(nullptr);
    return;
  }
  if(state->joint_pos.size()!=joint_count_ || state->joint_vel.size()!=joint_count_)throw std::invalid_argument("WBC state and robot joint layout disagree");
  if (observer_) observer_->measured(*state);
  if (config_.safety.enabled && !gravity_orientation_error(state->root_quat_wxyz, {1,0,0,0})) {
    safety_.trip("invalid_safety_orientation");
    transition("passive");
    write_passive(&*state);
    return;
  }
  if (requested && *requested != "passive") transition(*requested, &*state);
  // A rejected FixStand request must keep damping, including after a trip.
  if (state_name_ == "passive") { write_passive(&*state); return; }
  const auto& active = config_.states.at(state_name_);
  if (active.type == StateType::stand) {
    // Manual joint-position preparation must finish even while the supported
    // robot is tilted. Orientation protection applies to active policies.
    const double alpha = active.ramp_s == 0 ? 1.0 :
        std::min(1.0, state_steps_ / (config_.rate_hz * active.ramp_s));
    const Policy& reference = *policies_.at(config_.reference_policy);
    const auto& pose = reference.default_position();
    if (pose.size() != joint_count_)
      throw std::invalid_argument("WBC default pose and robot joint layout disagree");
    auto& command = stand_;
    command.kp = reference.kp();
    command.kd = reference.kd();
    for (std::size_t i = 0; i < joint_count_; ++i) {
      command.q_target[i] = static_cast<float>(
          (1.0 - alpha) * entry_position_[i] + alpha * pose[i]);
    }
    write(command, &*state);
    stand_complete_ = alpha >= 1.0;
    return;
  }
  if (active.type != StateType::policy) {
    throw std::logic_error("WBC reached passive after state reception");
  }
  auto command = policies_.at(active.policy)->step(*state, axes);
  const auto abort=policies_.at(active.policy)->abort_reason();
  if(!abort.empty()) {
    safety_.trip(abort);transition("passive");write_passive(&*state);return;
  }
  observe_safety(*state, policies_.at(active.policy)->safety_orientation(), now);
  if (safety_.status().latched) {
    transition("passive"); write_passive(&*state); return;
  }
  if (!command) return;
  const double ramp = config_.policies.at(active.policy).entry_ramp_s;
  if (command->q_target.size() != joint_count_)
    throw std::invalid_argument("WBC policy returned the wrong number of targets");
  if (ramp > 0) {
    const double alpha = std::min(1.0, state_steps_ / (config_.rate_hz * ramp));
    for (std::size_t i = 0; i < joint_count_; ++i) {
      command->q_target[i] = static_cast<float>(
          (1.0 - alpha) * entry_position_[i] + alpha * command->q_target[i]);
    }
  }
  write(*command, &*state);
}
}  // namespace wbc
