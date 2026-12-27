#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <map>
#include <utility>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace robot_hardware::temperature {

struct Component {
  std::string id;
  std::vector<double> celsius;
  std::string group = "default";
  std::map<std::string, std::string> labels{};
  std::map<std::string, std::int64_t> diagnostics{};

  // Only called after validating the complete sample.
  double peak() const { return *std::max_element(celsius.begin(), celsius.end()); }
};

struct Sample {
  std::uint64_t sequence;
  double received_s;  // Local monotonic clock. Cached samples retain their original timestamp.
  std::vector<Component> components;
};

class Source {
 public:
  virtual ~Source() = default;
  virtual Sample read(double now_s) = 0;
};

struct Reading {
  Sample sample;
  double valid_until_s;
  std::vector<bool> active;
  std::vector<bool> changed;
  std::optional<std::size_t> hottest_alarm;
  std::size_t alarm_count = 0;
};

struct Limits {
  double warn_above_c, clear_below_c;
  void validate() const {
    if (!std::isfinite(warn_above_c) || !std::isfinite(clear_below_c) || clear_below_c >= warn_above_c)
      throw std::invalid_argument("invalid temperature thresholds");
  }
};

class Monitor {
 public:
  using Groups = std::map<std::string, Limits>;
  Monitor(double warn_above_c, double clear_below_c, double timeout_s)
      : Monitor({{"default", {warn_above_c, clear_below_c}}}, timeout_s) {}

  // Empty limits explicitly select read-only telemetry without thermal alarms.
  Monitor(Groups groups, double timeout_s) : groups_(std::move(groups)), timeout_(timeout_s) {
    if (!std::isfinite(timeout_) || timeout_ <= 0)
      throw std::invalid_argument("invalid temperature timeout");
    for (const auto& entry : groups_) entry.second.validate();
  }

  Reading poll(Source& source, double now_s) { return evaluate(source.read(now_s), now_s); }

  Reading evaluate(Sample incoming, double now_s) {
    Reading result{std::move(incoming), 0, {}, {}, {}};
    const auto& sample = result.sample;
    result.valid_until_s = sample.received_s + timeout_;
    const auto age = now_s - sample.received_s;
    if (!std::isfinite(age) || age < 0 || age > timeout_)
      throw std::runtime_error("stale or invalid temperature timestamp");
    if (sample.components.empty() || (!state_.empty() && sample.components.size() != state_.size()))
      throw std::runtime_error("incomplete temperature sample");

    // Commit only after validating every component. Reordering must never move a latch.
    std::unordered_map<std::string, State> next;
    for (std::size_t i = 0; i < sample.components.size(); ++i) {
      const auto& component = sample.components[i];
      const auto old = state_.find(component.id);
      const auto count = component.celsius.size();
      if (component.id.empty() || !count ||
          (!state_.empty() && (old == state_.end() || old->second.count != count ||
                              old->second.group != component.group)))
        throw std::runtime_error("temperature component layout changed");
      for (double value : component.celsius)
        if (!std::isfinite(value)) throw std::runtime_error("invalid temperature value");

      const bool previous = old != state_.end() && old->second.active;
      auto limits = groups_.find(component.group);
      if (limits == groups_.end()) limits = groups_.find("default");
      if (!groups_.empty() && limits == groups_.end())
        throw std::runtime_error("missing temperature limits for " + component.group);
      const bool active = limits != groups_.end() &&
          (previous ? component.peak() >= limits->second.clear_below_c
                    : component.peak() > limits->second.warn_above_c);
      if (!next.emplace(component.id, State{count, active, component.group}).second)
        throw std::runtime_error("duplicate temperature component");
      result.active.push_back(active);
      result.changed.push_back(active != previous);
      if (active) {
        ++result.alarm_count;
        if (!result.hottest_alarm || component.peak() > sample.components[*result.hottest_alarm].peak())
          result.hottest_alarm = i;
      }
    }
    state_.swap(next);
    return result;
  }

 private:
  struct State { std::size_t count; bool active; std::string group; };
  std::unordered_map<std::string, State> state_;
  Groups groups_;
  double timeout_;
};

}  // namespace robot_hardware::temperature
