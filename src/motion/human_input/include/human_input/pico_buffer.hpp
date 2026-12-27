#pragma once
#include <robot_interfaces/msg/pico_body.hpp>
#include <robot_interfaces/msg/vr_input.hpp>
#include <nlohmann/json.hpp>
#include <deque>
#include <optional>
#include <string>

namespace human_input {
struct PicoBufferConfig {
  bool enabled = true;
  bool auto_resume_after_outage = true;
  double delay_ms = 40, recovery_ms = 300;
  double max_recovery_distance_m = .25, max_recovery_angle_deg = 45;
  double recovery_speed_m_s = .5, recovery_speed_deg_s = 90;
  bool direct_resume = false;  // Continue on the source timeline after missing data.
  bool latest_frame = false;  // Skip resampling, retain outage and intervention handling.
  void validate() const;
};

// Single owner (the solver worker). ROS callbacks only enqueue immutable inputs.
// Original raw identities remain intact; interpolation provenance is separate.
class PicoBuffer {
 public:
  using Raw = robot_interfaces::msg::PicoBody;
  using Vr = robot_interfaces::msg::VrInput;
  struct Sample {
    Raw body;
    Vr::SharedPtr controls;
    uint64_t target_ns = 0;
    nlohmann::json provenance;
    bool reanchor = false;  // Attach a new segment to the last output.
    bool direct_resume = false;
  };
  explicit PicoBuffer(PicoBufferConfig config = {});
  void append(Raw::SharedPtr frame);
  void append(Vr::SharedPtr frame);
  std::optional<Sample> sample(uint64_t now, bool paused = false);
  void resume();  // Explicit user action, never invoked by incoming data.
  void interrupt(bool reanchor = false);  // Alignment owns body recovery when reanchoring.
  void accept();  // Mark the input whose robot solve actually succeeded.
  void reject();  // Failed solve: recover from that input, not the failed candidate.
  nlohmann::json status() const;
 private:
  struct Entry { Raw::SharedPtr raw; uint64_t time; };
  PicoBufferConfig config_;
  std::deque<Entry> frames_;
  std::deque<Vr::SharedPtr> controls_;
  std::optional<Sample> held_, recovery_from_;
  std::optional<Sample> accepted_;
  std::string stream_, phase_ = "filling";
  bool sdk_clock_ = true, clock_started_ = false, interrupted_ = false;
  bool manual_ = false, authorized_ = false;
  bool alignment_recovery_ = false;
  bool stream_hold_ = false;
  bool reanchor_pending_ = false;
  int64_t offset_ = 0;
  uint64_t first_receive_ = 0, last_source_ = 0, last_sequence_ = 0;
  uint64_t last_body_time_ = 0;
  uint64_t last_tick_ = 0, recovery_start_ = 0, hold_start_ = 0;
  uint64_t outage_start_ = 0, refills_ = 0;
  uint64_t underflow_ticks_ = 0, underflow_events_ = 0, rejected_ = 0, resets_ = 0;
  uint64_t target_source_ = 0;
  double last_hold_ms_ = 0;
  double sample_input_age_ms_ = 0, clock_offset_error_ms_ = 0;
  Vr::SharedPtr controls_at(uint64_t target) const;
  std::optional<Sample> select_input(uint64_t now, double dt);
  void hold(const char* reason, uint64_t now);
};
}  // namespace human_input
