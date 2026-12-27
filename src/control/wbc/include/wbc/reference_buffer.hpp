#pragma once

#include "wbc/mimic_lite.hpp"
#include "wbc/g1_motion.hpp"
#include "wbc/anchor.hpp"
#include "wbc/scalebfm.hpp"

#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <set>
#include <string>

namespace wbc {

// Original world-frame samples for policies that use the latest lookahead.
struct LatestWindow {
  ReferenceWindow frames{};
  ReferenceFrame previous;
  std::uint64_t generation = 0, source_ns = 0, tail_ns = 0;
  bool holding = false;
};

// Time-aligned ROS RobotReference storage shared by tracking policies. The ROS
// callback copies a validated frame; the 50 Hz control loop samples under a
// short lock and performs interpolation on its local copy.
class ReferenceBuffer final : public ReferenceSource, public SonicReferenceSource,
                              public AnchorReferenceSource {
public:
  explicit ReferenceBuffer(int future_stride = 1,
                           std::array<int,8> mimic_steps = mimic_lite_steps);
  // False for retired streams or non-increasing sequence/timestamps. Only
  // accepted samples may advance the synchronized hand reference buffer.
  bool append(const ReferenceFrame& frame, const std::string& stream_id,
              std::uint64_t sequence, std::uint64_t source_time_ns,
              std::uint64_t receive_unix_ns);
  std::optional<ReferenceWindow> sample() override;
  std::optional<LatestWindow> sample_latest_at(std::uint64_t unix_ns);
  ReferenceWindow sample_at(std::uint64_t unix_ns);
  std::optional<ScaleBFMWindow> sample_scalebfm();
  std::optional<ScaleBFMWindow> sample_scalebfm_at(std::uint64_t unix_ns);
  std::optional<AnchorReferenceWindow> sample_anchor() override;
  std::optional<AnchorReferenceWindow> sample_anchor_at(std::uint64_t unix_ns);
  std::optional<SonicWindow> sample_sonic() override;
  std::optional<SonicWindow> sample_sonic_at(std::uint64_t unix_ns);
  // Sample the original world frame, with no padding across gaps or stream changes.
  bool sample_window(std::int64_t base_ns, ReferenceFrame* frames, std::size_t count,
                     std::uint64_t& generation, ReferenceFrame* previous = nullptr);
  // Zero when too few samples are present or the publisher has stopped.
  // This watchdog uses local receipt time, independent of the plugin's delay.
  std::uint64_t live_generation();
  void reset() override;
  void advance() override;
  std::optional<std::pair<std::string,std::uint64_t>> current_source_sample();

private:
  struct Entry {
    ReferenceFrame frame;
    std::string stream_id;
    std::uint64_t sequence = 0;
    std::uint64_t source_time_ns = 0;
    std::int64_t aligned_unix_ns = 0;
    ReferenceFrame original_frame;  // Preserve the published world frame.
  };
  std::mutex mutex_;
  std::deque<Entry> frames_;
  ReferenceFrame fallback_;
  ReferenceFrame last_;
  bool has_last_ = false;
  std::string stream_id_;
  std::set<std::string> retired_streams_;
  std::uint64_t last_sequence_ = 0, last_source_time_ns_ = 0;
  std::int64_t clock_offset_ns_ = 0;
  bool clock_valid_ = false;
  std::uint64_t generation_ = 0;
  std::chrono::steady_clock::time_point received_{};
  std::array<float,4> segment_yaw_{1,0,0,0};
  std::array<float,2> segment_source_xy_{}, segment_dest_xy_{};
  std::optional<std::pair<std::string,std::uint64_t>> current_sample_;
  int future_stride_ = 1;
  std::array<int,8> mimic_steps_;
  std::optional<std::int64_t> live_cursor_;
  std::int64_t last_receive_ns_ = 0, gap_start_ns_ = 0;
  std::optional<LatestWindow> last_window_;
};

}  // namespace wbc
