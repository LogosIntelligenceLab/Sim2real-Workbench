#pragma once

#include <cstdint>
#include <string>

#include "common/status.hpp"

namespace robot::common {

// Wall/device timestamps and monotonic capture timestamps have different clock
// domains. Freshness is checked only against the monotonic capture timestamp.
struct SampleIdentity {
  std::string stream_id;
  std::uint64_t sequence{0};
  std::uint64_t source_timestamp_ns{0};
  bool source_timestamp_valid{false};
  std::uint64_t capture_monotonic_ns{0};
};

class StreamValidator {
 public:
  explicit StreamValidator(std::uint64_t stale_after_ns) noexcept;

  [[nodiscard]] Status accept(const SampleIdentity& sample,
                              std::uint64_t now_monotonic_ns);
  void reset() noexcept;

 private:
  std::uint64_t stale_after_ns_;
  std::string stream_id_;
  std::uint64_t last_sequence_{0};
  std::uint64_t last_source_timestamp_ns_{0};
  bool last_source_timestamp_valid_{false};
  bool has_last_{false};
};

}  // namespace robot::common
