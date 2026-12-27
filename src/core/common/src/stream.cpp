#include "common/stream.hpp"

namespace robot::common {

StreamValidator::StreamValidator(std::uint64_t stale_after_ns) noexcept
    : stale_after_ns_(stale_after_ns) {}

Status StreamValidator::accept(const SampleIdentity& sample,
                               std::uint64_t now_monotonic_ns) {
  if (sample.stream_id.empty() || sample.capture_monotonic_ns == 0 ||
      now_monotonic_ns == 0 ||
      (sample.source_timestamp_valid && sample.source_timestamp_ns == 0)) {
    return {ErrorCode::invalid_argument, "missing stream identity or timestamp"};
  }
  if (sample.capture_monotonic_ns > now_monotonic_ns) {
    return {ErrorCode::invalid_argument, "capture time is in the future"};
  }
  if (stale_after_ns_ != 0 &&
      now_monotonic_ns - sample.capture_monotonic_ns > stale_after_ns_) {
    return {ErrorCode::stale, "sample exceeded freshness limit"};
  }
  if (has_last_ && sample.stream_id == stream_id_) {
    if (sample.sequence <= last_sequence_ ||
        (sample.source_timestamp_valid && last_source_timestamp_valid_ &&
         sample.source_timestamp_ns < last_source_timestamp_ns_)) {
      return {ErrorCode::out_of_order, "sequence or source time moved backwards"};
    }
  }

  stream_id_ = sample.stream_id;
  last_sequence_ = sample.sequence;
  last_source_timestamp_ns_ = sample.source_timestamp_ns;
  last_source_timestamp_valid_ = sample.source_timestamp_valid;
  has_last_ = true;
  return {};
}

void StreamValidator::reset() noexcept {
  stream_id_.clear();
  last_sequence_ = 0;
  last_source_timestamp_ns_ = 0;
  last_source_timestamp_valid_ = false;
  has_last_ = false;
}

}  // namespace robot::common
