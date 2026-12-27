#pragma once

#include <camera/driver.hpp>
#include <linux/videodev2.h>

namespace camera::uvc {
inline void stamp(Frame& f, uint32_t flags, int64_t driver_ns, int64_t monotonic_now_ns) {
  f.diagnostics["v4l2_flags"] = flags;
  f.diagnostics["v4l2_timestamp_ns"] = driver_ns;
  f.stamp_ns = f.received_ns;
  f.timestamp_source = "host_capture_return";
  // Only convert a positively identified monotonic clock. Unknown driver
  // clocks fall back to dequeue time, never masquerading as exposure time.
  if ((flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC &&
      driver_ns > 0 && driver_ns <= monotonic_now_ns &&
      monotonic_now_ns - driver_ns < 5000000000LL) {
    f.stamp_ns -= monotonic_now_ns - driver_ns;
    f.timestamp_source = "v4l2_monotonic";
  }
}
}  // namespace camera::uvc
