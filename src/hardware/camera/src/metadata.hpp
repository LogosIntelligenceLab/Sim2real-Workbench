#pragma once

#include <camera/driver.hpp>
#include <nlohmann/json.hpp>

namespace camera {
struct CameraStats {
  uint64_t captured = 0, raw_published = 0, compressed_published = 0;
  uint64_t raw_dropped = 0, compressed_dropped = 0, bad_buffers = 0, driver_sequence_gaps = 0;
};

inline nlohmann::json frame_metadata(const Frame& frame, const CameraOptions& options,
                                     const Stream& stream, const CameraIdentity& identity, const std::string& stream_id,
                                     const CameraStats& stats, int64_t publish_unix_ns) {
  nlohmann::json result = {{"device", options.device.empty() ? identity.resolved_device : options.device}, {"resolved_device", identity.resolved_device},
    {"card", identity.card}, {"bus_info", identity.bus_info}, {"negotiated_fps", stream.fps},
    {"device_initialization", identity.initialization}, {"pipeline", identity.pipeline},
    {"stream_id", stream_id}, {"sequence", frame.sequence},
    {"header_timestamp_ns", frame.stamp_ns}, {"received_unix_ns", frame.received_ns},
    {"timestamp_source", frame.timestamp_source}, {"publish_unix_ns", publish_unix_ns},
    {"width", stream.width}, {"height", stream.height}, {"pixel_format", stream.pixel_format},
    {"frame_id", stream.frame_id}, {"captured", stats.captured}, {"raw_published", stats.raw_published},
    {"compressed_published", stats.compressed_published}, {"raw_dropped", stats.raw_dropped},
    {"compressed_dropped", stats.compressed_dropped}, {"bad_buffers", stats.bad_buffers},
    {"driver_sequence_gaps", stats.driver_sequence_gaps}, {"error", ""}};
  if (frame.driver_sequence) result["driver_sequence"] = *frame.driver_sequence;
  for (const auto& item : frame.diagnostics) result.emplace(item.first, item.second);
  return result;
}
}
