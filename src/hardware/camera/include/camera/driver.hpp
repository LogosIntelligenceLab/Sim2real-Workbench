#pragma once

#include <robot_hardware/driver_factory.hpp>
#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace camera {

struct CameraOptions {
  std::string name, device, frame_id;
  int width = 1280, height = 720, fps = 30;  // Requested primary mode.
  std::string driver_config;
  std::map<std::string, std::string> driver_options;
};

enum class Encoding { jpeg, bgr8, rgb8, mono8, mono16, depth_mm16, depth_m32 };

// CameraInfo intrinsics for the delivered resolution, in optical frame coordinates.
struct Calibration {
  std::string distortion_model;
  std::vector<double> d;
  std::array<double, 9> k{};
  std::array<double, 9> r{1,0,0, 0,1,0, 0,0,1};
  std::array<double, 12> p{};
};

struct Stream {
  std::string name;  // Empty for /camera/<device>/, otherwise one ROS path component.
  int width = 0, height = 0;
  double fps = 0;
  Encoding encoding = Encoding::jpeg;
  std::string pixel_format, frame_id;
  std::optional<Calibration> calibration;
};

struct CameraIdentity {
  std::string resolved_device, card, bus_info, initialization, pipeline;
  std::vector<Stream> streams;
};

struct Frame {
  std::string stream;  // Must match one stream declared by open().
  Encoding encoding = Encoding::jpeg;
  // One JPEG or tightly packed, row-major pixels. Multi-byte samples are little-endian.
  std::vector<uint8_t> data;
  int64_t received_ns = 0, stamp_ns = 0;  // Unix ns. Zero requests host receipt time.
  std::string timestamp_source = "host_capture_return";
  std::optional<uint32_t> driver_sequence;
  std::map<std::string, int64_t> diagnostics;
  uint64_t sequence = 0;  // Assigned independently per stream by the node.
};

class CameraSource {
 public:
  virtual ~CameraSource() = default;
  // Called before open and by --check-driver --camera NAME. Do not open hardware.
  virtual void validate(const CameraOptions&) const = 0;
  // One process owns the device. Only the capture thread calls open/read.
  virtual CameraIdentity open(const CameraOptions&, const std::atomic<bool>& stopping) = 0;
  // Return the next frame from any stream. Synchronized frames share stamp_ns.
  // Bound waits, return nullopt on timeout, throw on disconnect.
  virtual std::optional<Frame> read() = 0;
  virtual uint64_t bad_buffers(const std::string&) const { return 0; }
};

inline constexpr uint32_t driver_abi = 2;
using DriverFactory = robot_hardware::DriverFactory<CameraSource>;
}  // namespace camera

#define ROBOT_CAMERA_REGISTER_DRIVER(id_string, DriverClass)                           \
  extern "C" __attribute__((visibility("default")))                                    \
  const camera::DriverFactory* robot_camera_driver_v2() {                              \
    static const camera::DriverFactory factory{camera::driver_abi, id_string,           \
      []() -> camera::CameraSource* { return new DriverClass(); },                      \
      [](camera::CameraSource* source) { delete source; }};                             \
    return &factory;                                                                   \
  }
