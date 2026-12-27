#include "initializer.hpp"
#include <cstdlib>
#include "../uvc/device.hpp"

namespace {
class Sv1Device final : public camera::uvc::Device {
 private:
  static std::filesystem::path helper_path(const camera::CameraOptions& o) {
    auto it = o.driver_options.find("init_helper");
    if (it == o.driver_options.end())
      return std::filesystem::canonical("/proc/self/exe").parent_path() / "sv1_camera_init";
    if (it->second.rfind("~/", 0) == 0 && std::getenv("HOME"))
      return std::filesystem::path(std::getenv("HOME")) / it->second.substr(2);
    return it->second;
  }
  bool supports_option(const std::string& key) const override {
    return key == "init_helper" || key == "usb_id";
  }
  void validate(const camera::CameraOptions& o) const override {
    Device::validate(o);
    const auto helper = helper_path(o);
    if (!helper.is_absolute() || !std::filesystem::is_regular_file(helper) || access(helper.c_str(), X_OK))
      throw std::invalid_argument("SV1 requires an executable init_helper: " + helper.string());
  }
  void initialize(const camera::CameraOptions& o, camera::CameraIdentity& info,
                  const std::atomic<bool>& stopping) override {
    camera::initialize_device({helper_path(o).string(), info.resolved_device, std::to_string(o.width),
      std::to_string(o.height), std::to_string(o.fps)}, stopping);
    info.initialization = "unitree_sdk";
    info.streams.front().frame_id = o.name + "_stereo_frame";
  }
};
}  // namespace

ROBOT_CAMERA_REGISTER_DRIVER("sv1", Sv1Device)
