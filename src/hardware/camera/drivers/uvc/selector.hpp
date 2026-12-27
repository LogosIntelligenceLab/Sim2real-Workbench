#pragma once
#include <camera/driver.hpp>
#include <libudev.h>
#include <sys/stat.h>
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <memory>
#include <regex>
#include <set>
#include <stdexcept>

namespace camera::uvc {
// Inspect udev properties without opening or initializing a camera.
inline std::string resolve_device(const CameraOptions& options) {
  namespace fs = std::filesystem;
  const auto it = options.driver_options.find("usb_id");
  if (it == options.driver_options.end()) {
    if (options.device.empty()) throw std::invalid_argument("V4L2 requires device or usb_id");
    auto path = fs::canonical(options.device);
    if (!fs::is_character_file(path)) throw std::invalid_argument("expected a video device: " + path.string());
    return path.string();
  }
  auto id = it->second;
  if (!std::regex_match(id, std::regex("[0-9a-fA-F]{4}:[0-9a-fA-F]{4}")))
    throw std::invalid_argument("usb_id requires vendor:product in hexadecimal");
  std::transform(id.begin(), id.end(), id.begin(), [](unsigned char c){ return std::tolower(c); });
  std::unique_ptr<udev, decltype(&udev_unref)> context(udev_new(), udev_unref);
  if (!context) throw std::runtime_error("cannot initialize udev");
  std::set<std::string> matches;
  auto inspect = [&](const fs::path& path) {
    struct stat st{};
    if (stat(path.c_str(), &st) || !S_ISCHR(st.st_mode)) return;
    std::unique_ptr<udev_device, decltype(&udev_device_unref)> dev(
      udev_device_new_from_devnum(context.get(), 'c', st.st_rdev), udev_device_unref);
    if (!dev) return;
    auto property = [&](const char* key) {
      const auto value = udev_device_get_property_value(dev.get(), key);
      return std::string(value ? value : "");
    };
    if (property("ID_VENDOR_ID") + ":" + property("ID_MODEL_ID") == id &&
        property("ID_V4L_CAPABILITIES").find(":capture:") != std::string::npos)
      matches.insert(fs::canonical(path).string());
  };
  if (!options.device.empty()) inspect(options.device);
  else {
    const std::string suffix = "-video-index0";
    for (const auto& entry : fs::directory_iterator("/dev/v4l/by-id")) {
      const auto name = entry.path().filename().string();
      if (name.size() >= suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0)
        inspect(entry.path());
    }
  }
  if (matches.size() != 1)
    throw std::runtime_error("expected one V4L2 capture device for " + id + ", found " + std::to_string(matches.size()));
  return *matches.begin();
}
}  // namespace camera::uvc
