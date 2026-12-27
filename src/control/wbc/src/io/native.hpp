#pragma once
#include "wbc/core.hpp"
#include <map>
#include <memory>
#include <sys/types.h>

namespace wbc {
// Compiled adapters register metadata and a factory only. Discovery must
// never start a child, load an SDK or open a device.
using NativeFactory = std::unique_ptr<RobotIO> (*)(const std::string&, const std::string&, pid_t&);
struct NativeAdapter {
  std::vector<std::string> models;
  NativeFactory open;
};
using NativeAdapters = std::map<std::string, NativeAdapter>;
inline NativeAdapters& native_adapters() {
  static NativeAdapters result;
  return result;
}
}  // namespace wbc
