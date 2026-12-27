#pragma once
#include <cstdint>

namespace robot_hardware {
// The bridge and driver must share the same C++ ABI. Memory is released in
// the module that allocated it. Constructing the factory must not open a device.
template<class Driver>
struct DriverFactory {
  std::uint32_t abi_version;
  const char* id;
  Driver* (*create)();
  void (*destroy)(Driver*);
};
}  // namespace robot_hardware
