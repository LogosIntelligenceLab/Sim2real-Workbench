#pragma once
#include "robot_hardware/driver_factory.hpp"
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace robot_hardware {
std::vector<std::string> list_drivers(const std::string& package);

namespace detail {
void* factory_symbol(const std::string& package, const std::string& id, std::uint32_t abi);
}

template<class Driver>
std::shared_ptr<Driver> load_driver(const std::string& package, const std::string& id,
                                    std::uint32_t expected_abi = 1) {
  using Entry = const DriverFactory<Driver>* (*)();
  auto entry = reinterpret_cast<Entry>(detail::factory_symbol(package, id, expected_abi));
  const auto* factory = entry();
  if (!factory || factory->abi_version != expected_abi || !factory->id || id != factory->id ||
      !factory->create || !factory->destroy) {
    throw std::runtime_error("Incompatible driver factory: " + package + "/" + id);
  }
  auto* instance = factory->create();
  if (!instance) throw std::runtime_error("Driver creation failed: " + package + "/" + id);
  return {instance, factory->destroy};
}
}  // namespace robot_hardware
