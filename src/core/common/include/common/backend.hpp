#pragma once

#include <ament_index_cpp/get_resource.hpp>
#include <ament_index_cpp/get_resources.hpp>
#include <dlfcn.h>

#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace robot::common {

// Each backend family supplies its own virtual base and constructor argument.
// The plugin and host must use the same C++ ABI and interface headers.
template<class Base, class Config>
struct BackendFactory {
  std::uint32_t abi_version;
  const char* id;
  Base* (*create)(const Config&);
};

inline bool backend_identifier(const std::string& value) {
  return !value.empty() && value.front() >= 'a' && value.front() <= 'z' &&
         value.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") == std::string::npos;
}

inline std::string backend_library(const std::string& prefix, const std::string& package,
                                   const std::string& id) {
  return prefix + "/lib/lib" + package + "_backend_" + id + ".so";
}
inline bool supported_backend_abi(const std::string& version) {
  return version == "1" || version == "1\n";
}

// Listing capabilities never executes third-party constructors or loads a DSO.
inline std::vector<std::string> backend_ids(const std::string& package) {
  if (!backend_identifier(package)) throw std::invalid_argument("Invalid backend family: " + package);
  std::vector<std::string> ids;
  const auto* prefixes = std::getenv("AMENT_PREFIX_PATH");
  if (!prefixes || !*prefixes) return ids;
  const auto family = package + "_backends";
  for (const auto& [id, prefix] : ament_index_cpp::get_resources(family)) {
    std::string version;
    std::error_code error;
    if (backend_identifier(id) && ament_index_cpp::get_resource(family, id, version) &&
        supported_backend_abi(version) &&
        std::filesystem::is_regular_file(backend_library(prefix, package, id), error))
      ids.push_back(id);
  }
  return ids;
}

template<class Base, class Config>
std::unique_ptr<Base> load_backend(const std::string& package, const std::string& id,
                                   const Config& config) {
  static_assert(std::has_virtual_destructor_v<Base>);
  const auto key = package + "/" + id;
  if (!backend_identifier(package) || !backend_identifier(id))
    throw std::invalid_argument("Invalid backend identifier: " + key);
  std::string version, prefix;
  const auto* prefixes = std::getenv("AMENT_PREFIX_PATH");
  if (!prefixes || !*prefixes ||
      !ament_index_cpp::get_resource(package + "_backends", id, version, &prefix))
    throw std::invalid_argument("Backend not installed: " + key);
  if (!supported_backend_abi(version))
    throw std::invalid_argument("Unsupported backend ABI: " + key);
  const auto path = backend_library(prefix, package, id);
  // Keep vtables, destructors and exceptions mapped for the life of the process.
  void* handle = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL | RTLD_NODELETE);
  if (!handle) throw std::runtime_error("Cannot load " + path + ": " + dlerror());
  using Entry = const BackendFactory<Base, Config>* (*)();
  const auto symbol = package + "_backend_v1";
  auto entry = reinterpret_cast<Entry>(dlsym(handle, symbol.c_str()));
  dlclose(handle);
  if (!entry) throw std::runtime_error("Missing " + symbol + " in " + path);
  const auto* factory = entry();
  if (!factory || factory->abi_version != 1 || !factory->id || id != factory->id || !factory->create)
    throw std::runtime_error("Incompatible backend factory: " + key);
  std::unique_ptr<Base> instance(factory->create(config));
  if (!instance) throw std::runtime_error("Backend creation failed: " + key);
  return instance;
}

}  // namespace robot::common

#define ROBOT_REGISTER_BACKEND(package, id_string, Base, Config, Class)               \
  extern "C" __attribute__((visibility("default")))                                   \
  const ::robot::common::BackendFactory<Base, Config>* package##_backend_v1() {       \
    static const ::robot::common::BackendFactory<Base, Config> factory{                \
      1, id_string, [](const Config& config) -> Base* { return new Class(config); }}; \
    return &factory;                                                                  \
  }
