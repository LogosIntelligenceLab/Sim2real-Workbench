#include "robot_hardware/driver_loader.hpp"
#include <ament_index_cpp/get_resource.hpp>
#include <ament_index_cpp/get_resources.hpp>
#include <dlfcn.h>

namespace robot_hardware {
namespace {
bool valid_id(const std::string& id) {
  return !id.empty() && id[0] >= 'a' && id[0] <= 'z' &&
         id.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") == std::string::npos;
}

std::string resource_type(const std::string& package) {
  if (!valid_id(package)) throw std::invalid_argument("Invalid driver package: " + package);
  return package + "_drivers";
}
}

std::vector<std::string> list_drivers(const std::string& package) {
  std::vector<std::string> ids;
  for (const auto& item : ament_index_cpp::get_resources(resource_type(package))) {
    if (valid_id(item.first)) ids.push_back(item.first);
  }
  return ids;
}

void* detail::factory_symbol(const std::string& package, const std::string& id, std::uint32_t abi) {
  if (!valid_id(id)) throw std::invalid_argument("Invalid driver identifier: " + id);
  std::string version, prefix;
  if (!ament_index_cpp::get_resource(resource_type(package), id, version, &prefix))
    throw std::runtime_error("Driver not installed: " + package + "/" + id);
  const auto expected = std::to_string(abi);
  if (!abi || (version != expected && version != expected + "\n"))
    throw std::runtime_error("Unsupported driver ABI: " + package + "/" + id);
  const auto path = prefix + "/lib/lib" + package + "_driver_" + id + ".so";
  // One driver per process. Keep code mapped across dlclose so outstanding
  // frames, callbacks and exceptions may safely outlive the driver instance.
  void* library = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL | RTLD_NODELETE);
  if (!library) throw std::runtime_error("Cannot load " + path + ": " + dlerror());
  const auto name = package + "_driver_v" + expected;
  void* symbol = dlsym(library, name.c_str());
  dlclose(library);
  if (!symbol) throw std::runtime_error("Missing " + name + " in " + path);
  return symbol;
}
}  // namespace robot_hardware
