#include <robot_hardware/driver_loader.hpp>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unistd.h>

namespace fs = std::filesystem;
using namespace robot_hardware;

static void rejects(std::string id, const std::string& reason, std::uint32_t abi = 1) {
  try {
    (void)load_driver<int>("test_sensor", id, abi);
  } catch (const std::exception& error) {
    if (std::string(error.what()).find(reason) != std::string::npos) return;
    throw;
  }
  throw std::runtime_error("Accepted invalid driver " + id);
}

int main() {
  char path[] = "/tmp/robot-hardware-XXXXXX";
  if (!mkdtemp(path)) return 1;
  const auto markers = fs::path(path) / "share/ament_index/resource_index/test_sensor_drivers";
  int result = 0;
  try {
    fs::create_directories(markers);
    std::ofstream(markers / "old") << "0";
    std::ofstream(markers / "missing_library") << "1";
    std::ofstream(markers / "bad-name") << "1";
    if (setenv("AMENT_PREFIX_PATH", path, 1)) throw std::runtime_error("setenv");
    if (list_drivers("test_sensor") != std::vector<std::string>{"missing_library", "old"})
      throw std::runtime_error("Unexpected registered driver IDs");
    rejects("../old", "Invalid");
    rejects("/tmp/driver.so", "Invalid");
    rejects("", "Invalid");
    rejects("unknown", "not installed");
    rejects("old", "Unsupported driver ABI");
    rejects("missing_library", "Cannot load");
    rejects("missing_library", "Unsupported driver ABI", 2);
    std::ofstream(markers / "new") << "2\n";
    rejects("new", "Unsupported driver ABI");
    rejects("new", "Cannot load", 2);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    result = 1;
  }
  fs::remove_all(path);
  return result;
}
