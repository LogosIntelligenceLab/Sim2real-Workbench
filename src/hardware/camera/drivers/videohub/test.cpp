// The test binary doubles as a fake SDK helper in a private ament prefix.
#include <camera/driver.hpp>
#include <cassert>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <unistd.h>

extern "C" const camera::DriverFactory* robot_camera_driver_v2();

int main(int argc, char** argv) {
  if (argc == 3) {
    assert(std::string(argv[2]) == "lo");
    const int fd = std::stoi(argv[1]);
    for (uint32_t size : {0u, 2u, 5u, 4u, UINT32_MAX}) {
      uint8_t request;
      assert(read(fd, &request, 1) == 1 && request == 1);
      assert(write(fd, &size, sizeof(size)) == sizeof(size));
      if (size == 2 || size == 5) assert(write(fd, "\xff\xd8xyz", size) == size);
      if (size == 4) assert(write(fd, "\xff\xd8\xff\xd9", 4) == 4);
    }
    return 0;
  }
  namespace fs = std::filesystem;
  char temp[] = "/tmp/camera-videohub-XXXXXX";
  assert(mkdtemp(temp));
  const fs::path prefix(temp);
  const auto index = prefix / "share/ament_index/resource_index/robot_camera_helpers";
  const auto bin = prefix / "custom";
  fs::create_directories(index);
  fs::create_directories(bin);
  const auto marker = index / "unitree_videohub";
  fs::create_symlink(fs::canonical("/proc/self/exe"), bin / "fake");
  setenv("AMENT_PREFIX_PATH", temp, 1);
  auto factory = robot_camera_driver_v2();
  {
    std::unique_ptr<camera::CameraSource, decltype(factory->destroy)> driver(factory->create(), factory->destroy);
    camera::CameraOptions o;
    o.device = "lo";
    o.fps = 31;
    try { driver->validate(o); assert(false); } catch (const std::invalid_argument&) {}
    o.fps = 10;
    std::ofstream(marker) << "../fake";
    try { driver->validate(o); assert(false); } catch (const std::runtime_error&) {}
    std::ofstream(marker) << "custom/fake";
    std::atomic<bool> stop{false};
    auto id = driver->open(o, stop);
    assert(id.streams.size() == 1 && id.streams[0].fps == 10);
    assert(!driver->read());
    assert(driver->bad_buffers("") == 0);
    assert(!driver->read());
    assert(!driver->read());
    assert(driver->bad_buffers("") == 2);
    auto frame = driver->read();
    assert(frame && frame->stamp_ns > 0 && frame->stamp_ns == frame->received_ns);
    assert(frame->diagnostics.at("videohub_timeouts") == 1 && frame->data.size() == 4);
    try { driver->read(); assert(false); } catch (const std::runtime_error&) {}
  }
  fs::remove_all(prefix);
}
