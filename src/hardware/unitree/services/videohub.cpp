// SDK2 owns its own DDS runtime. Keep it outside the ROS camera process.
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/client/client.hpp>
#include <unitree/robot/internal/internal_error.hpp>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
class VideoHub final : public unitree::robot::Client {
  static constexpr int sample_api = 1001;
 public:
  VideoHub() : Client("videohub", false) {}
  void Init() override {
    SetApiVersion("1.0.0.1");
    RegistApi(sample_api);
  }
  bool sample(std::vector<uint8_t>& jpeg) {
    int status = Call(sample_api, std::vector<uint8_t>{}, jpeg);
    if (status == unitree::robot::UT_ROBOT_ERR_CLIENT_API_TIMEOUT) return false;
    if (status) throw std::runtime_error("GetImageSample returned " + std::to_string(status));
    return true;
  }
};

// One local request byte -> native uint32 length and JPEG. No frame backlog.
void send_all(int fd, const uint8_t* bytes, size_t size) {
  while (size) {
    auto n = send(fd, bytes, size, MSG_NOSIGNAL);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) throw std::runtime_error("camera connection closed");
    bytes += n;
    size -= n;
  }
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 3 || prctl(PR_SET_PDEATHSIG, SIGKILL) || getppid() == 1)
      throw std::runtime_error("expected camera parent, socket and interface");
    int fd = std::stoi(argv[1]);
    unsetenv("CYCLONEDDS_URI");
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[2]);
    VideoHub client;
    client.SetTimeout(0.25f);
    client.Init();
    uint8_t request;
    while (recv(fd, &request, 1, 0) == 1 && request == 1) {
      std::vector<uint8_t> jpeg;
      uint32_t size = 0;  // A single timeout must not tear down the ROS publisher.
      if (client.sample(jpeg)) {
        if (jpeg.empty() || jpeg.size() > UINT32_MAX) throw std::runtime_error("invalid JPEG size");
        size = jpeg.size();
      }
      send_all(fd, reinterpret_cast<const uint8_t*>(&size), sizeof(size));
      send_all(fd, jpeg.data(), size);
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "Unitree videohub: " << e.what() << '\n';
    return 1;
  }
}
