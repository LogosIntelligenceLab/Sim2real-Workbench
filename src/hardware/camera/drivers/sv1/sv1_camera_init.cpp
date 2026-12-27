// One-shot device initialization. Capture/publication lives in camera_node.
#include <UnitreeCameraSDK.hpp>
#include <cstdlib>
#include <iostream>
#include <regex>

int main(int argc, char** argv) {
  try {
    if (argc != 5 || !std::regex_match(argv[1], std::regex("/dev/video[0-9]+")))
      throw std::runtime_error("usage: sv1_camera_init /dev/videoN WIDTH HEIGHT FPS");
    const int width = std::stoi(argv[2]), height = std::stoi(argv[3]), fps = std::stoi(argv[4]);
    if (width <= 0 || height <= 0 || fps <= 0) throw std::runtime_error("positive dimensions/FPS required");
    cv::setNumThreads(1);
    UnitreeCamera camera(std::stoi(std::string(argv[1]).substr(10)));
    if (!camera.isOpened() || !camera.setRawFrameSize(cv::Size(width, height)) ||
        !camera.setRawFrameRate(fps)) {
      std::cerr << "SV1 device initialization failed\n";
      std::_Exit(EXIT_FAILURE);
    }
    // The SDK destructor sends device shutdown commands, after which generic
    // V4L2 streaming stalls. Keep its initialized device state; process exit
    // releases all descriptors/mappings. Never start the SDK capture worker.
    std::cout << "SV1 initialized for V4L2 MJPEG capture" << std::endl;
    std::_Exit(EXIT_SUCCESS);
  } catch (const std::exception& e) {
    std::cerr << "SV1 initialization: " << e.what() << '\n';
    return EXIT_FAILURE;
  }
}
