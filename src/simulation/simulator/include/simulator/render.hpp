#pragma once
#include <mujoco/mujoco.h>
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace simulator {
class Renderer {
 public:
  explicit Renderer(const mjModel* model);
  ~Renderer();
  Renderer(const Renderer&)=delete;
  Renderer& operator=(const Renderer&)=delete;
  // The caller owns this thread's GL context and passes a private mjData copy.
  std::vector<uint8_t> rgb(mjData* data,const std::string& camera);
  // azimuth, elevation, distance, look-at x/y/z; owned by the viewer thread.
  std::vector<uint8_t> rgb_free(mjData* data,const std::array<double,6>& pose);
  int width() const { return width_; }
  int height() const { return height_; }
 private:
  const mjModel* model_;
  void* display_=nullptr;
  void* surface_=nullptr;
  void* context_=nullptr;
  mjvScene scene_{};
  mjrContext renderer_{};
  int width_=640,height_=480;
  std::vector<uint8_t> render(mjData* data,mjvCamera camera);
};
}  // namespace simulator
