#pragma once

#include "wbc/reference_frame.hpp"

#include <cstdint>

namespace wbc {

struct SonicFrame : ReferenceFrame {
  Joints joint_vel{};
  std::array<float,3> root_lin_vel_w{}, root_ang_vel_w{};
};
struct SonicWindow {
  std::array<SonicFrame,10> frames{};
  std::uint64_t generation = 0;
};
class SonicReferenceSource {
public:
  virtual ~SonicReferenceSource() = default;
  virtual std::optional<SonicWindow> sample_sonic() = 0;
  virtual void reset() {}
  virtual void advance() {}
};

// Portable 50 Hz motion file, produced by src/control/wbc/scripts/convert/sonic_motion.py.
class G1Motion final : public SonicReferenceSource {
public:
  explicit G1Motion(const std::string& path, int future_stride = 1);
  std::optional<SonicWindow> sample_sonic() override;
  void reset() override { frame_ = 0; ++generation_; }
  void advance() override { if(frame_ < frames_.size()) ++frame_; }
  const std::vector<SonicFrame>& frames() const { return frames_; }
private:
  std::vector<SonicFrame> frames_;
  std::size_t frame_ = 0;
  std::uint64_t generation_ = 0;
  int future_stride_ = 1;
};
}  // namespace wbc
