#pragma once
#include <optional>
#include <string>
#include "reference/history.hpp"
namespace reference {
// A request invalidates asynchronous work; a commit changes the actual mode.
class Session {
 public:
  explicit Session(std::string initial, double transition_s=.5);
  bool request(const std::string& mode, uint64_t now);
  void invalidate();
  enum class Blend { full, upper_only, none };
  Pose accept(const std::string& mode, uint64_t epoch, const Pose&,uint64_t now,Blend blend=Blend::full);
  Pose blend_body(const Pose&, uint64_t now);
  const std::string& mode() const { return mode_; }
  const std::string& requested() const { return requested_; }
  uint64_t epoch() const { return epoch_; }
  bool transitioning(uint64_t now) const;
  double transition_weight(uint64_t now) const;
  void committed(const Pose& p, uint64_t now = 0);
 private:
  std::string mode_,requested_;
  uint64_t epoch_=1, body_start_=0, duration_;
  std::optional<uint64_t> transition_start_;
  bool transition_pending_=false;
  std::optional<Pose> last_,from_;
  Pose velocity_, from_velocity_;
  reference::Quat spin_{1,0,0,0}, from_spin_{1,0,0,0};
  uint64_t last_time_=0;
  double spin_dt_=1, from_spin_dt_=1;
};
}
