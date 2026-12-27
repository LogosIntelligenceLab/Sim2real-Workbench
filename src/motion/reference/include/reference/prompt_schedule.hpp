#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace reference {

class PromptSchedule {
 public:
  enum class Clock { frames, wall };

  PromptSchedule(Clock clock, std::vector<std::string> prompts)
      : clock_(clock), prompts_(std::move(prompts)) {
    if (prompts_.empty()) throw std::invalid_argument("Prompt schedule is empty");
    for (const auto& prompt : prompts_) {
      if (prompt.size() > 4096 || prompt.find_first_not_of(" \t\r\n") == std::string::npos)
        throw std::invalid_argument("Each instruction must be nonempty and at most 4096 bytes");
    }
  }

  void committed(uint64_t now, double fps) {
    if (!start_ns_) {
      start_ns_ = now;
      fps_ = fps;
    }
    ++frames_;
  }

  double seconds(uint64_t now) const {
    if (!start_ns_) return 0;
    return clock_ == Clock::frames ? frames_ / fps_ : double(now - *start_ns_) / 1e9;
  }

  std::optional<size_t> select(uint64_t now, size_t prefix, size_t fresh) const {
    if (stopped_) return std::nullopt;
    if (!start_ns_) return 0;
    if (clock_ == Clock::wall) {
      const double elapsed = seconds(now);
      if (elapsed >= prompts_.size()) return std::nullopt;
      return static_cast<size_t>(elapsed);
    }
    const size_t first = frames_ + prefix;
    if (first / fps_ >= prompts_.size()) return std::nullopt;
    // The midpoint of only the new, adopted frames selects the majority.
    // An even split selects the later instruction.
    const auto next = static_cast<size_t>((first + fresh / 2) / fps_);
    return std::min(std::max(next, last_request_.value_or(0)), prompts_.size() - 1);
  }

  void stop() { stopped_ = true; }
  void submitted(size_t index) { last_request_ = index; }
  std::optional<size_t> last_request() const { return last_request_; }
  const std::string& prompt(size_t index) const { return prompts_.at(index); }
  size_t size() const { return prompts_.size(); }
  size_t frames() const { return frames_; }
  const char* mode() const { return clock_ == Clock::frames ? "frames" : "wall"; }

 private:
  Clock clock_;
  std::vector<std::string> prompts_;
  std::optional<uint64_t> start_ns_;
  std::optional<size_t> last_request_;
  double fps_ = 50;
  size_t frames_ = 0;
  bool stopped_ = false;
};

}
