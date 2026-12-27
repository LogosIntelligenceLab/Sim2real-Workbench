#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <initializer_list>
#include <stdexcept>
#include <vector>

namespace robot::common {

// Joint counts come from the active robot layout. Keep the legacy G1 default
// for fixed-model callers that populate a default-constructed frame by index.
// Those frames fit inline so their control ticks still require no allocation.
// Larger layouts use reusable storage sized to the actual number of joints.
// This type owns memory and must never be sent as raw bytes over IPC.
class JointValues {
 public:
  using value_type = float;
  using iterator = float*;
  using const_iterator = const float*;

  JointValues() = default;
  explicit JointValues(std::size_t count) { resize(count); }
  JointValues(std::initializer_list<float> values) : JointValues(values.size()) {
    std::copy(values.begin(), values.end(), begin());
  }
  template<std::size_t N> JointValues(const std::array<float, N>& values) : JointValues(N) {
    std::copy(values.begin(), values.end(), begin());
  }
  template<std::size_t N> operator std::array<float, N>() const {
    if (size() != N) throw std::invalid_argument("Joint layout differs from fixed policy layout");
    std::array<float, N> out{};
    std::copy(begin(), end(), out.begin());
    return out;
  }

  void resize(std::size_t count) {
    if (!count) throw std::invalid_argument("Invalid active joint count");
    if (count > local_.size()) {
      if (large_.empty()) {
        large_.reserve(count);
        large_.assign(local_.begin(), local_.begin() + local_size_);
      }
      large_.resize(count);
      return;
    }
    if (!large_.empty()) {
      std::copy_n(large_.begin(), count, local_.begin());
      large_.clear();
    } else if (count > local_size_) {
      std::fill(local_.begin() + local_size_, local_.begin() + count, 0.f);
    }
    local_size_ = count;
  }
  std::size_t size() const { return large_.empty() ? local_size_ : large_.size(); }
  bool valid() const { return size() != 0; }
  float* begin() { return large_.empty() ? local_.data() : large_.data(); }
  const float* begin() const { return large_.empty() ? local_.data() : large_.data(); }
  float* end() { return begin() + size(); }
  const float* end() const { return begin() + size(); }
  float* data() { return begin(); }
  const float* data() const { return begin(); }
  float& operator[](std::size_t i) { return data()[i]; }
  const float& operator[](std::size_t i) const { return data()[i]; }
  void fill(float value) { std::fill(begin(), end(), value); }
  bool operator==(const JointValues& other) const {
    return size() == other.size() && std::equal(begin(), end(), other.begin());
  }
  bool operator!=(const JointValues& other) const { return !(*this == other); }

 private:
  std::array<float, 29> local_{};
  std::size_t local_size_ = local_.size();
  std::vector<float> large_;
};

template<class Json> void to_json(Json& j, const JointValues& values) {
  j = std::vector<float>(values.begin(), values.end());
}
template<class Json> void from_json(const Json& j, JointValues& values) {
  auto v = j.template get<std::vector<float>>();
  values.resize(v.size());
  std::copy(v.begin(), v.end(), values.begin());
}

}  // namespace robot::common
