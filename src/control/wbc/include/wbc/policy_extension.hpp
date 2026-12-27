#pragma once

#include "wbc/reference_frame.hpp"

namespace wbc {

// SDK for independently built tracking policies. Build with the host's C++17
// toolchain and headers. No ROS executor, hardware writer or FSM is exposed.
class ReferenceReader {
 public:
  virtual ~ReferenceReader() = default;
  // Original world frame, sampled every 20 ms from now - delay_ms. The caller
  // owns the destination array. A new generation invalidates adapter history.
  virtual bool sample(unsigned delay_ms, ReferenceFrame* frames, std::size_t count,
                      std::uint64_t& generation) = 0;
};

// Valid for the lifetime of the policy. Implementations must reject unsupported
// body identities or joint orders before using a model.
struct PolicyLayout {
  std::string robot;
  std::vector<std::string> joints;
};

// Export extern "C" wbc::Policy* sim2real_wbc_create_v2(const char*, wbc::ReferenceReader*, const wbc::PolicyLayout*).
// The caller owns the returned policy. The reader lives longer than the policy.
using CreatePolicyV2 = Policy* (*)(const char* policy_yaml, ReferenceReader* reader, const PolicyLayout* layout);

// Hardware-capable plugins additionally export sim2real_wbc_allow_inline_v2.
// Reject unsupported parameters, body layout, reference assembly or driver.
// Called locally before creating policies. Must never open a device.
using AllowInlineV2 = bool (*)(const char* policy_yaml, const PolicyLayout* layout,
                              const char* reference_asset, const char* driver);

}  // namespace wbc
