#pragma once

#include "wbc/policy_extension.hpp"
#include <atomic>
#include "wbc/reference_buffer.hpp"

namespace wbc {
PolicyCatalog installed_policies();

class PolicyExtension final : public ReferenceReader {
 public:
  PolicyExtension(const Backend& backend, ReferenceBuffer& buffer, const std::string& robot);
  PolicyExtension(const PolicyExtension&) = delete;
  PolicyExtension& operator=(const PolicyExtension&) = delete;
  ~PolicyExtension() override;
  std::unique_ptr<Policy> create(const std::string& yaml);
  void require_inline(const PolicyRegistration& policy);
  void check(const std::string& yaml, const RobotState& neutral, const SafetyConfig& safety, bool inline_io);
  void begin_step() { sampled_ = 0; }
  std::uint64_t sampled_generation() const { return sampled_; }
  bool sample(unsigned delay_ms, ReferenceFrame* frames, std::size_t count,
              std::uint64_t& generation) override;
 private:
  ReferenceBuffer& buffer_;
  void* handle_;
  CreatePolicyV2 create_;
  const PolicyLayout layout_;
  std::atomic<std::uint64_t> sampled_{0};
};
}  // namespace wbc
