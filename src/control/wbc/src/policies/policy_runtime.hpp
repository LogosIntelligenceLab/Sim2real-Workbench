#pragma once

#include "wbc/reference_buffer.hpp"
#include <functional>
#include <memory>
#include <nlohmann/json.hpp>

namespace wbc {

void check_models(const Config& config, const PolicyCatalog& catalog);
std::string policy_target_error(const Config& config, const PolicyCatalog& catalog, bool inline_io);
void describe_policies(nlohmann::json& report, const PolicyCatalog& catalog, const Config* config);

struct PolicyTrace {
  std::string name;
  std::array<char, 8> magic;
  std::array<std::uint32_t, 2> input_sizes;
  std::function<void(std::vector<float>&)> snapshot;
};

// Model and reference ownership stays off the ROS wiring and FSM paths.
// Destruction order matters: policies must die before their sources and plugins.
struct PolicyRuntime {
  PolicyRuntime(const Config& config, const PolicyCatalog& catalog,
                const std::string& motion_file, bool inline_io, bool checking);

  const bool inline_io;
  bool offline = false;
  std::unique_ptr<ReferenceBuffer> buffer;
  std::function<std::optional<std::pair<std::string, std::uint64_t>>()> source_sample;

private:
  std::vector<std::shared_ptr<void>> dependencies;
  std::map<std::string, std::unique_ptr<Policy>> owned;
public:
  std::map<std::string, Policy*> policies;
  std::optional<PolicyTrace> trace;

  // Adapters can retain model-specific readers and inference objects here.
  // The shared_ptr captures the concrete destructor without changing the SDK.
  template<class T, class... Args>
  T& keep(Args&&... args) {
    auto item = std::make_shared<T>(std::forward<Args>(args)...);
    dependencies.push_back(item);
    return *item;
  }
};

}  // namespace wbc
