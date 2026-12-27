#include "registry.hpp"
#include <stdexcept>

namespace wbc {
const PolicyCatalog& builtin_policies() {
  static const auto catalog = [] {
    PolicyCatalog result;
    policies::register_builtins([&](const char* id, const Backend& backend, auto adapter) {
      if (!adapter.enabled) return;
      if (!result.emplace(id, backend).second)
        throw std::logic_error("Duplicate built-in WBC backend: " + std::string(id));
    });
    return result;
  }();
  return catalog;
}
}  // namespace wbc
