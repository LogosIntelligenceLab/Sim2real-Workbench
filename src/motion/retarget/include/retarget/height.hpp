#pragma once

#include <cmath>
#include <stdexcept>
#include <string>

namespace retarget {
// Per-backend input contract. Discovery must work without constructing a solver.
enum class HeightMode { none, optional, required };
HeightMode height_mode(const std::string& backend);

inline const char* height_mode_name(HeightMode mode) {
  switch (mode) {
    case HeightMode::none: return "none";
    case HeightMode::optional: return "optional";
    case HeightMode::required: return "required";
  }
  throw std::invalid_argument("Unknown Retarget height mode");
}

inline void require_height(HeightMode mode, double metres) {
  if (mode == HeightMode::required && (!std::isfinite(metres) || metres <= 0))
    throw std::invalid_argument("Retarget requires --actual-human-height METRES");
}
}  // namespace retarget
