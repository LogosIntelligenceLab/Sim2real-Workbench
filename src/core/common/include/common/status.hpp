#pragma once

#include <string>

namespace robot::common {

enum class ErrorCode {
  ok,
  invalid_argument,
  stale,
  out_of_order,
  io_error,
  parse_error,
};

struct Status {
  ErrorCode code{ErrorCode::ok};
  std::string message;

  [[nodiscard]] bool ok() const noexcept { return code == ErrorCode::ok; }
};

}  // namespace robot::common
