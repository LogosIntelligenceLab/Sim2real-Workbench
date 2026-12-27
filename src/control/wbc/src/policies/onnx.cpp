#include "wbc/onnx.hpp"
#include <algorithm>
namespace wbc {
VelocityOnnx::VelocityOnnx(const std::string& path, std::size_t observation_size)
    : model_(path, {{"obs", observation_size}}, {{"actions", 29}}) {}

Joints VelocityOnnx::run(const VelocityObservation& observation) {
  auto result = model_.run({{"obs", {observation.begin(), observation.end()}}});
  Joints action{};
  std::copy(result[0].values.begin(), result[0].values.end(), action.begin());
  return action;
}

}  // namespace wbc
