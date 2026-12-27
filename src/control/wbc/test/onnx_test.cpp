#include "wbc/onnx.hpp"

#include <cassert>
#include <cmath>

int main(int argc, char** argv) {
  assert(argc == 3);
  wbc::VelocityOnnx velocity(argv[1]);
  wbc::VelocityObservation obs(98);
  for (std::size_t i = 0; i < obs.size(); ++i)
    obs[i] = static_cast<float>(static_cast<int>(i % 17) - 8) * 0.01f;
  const auto action = velocity.run(obs);
  for (float value : action) assert(std::isfinite(value));
  wbc::OnnxModel mimic(argv[2], {{"command", 304}, {"policy", 535}},
                              {{"action", 29}, {"priv_student", 512}});
  std::vector<float> command(304), policy(535);
  for (std::size_t i = 0; i < command.size(); ++i)
    command[i] = static_cast<float>(static_cast<int>(i % 19) - 9) * 0.01f;
  for (std::size_t i = 0; i < policy.size(); ++i)
    policy[i] = static_cast<float>(static_cast<int>(i % 23) - 11) * 0.01f;
  const auto output = mimic.run({{"command", command}, {"policy", policy}});
  assert(output.size() == 2);
  for (const auto& tensor : output)
    for (float value : tensor.values) assert(std::isfinite(value));
}
