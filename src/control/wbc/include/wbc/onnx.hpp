#pragma once

#include "wbc/velocity.hpp"
#include "common/onnx.hpp"

#include <memory>
#include <string>
#include <vector>

namespace wbc {

using robot::common::Tensor;
using robot::common::OnnxModel;

class VelocityOnnx final : public VelocityInference {
public:
  explicit VelocityOnnx(const std::string& path, std::size_t observation_size = 98);
  Joints run(const VelocityObservation& observation) override;
private:
  OnnxModel model_;
};

}  // namespace wbc
