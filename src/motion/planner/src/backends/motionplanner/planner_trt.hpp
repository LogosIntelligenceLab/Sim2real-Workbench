#pragma once
#include "common/onnx.hpp"
#include <memory>
#include <vector>

namespace planner {
class PlannerTrt {
 public:
  using Bindings = std::vector<std::pair<std::string, size_t>>;
  // Four static float inputs and one or two float outputs.
  PlannerTrt(const std::string& engine, const Bindings& bindings, unsigned euler_steps=1,
             const std::string& schedule_engine={});
  ~PlannerTrt();
  std::vector<float> run(const std::vector<robot::common::Tensor>& inputs,
                         std::vector<float>* second_output = nullptr);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
