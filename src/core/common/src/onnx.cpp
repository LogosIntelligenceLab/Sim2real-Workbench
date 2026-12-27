#include "common/onnx.hpp"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace robot::common {
namespace {
std::vector<int64_t> concrete_shape(std::vector<int64_t> shape, bool dynamic_batch_one) {
  // Opt-in only: a symbolic leading batch axis is bound to one. Other dynamic
  // axes remain invalid, and existing callers retain strict fixed shapes.
  if(dynamic_batch_one && shape.size()==2 && shape[0]==-1)shape[0]=1;
  return shape;
}
std::size_t elements(const std::vector<int64_t>& shape) {
  std::size_t result = 1;
  for (auto dim : shape) {
    if (dim <= 0)
      throw std::invalid_argument(
          "ONNX model has a dynamic or zero tensor dimension");
    result *= static_cast<std::size_t>(dim);
  }
  return result;
}

std::vector<std::size_t> verify(
    const Ort::Session& session, bool input,
    const std::vector<std::pair<std::string, std::size_t>>& expected,
    bool dynamic_batch_one) {
  const std::size_t count =
      input ? session.GetInputCount() : session.GetOutputCount();
  if (count != expected.size())
    throw std::invalid_argument("ONNX model tensor count changed");
  Ort::AllocatorWithDefaultOptions allocator;
  std::vector<std::size_t> indices;
  for (std::size_t i = 0; i < count; ++i) {
    std::size_t index = 0;
    for (; index < count; ++index) {
      const auto name = input
                            ? session.GetInputNameAllocated(index, allocator)
                            : session.GetOutputNameAllocated(index, allocator);
      if (expected[i].first == name.get()) break;
    }
    if (index == count)
      throw std::invalid_argument("ONNX model tensor name changed");
    const auto type = input ? session.GetInputTypeInfo(index)
                            : session.GetOutputTypeInfo(index);
    if (type.GetONNXType() != ONNX_TYPE_TENSOR) {
      throw std::invalid_argument("ONNX model tensor name or type changed");
    }
    const auto tensor = type.GetTensorTypeAndShapeInfo();
    if (tensor.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        elements(concrete_shape(tensor.GetShape(),dynamic_batch_one)) != expected[i].second) {
      throw std::invalid_argument("ONNX model tensor shape changed");
    }
    indices.push_back(index);
  }
  return indices;
}
}  // namespace

struct OnnxModel::Impl {
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "robot_common"};
  Ort::SessionOptions options;
  Ort::Session session{nullptr};
  Ort::MemoryInfo memory{
      Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)};
  std::vector<std::pair<std::string, std::size_t>> inputs, outputs;
  std::vector<const char*> input_names, output_names;
  std::vector<std::size_t> input_indices;
  bool dynamic_batch_one;

  Impl(const std::string& path,
       std::vector<std::pair<std::string, std::size_t>> in,
       std::vector<std::pair<std::string, std::size_t>> out,
       int default_threads, bool bind_batch_one)
      : inputs(std::move(in)), outputs(std::move(out)), dynamic_batch_one(bind_batch_one) {
    // Small policies default to one thread; larger policies can select a
    // measured default.
    const char* threads = std::getenv("SIM2REAL_ORT_NUM_THREADS");
    options.SetIntraOpNumThreads(threads ? std::stoi(threads)
                                         : default_threads);
    options.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
    // Inference runs at 50 Hz; let workers sleep between control steps.
    options.AddConfigEntry("session.intra_op.allow_spinning", "0");
    options.AddConfigEntry("session.inter_op.allow_spinning", "0");
    session = Ort::Session(env, path.c_str(), options);
    input_indices = verify(session, true, inputs, dynamic_batch_one);
    verify(session, false, outputs, dynamic_batch_one);
    for (const auto& item : inputs) input_names.push_back(item.first.c_str());
    for (const auto& item : outputs) output_names.push_back(item.first.c_str());
  }
};

OnnxModel::OnnxModel(
    const std::string& path,
    const std::vector<std::pair<std::string, std::size_t>>& inputs,
    const std::vector<std::pair<std::string, std::size_t>>& outputs,
    int default_threads)
    : OnnxModel(path,inputs,outputs,default_threads,false) {}

OnnxModel::OnnxModel(
    const std::string& path,
    const std::vector<std::pair<std::string, std::size_t>>& inputs,
    const std::vector<std::pair<std::string, std::size_t>>& outputs,
    int default_threads, bool dynamic_batch_one)
    : impl_(std::make_unique<Impl>(path, inputs, outputs, default_threads, dynamic_batch_one)) {}
OnnxModel::~OnnxModel() = default;

std::vector<Tensor> OnnxModel::run(const std::vector<Tensor>& inputs) {
  if (inputs.size() != impl_->inputs.size())
    throw std::invalid_argument("ONNX input count mismatch");
  std::vector<Ort::Value> values;
  values.reserve(inputs.size());
  for (std::size_t i = 0; i < inputs.size(); ++i) {
    if (inputs[i].name != impl_->inputs[i].first ||
        inputs[i].values.size() != impl_->inputs[i].second) {
      throw std::invalid_argument("ONNX input name or shape mismatch");
    }
    // The model's fixed dimensions can be recovered from its metadata.
    const auto shape = concrete_shape(impl_->session.GetInputTypeInfo(impl_->input_indices[i])
                           .GetTensorTypeAndShapeInfo()
                           .GetShape(),impl_->dynamic_batch_one);
    values.push_back(Ort::Value::CreateTensor<float>(
        impl_->memory, const_cast<float*>(inputs[i].values.data()),
        inputs[i].values.size(), shape.data(), shape.size()));
  }
  auto result = impl_->session.Run(
      Ort::RunOptions{nullptr}, impl_->input_names.data(), values.data(),
      values.size(), impl_->output_names.data(), impl_->output_names.size());
  std::vector<Tensor> outputs;
  outputs.reserve(result.size());
  for (std::size_t i = 0; i < result.size(); ++i) {
    if (!result[i].IsTensor() ||
        result[i].GetTensorTypeAndShapeInfo().GetElementCount() !=
            impl_->outputs[i].second) {
      throw std::runtime_error("ONNX output shape changed at runtime");
    }
    const float* data = result[i].GetTensorData<float>();
    outputs.push_back(
        {impl_->outputs[i].first,
         std::vector<float>(data, data + impl_->outputs[i].second)});
  }
  return outputs;
}

}  // namespace robot::common
