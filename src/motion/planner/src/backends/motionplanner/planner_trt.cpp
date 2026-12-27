#include "planner_trt.hpp"
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <array>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace planner {
namespace {
void check(cudaError_t error){if(error!=cudaSuccess)throw std::runtime_error(cudaGetErrorString(error));}
struct Logger:nvinfer1::ILogger {
  void log(Severity severity,const char* message) noexcept override {
    if(severity<=Severity::kWARNING)std::cerr<<"Planner TensorRT: "<<message<<'\n';
  }
};
}
struct PlannerTrt::Impl {
  Logger logger;
  std::unique_ptr<nvinfer1::IRuntime> runtime;
  std::unique_ptr<nvinfer1::ICudaEngine> engine;
  std::unique_ptr<nvinfer1::IExecutionContext> context;
  std::unique_ptr<nvinfer1::ICudaEngine> schedule_engine;
  std::unique_ptr<nvinfer1::IExecutionContext> schedule_context;
  float* schedule = nullptr;
  size_t step_size = 1;
  cudaStream_t stream=nullptr;
  std::vector<void*> buffers;
  Bindings bindings;
  unsigned steps = 1;
  cudaGraphExec_t graph = nullptr;
  ~Impl(){
    if(graph)cudaGraphExecDestroy(graph);
    if(schedule)cudaFree(schedule);
    for(auto buffer:buffers)if(buffer)cudaFree(buffer);
    if(stream)cudaStreamDestroy(stream);
  }
  void prepare_loop(){
    if(steps==1)return;
    if(!steps||bindings[1].second!=bindings.back().second||bindings[3].second!=1)
      throw std::invalid_argument("Invalid Planner feedback buffers");
    if(!schedule_context){
      std::vector<float> times(steps);
      for(unsigned i=0;i<steps;++i)times[i]=float(i)/steps;
      check(cudaMalloc(reinterpret_cast<void**>(&schedule),steps*sizeof(float)));
      check(cudaMemcpy(schedule,times.data(),steps*sizeof(float),cudaMemcpyHostToDevice));
    }
    // Warm the static context once. Keep the complete trajectory on the GPU
    // between Euler steps, and capture only one field to bound graph memory.
    for(size_t i=0;i<4;++i)check(cudaMemsetAsync(buffers[i],0,(i==3?step_size:bindings[i].second)*sizeof(float),stream));
    if(schedule_context&&!schedule_context->enqueueV3(stream))throw std::runtime_error("Planner schedule warm-up failed");
    if(!context->enqueueV3(stream))throw std::runtime_error("Planner warm-up failed");
    check(cudaStreamSynchronize(stream));
    check(cudaStreamBeginCapture(stream,cudaStreamCaptureModeThreadLocal));
    const bool captured=context->enqueueV3(stream);
    cudaGraph_t definition=nullptr;
    check(cudaStreamEndCapture(stream,&definition));
    const auto status=cudaGraphInstantiate(&graph,definition,nullptr,nullptr,0);
    cudaGraphDestroy(definition);
    check(status);
    if(!captured)throw std::runtime_error("Planner CUDA graph capture failed");
  }
  std::unique_ptr<nvinfer1::ICudaEngine> deserialize(const std::string& path){
    std::ifstream file(path,std::ios::binary|std::ios::ate);
    if(!file||file.tellg()<=0)throw std::invalid_argument("Cannot read Planner engine");
    std::vector<char> bytes(static_cast<size_t>(file.tellg()));
    if(!file.seekg(0).read(bytes.data(),bytes.size()))throw std::runtime_error("Incomplete Planner engine");
    return std::unique_ptr<nvinfer1::ICudaEngine>(runtime->deserializeCudaEngine(bytes.data(),bytes.size()));
  }
  void load(const std::string& path,const std::string& schedule_path){
    runtime.reset(nvinfer1::createInferRuntime(logger));if(!runtime)throw std::runtime_error("Cannot create TensorRT runtime");
    if(bindings.size()!=5 && !(bindings.size()==6 && steps==1 && schedule_path.empty()))
      throw std::invalid_argument("Expected four Planner inputs and one or two outputs");
    buffers.resize(bindings.size());
    engine=deserialize(path);
    if(!engine||engine->getNbIOTensors()!=static_cast<int>(bindings.size()))throw std::runtime_error("Invalid Planner engine");
    context.reset(engine->createExecutionContext());if(!context)throw std::runtime_error("Cannot create Planner CUDA context");
    int least=0,greatest=0;check(cudaDeviceGetStreamPriorityRange(&least,&greatest));
    check(cudaStreamCreateWithPriority(&stream,cudaStreamNonBlocking,least));
    auto tensors=bindings;
    if(!schedule_path.empty()){
      // The split TensorRT field consumes both branches' scale/shift vectors
      // for three time segments, rather than the scalar Euler time.
      if(steps!=5||bindings[2].second!=133)throw std::invalid_argument("Invalid Planner schedule contract");
      step_size=2*3*(16*2048+1024);
      tensors[3]={"modulation",step_size};
      schedule_engine=deserialize(schedule_path);
      if(!schedule_engine||schedule_engine->getNbIOTensors()!=2)throw std::runtime_error("Invalid Planner schedule engine");
      for(const auto* name:{"control","schedule"}){
        const bool input=std::string(name)=="control";
        const auto shape=schedule_engine->getTensorShape(name);
        if(schedule_engine->getTensorIOMode(name)!=(input?nvinfer1::TensorIOMode::kINPUT:nvinfer1::TensorIOMode::kOUTPUT)||
           schedule_engine->getTensorDataType(name)!=nvinfer1::DataType::kFLOAT||
           (input ? shape.nbDims!=2||shape.d[0]!=1||shape.d[1]!=133 :
                    shape.nbDims!=4||shape.d[0]!=5||shape.d[1]!=2||shape.d[2]!=3||shape.d[3]!=33792))
          throw std::invalid_argument("Planner schedule tensor mismatch");
      }
      schedule_context.reset(schedule_engine->createExecutionContext());
      check(cudaMalloc(reinterpret_cast<void**>(&schedule),steps*step_size*sizeof(float)));
    }
    for(size_t i=0;i<tensors.size();++i){
      const auto mode=engine->getTensorIOMode(tensors[i].first.c_str());
      if(mode!=(i<4?nvinfer1::TensorIOMode::kINPUT:nvinfer1::TensorIOMode::kOUTPUT)||engine->getTensorDataType(tensors[i].first.c_str())!=nvinfer1::DataType::kFLOAT)
        throw std::invalid_argument("Planner engine binding contract mismatch");
      const auto dims=engine->getTensorShape(tensors[i].first.c_str());size_t count=1;
      for(int d=0;d<dims.nbDims;++d){if(dims.d[d]<=0)throw std::invalid_argument("Dynamic Planner engine binding");count*=dims.d[d];}
      if(count!=tensors[i].second)throw std::invalid_argument("Planner engine shape mismatch");
      check(cudaMalloc(&buffers[i],tensors[i].second*sizeof(float)));
      if(!context->setTensorAddress(tensors[i].first.c_str(),buffers[i]))throw std::runtime_error("Cannot bind Planner tensor");
    }
    if(schedule_engine&&(!schedule_context||!schedule_context->setTensorAddress("control",buffers[2])||
        !schedule_context->setTensorAddress("schedule",schedule)))throw std::runtime_error("Cannot bind Planner schedule");
  }
};
PlannerTrt::PlannerTrt(const std::string& path,const Bindings& bindings,unsigned euler_steps,const std::string& schedule_engine):impl_(std::make_unique<Impl>()){
  impl_->bindings=bindings;impl_->steps=euler_steps;impl_->load(path,schedule_engine);impl_->prepare_loop();
}
PlannerTrt::~PlannerTrt()=default;
std::vector<float> PlannerTrt::run(const std::vector<robot::common::Tensor>& inputs, std::vector<float>* second_output){
  if((impl_->bindings.size()==6) != bool(second_output))throw std::invalid_argument("Planner output count mismatch");
  auto& m=*impl_;if(inputs.size()!=4)throw std::invalid_argument("Planner engine requires four tensors");
  for(size_t i=0;i<4;++i){
    if(inputs[i].name!=m.bindings[i].first||inputs[i].values.size()!=m.bindings[i].second)throw std::invalid_argument("Planner engine input mismatch");
    if(i==3&&m.schedule_context)continue;
    check(cudaMemcpyAsync(m.buffers[i],inputs[i].values.data(),m.bindings[i].second*sizeof(float),cudaMemcpyHostToDevice,m.stream));
  }
  if(m.graph){
    if(m.schedule_context&&!m.schedule_context->enqueueV3(m.stream))throw std::runtime_error("Planner schedule failed");
    for(unsigned step=0;step<m.steps;++step){
      check(cudaMemcpyAsync(m.buffers[3],m.schedule+step*m.step_size,m.step_size*sizeof(float),cudaMemcpyDeviceToDevice,m.stream));
      if(step)check(cudaMemcpyAsync(m.buffers[1],m.buffers[4],m.bindings[1].second*sizeof(float),cudaMemcpyDeviceToDevice,m.stream));
      check(cudaGraphLaunch(m.graph,m.stream));
    }
  }else if(!m.context->enqueueV3(m.stream))throw std::runtime_error("Planner CUDA inference failed");
  std::vector<float> output(m.bindings[4].second);
  if(second_output){
    second_output->resize(m.bindings[5].second);
    check(cudaMemcpyAsync(second_output->data(),m.buffers[5],second_output->size()*sizeof(float),cudaMemcpyDeviceToHost,m.stream));
  }
  check(cudaMemcpyAsync(output.data(),m.buffers[4],output.size()*sizeof(float),cudaMemcpyDeviceToHost,m.stream));
  check(cudaStreamSynchronize(m.stream));return output;
}
}
