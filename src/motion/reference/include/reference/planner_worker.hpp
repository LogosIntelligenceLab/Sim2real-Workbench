#pragma once
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>
#include "planner/planner.hpp"
namespace reference {
struct PlannerRequest {
  planner::Input input;
  std::vector<planner::HistoryFrame> history;
  uint64_t epoch=0, sequence=0, pose_revision=0;
};
struct PlannerResult {
  planner::Prediction prediction;
  uint64_t epoch=0, sequence=0, pose_revision=0;
  planner::Vec3 command{};
  double inference_ms=0;
  std::string error;
  bool matches(uint64_t current_epoch,uint64_t current_pose_revision,uint64_t now) const {
    return epoch==current_epoch && pose_revision==current_pose_revision &&
        now>=prediction.observation_ns && now-prediction.observation_ns<100000000;
  }
};
class PlannerWorker {
 public:
  explicit PlannerWorker(std::function<std::unique_ptr<planner::Planner>()> load,size_t capacity) {
    thread_=std::thread([this,load=std::move(load),capacity] {
     try {
      backend_=load();
      backend_->reset();
      const auto n=backend_->history_frames();
      if(n>capacity)throw std::runtime_error("History capacity is smaller than Planner history");
      auto initial=backend_->step({{},0,false});
      if(!initial||initial->frames.empty())throw std::runtime_error("Planner has no initial reference");
      { std::lock_guard<std::mutex> lock(mutex_);
        history_frames_=n;discrete_history_=backend_->discrete_history();trajectory_=backend_->trajectory();fixed_prefix_=backend_->fixed_prefix();initial_=initial->frames.front();ready_=true; }
      uint64_t epoch=0;
      while(true) {
        PlannerRequest request;
        { std::unique_lock<std::mutex> lock(mutex_);wake_.wait(lock,[&]{return stop_||pending_.has_value();});
          if(stop_)return;
          request=std::move(*pending_);pending_.reset();busy_=true; }
        try {
          if((fixed_prefix_||discrete_history_)&&epoch!=request.epoch){backend_->reset();epoch=request.epoch;}
          const auto started=std::chrono::steady_clock::now();
          auto predicted=backend_->predict(request.input,request.history);
          const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
          { std::lock_guard<std::mutex> lock(mutex_);busy_=false;
            if(predicted){result_=PlannerResult{*predicted,request.epoch,request.sequence,request.pose_revision,request.input.command,ms,{}};error_.clear();} }
        } catch(const std::exception& e) {
          std::lock_guard<std::mutex> lock(mutex_);busy_=false;error_=e.what();
          result_=PlannerResult{{request.input.now_ns,{}},request.epoch,request.sequence,request.pose_revision,request.input.command,0,error_};
        }
      }
     } catch(const std::exception& e) { std::lock_guard<std::mutex> lock(mutex_);error_=e.what(); }
    });
  }
  ~PlannerWorker() {
    { std::lock_guard<std::mutex> lock(mutex_);stop_=true; }wake_.notify_one();thread_.join();
  }
  void submit(PlannerRequest request) { {std::lock_guard<std::mutex> lock(mutex_);pending_=std::move(request);}wake_.notify_one(); }
  // Single-frame planners may retry unchanged history after a failed or
  // expired prediction. Never race a completion between take() and submit.
  bool submit_if_idle(PlannerRequest request) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if(!ready_||busy_||pending_||result_)return false;
      pending_=std::move(request);
    }
    wake_.notify_one();
    return true;
  }
  std::optional<PlannerResult> take() { std::lock_guard<std::mutex> lock(mutex_);auto out=std::move(result_);result_.reset();return out; }
  std::string error() {std::lock_guard<std::mutex> lock(mutex_);return error_;}
  bool ready() const {std::lock_guard<std::mutex> lock(mutex_);return ready_;}
  size_t history_frames() const {std::lock_guard<std::mutex> lock(mutex_);return history_frames_;}
  bool discrete_history() const {std::lock_guard<std::mutex> lock(mutex_);return discrete_history_;}
  bool pending() const {std::lock_guard<std::mutex> lock(mutex_);return busy_||pending_.has_value();}
  bool trajectory() const {std::lock_guard<std::mutex> lock(mutex_);return trajectory_;}
  bool fixed_prefix() const {std::lock_guard<std::mutex> lock(mutex_);return fixed_prefix_;}
  planner::ReferenceFrame initial() const {std::lock_guard<std::mutex> lock(mutex_);return initial_;}
 private:
  std::unique_ptr<planner::Planner> backend_;
  size_t history_frames_=0;
  planner::ReferenceFrame initial_;
  mutable std::mutex mutex_;std::condition_variable wake_;std::thread thread_;
  std::optional<PlannerRequest> pending_;std::optional<PlannerResult> result_;
  std::string error_;bool stop_=false,ready_=false,trajectory_=false,fixed_prefix_=false,discrete_history_=false,busy_=false;
};
}
