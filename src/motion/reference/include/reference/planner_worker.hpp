#pragma once
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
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
  using Loader = std::function<std::unique_ptr<planner::Planner>()>;
  explicit PlannerWorker(Loader load, size_t capacity)
      : thread_([state = state_, load = std::move(load), capacity] {
          state->run(load, capacity);
        }) {}

  ~PlannerWorker() {
    bool join;
    {
      std::lock_guard<std::mutex> lock(state_->mutex_);
      state_->stop_ = true;
      join = state_->ready_ || !state_->error_.empty();
    }
    state_->wake_.notify_one();
    // An unresponsive plugin cannot be interrupted safely. Until ready, the
    // worker owns only its loader and private state, never the ROS session.
    if (join)
      thread_.join();
    else
      thread_.detach();
  }

  bool wait_until(std::chrono::steady_clock::time_point deadline) {
    std::unique_lock<std::mutex> lock(state_->mutex_);
    return state_->wake_.wait_until(lock, deadline, [&] {
      return state_->ready_ || !state_->error_.empty();
    });
  }

  void submit(PlannerRequest request) { {std::lock_guard<std::mutex> lock(state_->mutex_);state_->pending_=std::move(request);}state_->wake_.notify_one(); }
  // Single-frame planners may retry unchanged history after a failed or
  // expired prediction. Never race a completion between take() and submit.
  bool submit_if_idle(PlannerRequest request) {
    {
      std::lock_guard<std::mutex> lock(state_->mutex_);
      if(!state_->ready_||state_->busy_||state_->pending_||state_->result_)return false;
      state_->pending_=std::move(request);
    }
    state_->wake_.notify_one();
    return true;
  }
  std::optional<PlannerResult> take() { std::lock_guard<std::mutex> lock(state_->mutex_);auto out=std::move(state_->result_);state_->result_.reset();return out; }
  std::string error() {std::lock_guard<std::mutex> lock(state_->mutex_);return state_->error_;}
  bool ready() const {std::lock_guard<std::mutex> lock(state_->mutex_);return state_->ready_;}
  size_t history_frames() const {std::lock_guard<std::mutex> lock(state_->mutex_);return state_->history_frames_;}
  bool discrete_history() const {std::lock_guard<std::mutex> lock(state_->mutex_);return state_->discrete_history_;}
  bool pending() const {std::lock_guard<std::mutex> lock(state_->mutex_);return state_->busy_||state_->pending_.has_value();}
  bool trajectory() const {std::lock_guard<std::mutex> lock(state_->mutex_);return state_->trajectory_;}
  bool fixed_prefix() const {std::lock_guard<std::mutex> lock(state_->mutex_);return state_->fixed_prefix_;}
  planner::ReferenceFrame initial() const {std::lock_guard<std::mutex> lock(state_->mutex_);return state_->initial_;}
 private:
  struct State {
    void run(const Loader &load, size_t capacity) {
      try {
        auto backend = load();
        if (!backend) throw std::runtime_error("Planner loader returned no backend");
        if (stopped()) return;
        backend->reset();
        const auto n = backend->history_frames();
        if (n > capacity) throw std::runtime_error("History capacity is smaller than Planner history");
        if (stopped()) return;
        auto initial = backend->step({{}, 0, false});
        if (!initial || initial->frames.empty()) throw std::runtime_error("Planner has no initial reference");
        if (stopped()) return;
        // Never hold the shared lock across plugin calls, including metadata.
        const bool discrete = backend->discrete_history();
        const bool trajectory = backend->trajectory();
        const bool fixed = backend->fixed_prefix();
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (stop_) return;
          history_frames_ = n;
          discrete_history_ = discrete;
          trajectory_ = trajectory;
          fixed_prefix_ = fixed;
          initial_ = initial->frames.front();
          ready_ = true;
        }
        wake_.notify_one();
        uint64_t epoch=0;
        while(true) {
          PlannerRequest request;
          { std::unique_lock<std::mutex> lock(mutex_);wake_.wait(lock,[&]{return stop_||pending_.has_value();});
            if(stop_)return;
            request=std::move(*pending_);pending_.reset();busy_=true; }
          try {
            if((fixed_prefix_||discrete_history_)&&epoch!=request.epoch){backend->reset();epoch=request.epoch;}
            const auto started=std::chrono::steady_clock::now();
            auto predicted=backend->predict(request.input,request.history);
            const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
            { std::lock_guard<std::mutex> lock(mutex_);busy_=false;
              if(predicted){result_=PlannerResult{*predicted,request.epoch,request.sequence,request.pose_revision,request.input.command,ms,{}};error_.clear();} }
          } catch(const std::exception& e) {
            std::lock_guard<std::mutex> lock(mutex_);busy_=false;error_=e.what();
            result_=PlannerResult{{request.input.now_ns,{}},request.epoch,request.sequence,request.pose_revision,request.input.command,0,error_};
          }
        }
      } catch (const std::exception &e) {
        std::lock_guard<std::mutex> lock(mutex_);
        error_ = *e.what() ? e.what() : "Planner initialization failed";
        wake_.notify_one();
      }
    }

    bool stopped() {
      std::lock_guard<std::mutex> lock(mutex_);
      return stop_;
    }

    size_t history_frames_=0;
    planner::ReferenceFrame initial_;
    mutable std::mutex mutex_;std::condition_variable wake_;
    std::optional<PlannerRequest> pending_;std::optional<PlannerResult> result_;
    std::string error_;bool stop_=false,ready_=false,trajectory_=false,fixed_prefix_=false,discrete_history_=false,busy_=false;
  };
  std::shared_ptr<State> state_ = std::make_shared<State>();
  std::thread thread_;
};
} // namespace reference
