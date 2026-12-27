#pragma once
#include "pico/decoder.hpp"
#include <condition_variable>
#include <deque>
#include <mutex>
namespace pico {
class PacketReader {
 public:
  virtual ~PacketReader()=default;
  virtual bool read(Packet&)=0;
};
// Own all callback memory. A bounded FIFO preserves button edges until overflow,
// at which point the oldest packet is dropped and the cumulative loss is explicit.
class PacketQueue {
  std::mutex mutex_;std::condition_variable ready_;std::deque<Packet> queue_;
  std::string stream_=peripheral::uuid();uint64_t sequence_=0,dropped_=0;size_t capacity_;
 public:
  explicit PacketQueue(size_t capacity=256):capacity_(capacity) {
    if(!capacity) throw std::invalid_argument("queue capacity must be positive");
  }
  void reset_stream() {std::lock_guard<std::mutex> lock(mutex_);stream_=peripheral::uuid();sequence_=0;}
  void push(std::string device,std::string data,uint64_t mono,uint64_t wall) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(queue_.size()==capacity_) {queue_.pop_front();++dropped_;}
    queue_.push_back({stream_,std::move(device),std::move(data),sequence_++,mono,wall,dropped_});
    ready_.notify_one();
  }
  bool read(Packet& p,std::chrono::milliseconds timeout=std::chrono::milliseconds(100)) {
    std::unique_lock<std::mutex> lock(mutex_);ready_.wait_for(lock,timeout,[this]{return !queue_.empty();});
    if(queue_.empty()) return false;
    p=std::move(queue_.front());queue_.pop_front();return true;
  }
};
}
