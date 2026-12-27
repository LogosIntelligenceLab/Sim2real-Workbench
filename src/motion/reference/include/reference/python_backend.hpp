#pragma once
#include <robot_description/body.hpp>
#include <memory>
#include <optional>
#include <string>
#include "reference/history.hpp"

namespace reference {
class PythonBackend {
 public:
  virtual ~PythonBackend() = default;
  virtual void poll(uint64_t now) = 0;
  virtual bool ready() const = 0;
  virtual size_t history_frames() const = 0;
  virtual uint64_t period_ns() const = 0;
  virtual const std::string& status() const = 0;
  virtual bool inference_in_flight() const = 0;
  virtual uint64_t inference_requests() const = 0;
  virtual void submit(const std::string& session, uint64_t epoch, uint64_t sequence,
                      const std::vector<Record>& history, const std::string& instruction, uint64_t now) = 0;
  virtual std::optional<Pose> sample(const std::string& session, uint64_t epoch, uint64_t now) = 0;
  virtual void invalidate() = 0;
};
std::unique_ptr<PythonBackend> make_python_backend(const std::string& endpoint, uint64_t timeout_ns,
                                                   const robot::description::BodyLayout& layout);
}
