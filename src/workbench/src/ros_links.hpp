#pragma once

#include <memory>
#include "runtime.hpp"

namespace wb {

// ROS node lifetimes stay inside the live server. CLI preflight uses neither link.
struct ReferenceLink {
  virtual ~ReferenceLink() = default;
  virtual Json state(bool sim) const = 0;
  virtual void mode(bool sim, const std::string& source) = 0;
  virtual void command(bool sim, const Json& value) = 0;
};
struct WbcLink {
  virtual ~WbcLink() = default;
  virtual Json state(bool sim) const = 0;
  virtual Json velocity(bool sim, const Json& body) = 0;
  virtual Json request(bool sim, const Json& body) = 0;
};
std::unique_ptr<ReferenceLink> open_reference_link();
std::unique_ptr<WbcLink> open_wbc_link();
enum class TopicCheck { Wbc, Retarget, BeforeCollection };
void preflight_topics(TopicCheck check, bool sim, bool body_only,
                      const std::string& input_source, const Json& input = Json::object(),
                      const fs::path& recorder_config = {});

}  // namespace wb
