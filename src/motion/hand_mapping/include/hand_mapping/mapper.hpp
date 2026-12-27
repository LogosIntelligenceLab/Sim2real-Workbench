#pragma once

#include <common/backend.hpp>
#include <robot_description/body.hpp>
#include <nlohmann/json.hpp>
#include <array>
#include <optional>

namespace hand_mapping {

using FingerPose = std::array<float, 90>;  // 15 human finger rotations, 6D each
struct HandInput {
  size_t side;  // zero is left
  double closure;  // VR trigger in [0, 1], after deadband and slew limit
  std::optional<FingerPose> pose;  // provided for finger tracking
};
struct HandTarget {
  std::vector<double> joints;  // radians in the exact order of the selected side
  std::optional<FingerPose> human_pose;  // omit if the mapper only produces robot angles
};
struct HandMapperConfig {
  const robot::description::BodyLayout& body;
  const robot::description::HandLayout& hands;
  std::string source;
  nlohmann::json parameters;
};

class HandMapper {
 public:
  virtual ~HandMapper() = default;
  virtual void reset() = 0;
  virtual std::optional<HandTarget> map(const HandInput&) = 0;
};

std::unique_ptr<HandMapper> make_hand_mapper(const robot::description::BodyLayout&,
                                            const nlohmann::json&, const std::string& source);
std::vector<std::string> available_hand_mappers();
void load_defaults(const robot::description::BodyLayout&, nlohmann::json& settings);
double advance_trigger(double previous, double trigger, double dt);

}  // namespace hand_mapping

#define ROBOT_HAND_MAPPING_REGISTER_MAPPER(id, Class) \
  ROBOT_REGISTER_BACKEND(robot_hand_mapping, id, ::hand_mapping::HandMapper, ::hand_mapping::HandMapperConfig, Class)
