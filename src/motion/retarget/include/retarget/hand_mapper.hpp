#pragma once
// Source compatibility for existing external hand mapper plugins.
#include <hand_mapping/mapper.hpp>
namespace retarget {
using hand_mapping::FingerPose;
using hand_mapping::HandInput;
using hand_mapping::HandTarget;
using hand_mapping::HandMapper;
using hand_mapping::HandMapperConfig;
using hand_mapping::make_hand_mapper;
using hand_mapping::available_hand_mappers;
}
#define ROBOT_RETARGET_REGISTER_HAND_MAPPER ROBOT_HAND_MAPPING_REGISTER_MAPPER
