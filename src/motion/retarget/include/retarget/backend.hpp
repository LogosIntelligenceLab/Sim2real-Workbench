#pragma once
#include "retarget/retargeter.hpp"
#include <common/backend.hpp>

#define ROBOT_RETARGET_REGISTER_BACKEND(id_string, Class) \
  ROBOT_REGISTER_BACKEND(robot_retarget, id_string, ::retarget::Retargeter, ::nlohmann::json, Class)
