#pragma once
#include "planner/planner.hpp"
#include <common/backend.hpp>

#define ROBOT_PLANNER_REGISTER_BACKEND(id_string, Class) \
  ROBOT_REGISTER_BACKEND(robot_planner, id_string, ::planner::Planner, ::planner::Config, Class)
