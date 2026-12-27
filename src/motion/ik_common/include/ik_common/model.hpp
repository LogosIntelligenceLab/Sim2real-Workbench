#pragma once
#include <Eigen/Dense>
#include <mujoco/mujoco.h>
#include <memory>
#include <stdexcept>
#include <string>

namespace ik_common {
using Matrix =
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
Model load_model(const std::string& path);
} // namespace ik_common
