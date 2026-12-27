#include "ik_common/model.hpp"

namespace ik_common {
Model load_model(const std::string &path) {
  char error[2048]{};
  Model m(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)),
          mj_deleteModel);
  if (!m)
    throw std::runtime_error("MuJoCo: " + std::string(error));
  return m;
}
} // namespace ik_common
