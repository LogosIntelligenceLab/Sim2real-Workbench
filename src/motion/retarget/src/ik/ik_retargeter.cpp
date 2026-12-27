#include "retarget/ik_retargeter.hpp"

namespace retarget {

Output IKRetargeter::compute(const InputFrame &frame) {
  const auto &body = frame.body;
  Body aligned;
  for (size_t i = 0; i < body.size(); ++i) {
    const auto &p = body[i];
    aligned[i].p = Vec(p.position[0], p.position[1], p.position[2]);
    aligned[i].q = Quat(p.quaternion_xyzw[3], p.quaternion_xyzw[0],
                        p.quaternion_xyzw[1], p.quaternion_xyzw[2]);
  }
  ik_.targets(aligned);
  if (frame.reset)
    ik_.reset();
  ik_.solve();
  Output output;
  output.qpos = ik_.qpos();
  output.joint_pos = ik_.joints();
  const auto &scaled = ik_.scaled();
  for (size_t i = 0; i < output.viewer_body.size(); ++i) {
    output.viewer_body[i].position = {scaled[i].p.x(), scaled[i].p.y(),
                                      scaled[i].p.z()};
    output.viewer_body[i].quaternion_xyzw = {
        scaled[i].q.x(), scaled[i].q.y(), scaled[i].q.z(), scaled[i].q.w()};
  }
  output.viewer_body_valid = true;
  const auto scales = ik_.scales();
  for (const auto &item : scales.items())
    output.viewer_joint_names.push_back(item.key());
  return output;
}

Json IKRetargeter::metadata() const {
  return {{"backend", config_.value("backend",std::string("ik"))}, {"human_scale_table", ik_.scales()},
          {"ik_match_table1", config_.at("ik").at("ik_match_table1")},
          {"ik_match_table2", config_.at("ik").at("ik_match_table2")},
          {"ground", {0, 0, config_.at("ik").at("ground_height")}},
          {"gmr_ground_offset", 0.}, {"solver", "daqp"},
          {"damping", .5}, {"max_iter", 10}};
}

} // namespace retarget
