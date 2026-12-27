#pragma once
#include "planner/types.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace planner::motion38 {
using Matrix = Eigen::Matrix3d;
using Vector = Eigen::Vector3d;

inline Matrix rotation(const Quat& q) {
  Eigen::Quaterniond value(q[0], q[1], q[2], q[3]);
  if (!std::isfinite(value.norm()) || value.norm() < 1e-8)
    throw std::invalid_argument("Invalid MotionPlanner quaternion");
  return value.normalized().toRotationMatrix();
}

template<class Range>
void finite(const Range& values) {
  for (float x : values)
    if (!std::isfinite(x)) throw std::invalid_argument("Nonfinite MotionPlanner data");
}

inline ReferenceFrame decode_motion38(const float* row, const Vector& origin, const Matrix& heading,
                               Quat& previous, int64_t offset_ns) {
  ReferenceFrame frame;
  const Vector xyz = origin + heading * Vector(row[0],row[1],row[2]);
  frame.position = {float(xyz[0]),float(xyz[1]),float(xyz[2])};
  finite(frame.position);
  Vector a(row[3],row[4],row[5]), b(row[6],row[7],row[8]);
  if (a.norm() < 1e-8) throw std::runtime_error("Degenerate Motion38 rotation");
  a.normalize();
  b -= a.dot(b)*a;
  if (b.norm() < 1e-8) throw std::runtime_error("Collinear Motion38 rotation");
  b.normalize();
  Matrix rows;
  rows.row(0) = a.transpose();
  rows.row(1) = b.transpose();
  rows.row(2) = a.cross(b).transpose();
  Eigen::Quaterniond q(heading * rows);
  q.normalize();
  if (q.dot(Eigen::Quaterniond(previous[0],previous[1],previous[2],previous[3])) < 0)
    q.coeffs() *= -1;
  frame.orientation = {float(q.w()),float(q.x()),float(q.y()),float(q.z())};
  previous = frame.orientation;
  std::copy(row+9, row+38, frame.q.begin());
  frame.offset_ns = offset_ns;
  return frame;
}
}  // namespace planner::motion38
