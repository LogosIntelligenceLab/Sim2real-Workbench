#pragma once
#include "retarget/core.hpp"
#include <deque>
#include <iomanip>
#include <iostream>
#include <optional>
#include <set>
#include <sstream>
namespace retarget {
inline double quantile(std::vector<double> values, double q) {
  std::sort(values.begin(), values.end());
  double x = q * (values.size() - 1);
  size_t i = size_t(x);
  return values[i] +
         (values[std::min(i + 1, values.size() - 1)] - values[i]) * (x - i);
}
inline Quat yaw(const Quat &q) {
  auto f = q.cast<float>();
  float a = std::atan2(2.f * (f.w() * f.z() + f.x() * f.y()),
                       1.f - 2.f * (f.y() * f.y() + f.z() * f.z()));
  return Quat(Eigen::Quaternionf(std::cos(a / 2), 0, 0, std::sin(a / 2))
                  .normalized()
                  .cast<double>());
}
inline Vec xy(const Vec &p) { return Vec(float(p.x()), float(p.y()), 0); }
struct Ground {
  double offset = 0, target_height = .01;
  int count = 0, required = 30;
  std::string strategy = "bootstrap";
  uint64_t revision = 1, last_stamp = 0, completions = 0, announcements = 0;
  bool announce_pending = true, fixed_after_bootstrap = false;
  std::deque<std::pair<double, double>> samples;
  double reported_offset = 0, reported_at = -1;
  uint64_t unreported_adjustments = 0;
  void clear() {
    samples.clear();
    last_stamp = 0;
  }
  void restart(bool announce = false) {
    announce_pending |= announce;
    count = 0;
    clear();
    reported_at = -1;
    unreported_adjustments = 0;
    ++revision;
  }
  void update(double z, uint64_t stamp, double now) {
    if (strategy == "none") {
      offset = 0;
      return;
    }
    if (strategy == "per_frame") {
      offset = target_height - z;
      return;
    }
    if (count < required) {
      clear();
      offset = target_height - z;
      if (++count == required) {
        ++completions;
        if (announce_pending) ++announcements;
        announce_pending = false;
        reported_offset = offset;
        reported_at = now;
        unreported_adjustments = 0;
        std::cout << "[ground] initial calibration complete: offset=" << offset
                  << " m (raw minimum=" << z << " m, target=" << target_height
                  << " m)\n";
      }
      return;
    }
    if (fixed_after_bootstrap)
      return;
    if (stamp > 0 && stamp == last_stamp)
      return;
    double dt = samples.empty() ? 0 : now - samples.back().first;
    if (!std::isfinite(z) || dt > .25 || dt < 0) {
      clear();
      dt = 0;
    }
    if (!std::isfinite(z))
      return;
    last_stamp = stamp;
    samples.emplace_back(now, z);
    while (samples.size() > 1 && samples[1].first <= now - 1.)
      samples.pop_front();
    if (now - samples.front().first < 1.)
      return;
    std::vector<double> heights;
    double mean = 0;
    for (auto p : samples) {
      heights.push_back(p.second);
      mean += p.second;
    }
    mean /= heights.size();
    double variance = 0;
    for (double h : heights)
      variance += (h - mean) * (h - mean);
    variance /= heights.size();
    if (std::sqrt(variance) >= .005)
      return;
    double next = target_height - quantile(heights, .5),
           error = next - offset;
    if (std::abs(error) <= .02)
      return;
    offset = next;
    ++unreported_adjustments;
    // Report cumulative movement; the stable rolling median can change every frame.
    if (reported_at >= 0 && std::abs(offset - reported_offset) < .01 &&
        now - reported_at < 5.)
      return;
    std::ostringstream report;
    report << std::fixed << std::setprecision(4)
           << "[ground] automatic drift adjustment: offset=" << reported_offset
           << " -> " << offset << " m (net " << std::showpos
           << std::setprecision(1) << (offset - reported_offset) * 1000
           << std::noshowpos << " mm across " << unreported_adjustments
           << " updates)\n";
    std::cout << report.str();
    reported_offset = offset;
    reported_at = now;
    unreported_adjustments = 0;
  }
};
struct Height {
  bool automatic = true, pending = true;
  double height = 0, started = -1;
  uint64_t revision = 0, last_stamp = 0;
  std::string message = "Estimating body height (0.5 s)";
  std::vector<std::pair<double, std::array<double, 9>>> samples;
  std::optional<Body> previous;
  void restart() {
    pending = true;
    started = -1;
    samples.clear();
    last_stamp = 0;
    previous.reset();
    message = "Estimating body height (0.5 s)";
  }
  bool update(const Body &body, uint64_t stamp, double now) {
    if (!automatic || !pending)
      return false;
    if (started < 0)
      started = now;
    constexpr int bones[9][2] = {{1, 4}, {4, 7}, {2, 5},  {5, 8},  {0, 3},
                                 {3, 6}, {6, 9}, {9, 12}, {12, 15}};
    bool fresh =
        stamp > 0 ? (samples.empty() || stamp > last_stamp) : !previous;
    if (stamp == 0 && previous)
      for (auto &bone : bones)
        if (body[bone[0]].p != (*previous)[bone[0]].p ||
            body[bone[1]].p != (*previous)[bone[1]].p)
          fresh = true;
    std::array<double, 9> lengths{};
    bool valid = true;
    for (int i = 0; i < 9; ++i) {
      lengths[i] = (body[bones[i][0]].p - body[bones[i][1]].p).norm();
      valid &= std::isfinite(lengths[i]) && lengths[i] > 1e-4;
    }
    if (fresh && valid) {
      samples.emplace_back(now, lengths);
      last_stamp = stamp;
      previous = body;
    }
    if (now - started < .5)
      return false;
    pending = false;
    message = "Body height estimation failed: insufficient fresh data";
    bool enough = samples.size() >= 8 && !samples.empty() &&
                  samples.back().first - samples.front().first >= .4;
    for (size_t i = 1; i < samples.size(); ++i)
      enough &= samples[i].first - samples[i - 1].first <= .15;
    if (enough) {
      double spread = 0;
      std::vector<double> sizes;
      for (int i = 0; i < 9; ++i) {
        std::vector<double> v;
        for (auto &s : samples)
          v.push_back(s.second[i]);
        spread = std::max(spread, (quantile(v, .95) - quantile(v, .05)) /
                                      quantile(v, .5));
      }
      for (auto &s : samples) {
        auto &v = s.second;
        sizes.push_back((v[0] + v[1] + v[2] + v[3]) / 2 + v[4] + v[5] + v[6] +
                        v[7] + v[8]);
      }
      double h = 1.8 * quantile(sizes, .5) / 1.371526624407776;
      if (spread <= .01 && h >= 1 && h <= 2.4) {
        height = h;
        ++revision;
        std::ostringstream formatted;
        formatted << std::fixed << std::setprecision(3) << h;
        message = "Estimated body height locked: " + formatted.str() + " m";
      } else
        message =
            "Body height estimation failed: unstable or implausible skeleton";
    }
    std::cout << "[height] " << message << '\n';
    if (height == 0) {
      restart();
      return false;
    }
    return true;
  }
  Json state() const {
    return {{"mode", automatic ? "auto" : "manual"},
            {"height_m", height > 0 ? Json(height) : Json(nullptr)},
            {"pending", pending},
            {"revision", revision},
            {"message", message}};
  }
};
// All buttons in the press session must be released; modifiers stay held.
struct Buttons {
  bool armed = false, blocked = false;
  unsigned held = 0;
  void reset() {
    armed = false;
    blocked = false;
    held = 0;
  }
  unsigned update(unsigned pressed, bool block = false) {
    if (!armed) {
      armed = pressed == 0;
      return 0;
    }
    if (pressed) {
      held |= pressed;
      blocked |= block;
      return 0;
    }
    auto result = blocked ? 0 : held;
    held = 0;
    blocked = false;
    return result;
  }
};
struct Alignment {
  bool reanchor = true, paused = false, has_body = false;
  bool ground_excludes_hands = false;
  double blend_started = -1;
  bool blending = false;
  Vec source_origin = Vec::Zero(), target_origin = Vec::Zero(),
      tracked = Vec::Zero();
  Quat source_yaw = Quat::Identity(), target_yaw = Quat::Identity(),
       tracked_yaw = Quat::Identity();
  Body body{}, resume_from{};
  Vec last_raw_pelvis = Vec::Zero();
  Quat last_raw_yaw = Quat::Identity();
  double last_raw_at = -1;
  Ground ground;
  Height height;
  bool reset_requested = false, height_restart = false;
  void reset_request() {
    reset_requested = true;
    height_restart = height.automatic;
  }
  void pause() {
    if (!paused && has_body) {
      paused = true;
      blending = false;
      last_raw_at = -1;
      std::cout << "[human] paused\n";
    }
  }
  void resume() {
    if (paused) {
      paused = false;
      resume_from = body;
      blending = true;
      blend_started = -1;
      reanchor = true;
      last_raw_at = -1;
      std::cout << "[human] resumed\n";
    }
  }
  struct Reconnect {
    bool direct;
    double max_distance_m, max_angle_deg;
  };
  // Mirrors the float32 boundaries of the existing alignment path.
  Body align(const Body &raw, uint64_t stamp, double now,
             std::optional<Reconnect> reconnect = std::nullopt) {
    if (paused) {
      ground.clear();
      return body;
    }
    if (reconnect && has_body) {
      reanchor = true;
      last_raw_at = -1;
      ground.clear();
    }
    const auto raw_yaw = yaw(raw[0].q);
    if (last_raw_at >= 0 && now >= last_raw_at && now - last_raw_at <= .25) {
      const auto delta = raw[0].p - last_raw_pelvis;
      const auto rotation = std::abs(raw_yaw.dot(last_raw_yaw));
      if (delta.head<2>().norm() > .8 || std::abs(delta.z()) > .35 ||
          rotation < std::cos(1.5 / 2)) {
        // XR tracking can relocalize without changing its stream ID. Carry the
        // displayed pelvis forward, recalibrate the floor, and restart IK from
        // the new target instead of warm-starting across a coordinate jump.
        reanchor = true;
        ground.restart();
        reset_requested = true;
        blending = false;
        std::cout << "[human] XR tracking relocalized; reanchoring and resetting IK\n";
      }
    }
    last_raw_pelvis = raw[0].p;
    last_raw_yaw = raw_yaw;
    last_raw_at = now;
    if (reanchor) {
      source_origin = xy(raw[0].p);
      source_yaw = raw_yaw;
      target_origin = tracked;
      target_yaw = tracked_yaw;
      reanchor = false;
    }
    double minimum = 1e30;
    for (size_t i = 0; i < raw.size(); ++i) {
      // Canonical body slots 20..23 are wrists and hands. Allowing them
      // below the floor must not redefine the input floor for the whole body.
      if (ground_excludes_hands && i >= 20) continue;
      minimum = std::min(minimum, double(float(raw[i].p.z())));
    }
    ground.update(minimum, stamp, now);
    auto src = source_yaw.cast<float>(), dst = target_yaw.cast<float>();
    auto relative = (dst * src.conjugate());
    Body out;
    for (int i = 0; i < 24; ++i) {
      Eigen::Vector3f p = raw[i].p.cast<float>() - source_origin.cast<float>();
      // quat_rotate_numpy uses this expanded formula, including float32
      // rounding.
      auto rotate = [](const Eigen::Quaternionf &q, const Eigen::Vector3f &v) {
        Eigen::Vector3f u = q.vec();
        return Eigen::Vector3f(v * (2 * q.w() * q.w() - 1) +
                               2 * q.w() * u.cross(v) + 2 * u * u.dot(v));
      };
      p = rotate(src.conjugate(), p);
      p = rotate(dst, p) + target_origin.cast<float>();
      p.z() += float(ground.offset);
      out[i].p = p.cast<double>();
      out[i].q = (relative * raw[i].q.cast<float>()).cast<double>();
    }
    // Evaluate discontinuities after removing travel and heading changes.
    // A new tracking origin alone does not require a whole-body transition.
    if (reconnect && has_body) {
      blending = !reconnect->direct;
      for (size_t i = 0; !blending && i < out.size(); ++i) {
        blending = (out[i].p - body[i].p).norm() > reconnect->max_distance_m ||
                   out[i].q.angularDistance(body[i].q) > reconnect->max_angle_deg * M_PI / 180;
      }
      if (blending) {
        resume_from = body;
        blend_started = -1;
      }
    }
    if (blending) {
      if (blend_started < 0)
        blend_started = now;
      double u = std::clamp((now - blend_started) / .5, 0., 1.);
      if (u >= 1)
        blending = false;
      else {
        double a = u * u * u * (10 + u * (-15 + 6 * u));
        for (int i = 0; i < 24; ++i) {
          out[i].p = resume_from[i].p + a * (out[i].p - resume_from[i].p);
          out[i].q =
              resume_from[i].q.normalized().slerp(a, out[i].q.normalized());
        }
      }
    }
    body = out;
    has_body = true;
    tracked = xy(body[0].p);
    tracked_yaw = yaw(body[0].q);
    return body;
  }
};
} // namespace retarget
