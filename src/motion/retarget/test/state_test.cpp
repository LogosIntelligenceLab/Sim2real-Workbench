#include "retarget/state.hpp"
#include <stdexcept>
#define CHECK(x)                                                               \
  do {                                                                         \
    if (!(x))                                                                  \
      throw std::runtime_error(#x);                                            \
  } while (0)
using namespace retarget;
int main() {
  for (bool automatic : {false, true}) {
    Alignment aligned;
    aligned.ground.fixed_after_bootstrap = !automatic;
    Body raw{};
    for (auto &part : raw) part.p = Vec(0, 0, 1.);
    for (int foot : {7, 8, 10, 11}) raw[foot].p.z() = -.1;
    for (int i = 0; i < 30; ++i) aligned.align(raw, i + 1, i / 30.);
    CHECK(aligned.ground.count == 30);
    CHECK(aligned.ground.completions == 1 && aligned.ground.announcements == 1);
    CHECK(std::abs(aligned.ground.offset - .11) < 1e-7);
    // Stable vertical motion must retain its height when drift correction is disabled.
    for (auto &part : raw) part.p.z() += .1;
    for (int i = 30; i < 150; ++i) aligned.align(raw, i + 1, i / 30.);
    CHECK(std::abs(aligned.ground.offset - (automatic ? .01 : .11)) < 1e-7);
    CHECK(std::abs(aligned.body[0].p.z() - (automatic ? 1.11 : 1.21)) < 1e-6);
    // Pause/resume and clearing drift samples must not unlock a fixed offset.
    aligned.pause();
    aligned.resume();
    for (int i = 150; i < 210; ++i) aligned.align(raw, i + 1, i / 30.);
    CHECK(std::abs(aligned.ground.offset - (automatic ? .01 : .11)) < 1e-7);
    // An explicit recalibration still collects the original bootstrap window.
    aligned.ground.restart(true);
    for (int i = 210; i < 240; ++i) aligned.align(raw, i + 1, i / 30.);
    CHECK(std::abs(aligned.ground.offset - .01) < 1e-7);
    CHECK(aligned.ground.completions == 2 && aligned.ground.announcements == 2);
    for (auto &part : raw) part.p.z() -= .08;
    for (int i = 240; i < 360; ++i) aligned.align(raw, i + 1, i / 30.);
    CHECK(std::abs(aligned.ground.offset - (automatic ? .09 : .01)) < 1e-7);
  }
  for (bool exclude : {false, true}) {
    for (int hand : {20, 21, 22, 23}) {
      Alignment aligned;
      aligned.ground_excludes_hands = exclude;
      Body raw{};
      for (auto &part : raw) part.p = Vec(0, 0, 1.);
      for (int foot : {7, 8, 10, 11}) raw[foot].p.z() = 0.;
      for (int i = 0; i < 60; ++i) aligned.align(raw, i + 1, i / 30.);
      const double pelvis = aligned.body[0].p.z();
      raw[hand].p.z() = -.08;
      for (int i = 60; i < 180; ++i) aligned.align(raw, i + 1, i / 30.);
      CHECK(std::abs(aligned.ground.offset - (exclude ? .01 : .09)) < 1e-7);
      CHECK(std::abs(aligned.body[0].p.z() - pelvis - (exclude ? 0. : .08)) < 1e-6);
      // Startup/manual recalibration must use the same hand exclusion.
      aligned.ground.restart();
      for (int i = 180; i < 240; ++i) aligned.align(raw, i + 1, i / 30.);
      CHECK(std::abs(aligned.ground.offset - (exclude ? .01 : .09)) < 1e-7);
      // Genuine input-floor drift must still be corrected.
      for (int foot : {7, 8, 10, 11}) raw[foot].p.z() = -.12;
      for (int i = 240; i < 360; ++i) aligned.align(raw, i + 1, i / 30.);
      CHECK(std::abs(aligned.ground.offset - .13) < 1e-7);
      aligned.ground.strategy = "per_frame";
      raw[hand].p.z() = -.2;
      aligned.align(raw, 361, 12.);
      CHECK(std::abs(aligned.ground.offset - (exclude ? .13 : .21)) < 1e-7);
    }
  }
  {
    Ground g;
    std::ostringstream logs;
    auto *output = std::cout.rdbuf(logs.rdbuf());
    for (int i = 0; i < 630; ++i) {
      double z = i < 30 ? -1.8 : -1.8 - .00005 * (i - 30);
      g.update(z, i + 1, i / 90.);
    }
    std::cout.rdbuf(output);
    auto message = logs.str();
    CHECK(message.find("initial calibration complete") != std::string::npos);
    CHECK(message.find("raw minimum=-1.8 m, target=0.01 m") != std::string::npos);
    auto first = message.find("automatic drift adjustment");
    CHECK(first != std::string::npos);
    CHECK(message.find("automatic drift adjustment", first + 1) == std::string::npos);
    CHECK(message.find("net +") != std::string::npos);
    CHECK(g.offset > 1.81);
  }
  for (double hz : {20., 30., 60.}) {
    Ground g;
    g.count = g.required;
    for (int i = 0; i < int(hz * 4); ++i)
      g.update(-.01, i + 1, i / hz);
    CHECK(g.offset == 0);
    g.clear();
    for (int i = 0; i < int(hz * 4); ++i)
      g.update(-.010001, i + 1, i / hz);
    CHECK(std::abs(g.offset - .020001) < 1e-10);
    g.offset = 0;
    g.clear();
    for (int i = 0; i < int(hz * 4); ++i)
      g.update(.03, i + 1, i / hz);
    CHECK(g.offset == 0);
    g.clear();
    for (int i = 0; i < int(hz * 4); ++i)
      g.update(.030001, i + 1, i / hz);
    CHECK(std::abs(g.offset + .020001) < 1e-10);
    g.offset = 0;
    g.clear();
    for (int i = 0; i < int(hz * 6); ++i)
      g.update(.08, i + 1, i / hz);
    CHECK(std::abs(g.offset + .07) < 1e-10);
  }
  {
    Ground calibration;
    calibration.required = 1;
    calibration.update(-1., 1, 0.);
    CHECK(calibration.completions == 1 && calibration.announcements == 1);
    // Tracking recovery still recalibrates, but does not repeat startup speech.
    for (int i = 0; i < 5; ++i) {
      calibration.restart();
      calibration.update(-1., i + 2, (i + 1) / 30.);
    }
    CHECK(calibration.completions == 6 && calibration.announcements == 1);
    calibration.restart(true);
    calibration.restart(); // Automatic recovery cannot swallow a manual request.
    calibration.update(-1., 10, 1.);
    CHECK(calibration.completions == 7 && calibration.announcements == 2);
  }
  Ground g;
  g.count = g.required;
  for (int i = 0; i < 30; ++i)
    g.update(.08, i + 1, i / 30.);
  CHECK(g.offset == 0);
  g.update(.08, 31, 1.);
  CHECK(std::abs(g.offset + .07) < 1e-10);
  g.offset = 0;
  g.clear();
  for (int i = 0; i < 100; ++i)
    g.update(-.1, 1, i / 30.);
  CHECK(g.offset == 0);
  CHECK(g.samples.size() == 1);
  g.clear();
  for (int i = 0; i < 31; ++i)
    g.update(-.1, i + 1, i / 30.);
  double offset = g.offset;
  g.update(-.1, 40, 2.);
  CHECK(g.offset == offset);
  CHECK(g.samples.size() == 1);
  g.clear();
  double before_unstable = g.offset;
  for (int i = 0; i < 80; ++i)
    g.update(i % 2 ? .05 : -.05, i + 1, i / 30.);
  CHECK(g.offset == before_unstable);
  Buttons buttons;
  CHECK(buttons.update(4) == 0);
  CHECK(buttons.update(0) == 0);
  CHECK(buttons.update(4) == 0);
  CHECK(buttons.update(0) == 4);
  buttons.update(4, true);
  CHECK(buttons.update(0) == 0);
  buttons.update(4);
  buttons.update(8);
  CHECK(buttons.update(0) == 12);
  Alignment a;
  a.height.automatic = false;
  a.ground.strategy = "none";
  Body b;
  for (int i = 0; i < 24; ++i)
    b[i].p = Vec(1, 2, .1 * i);
  a.align(b, 1, 0);
  CHECK(a.body[0].p.head<2>().norm() < 1e-6);
  a.pause();
  auto frozen = a.body;
  b[0].p.x() = 10;
  a.align(b, 2, 1);
  CHECK(a.body[0].p == frozen[0].p);
  a.resume();
  a.align(b, 3, 2);
  CHECK((a.body[0].p - frozen[0].p).norm() < 1e-6);
  a.align(b, 4, 2.5);
  CHECK(!a.blending);
  // A tracking-origin change alone never delays the new segment.
  Alignment stream;
  stream.ground.strategy = "none";
  const Alignment::Reconnect reconnect{true, .25, 45};
  Body start;
  start[20].p = Vec(.4, .2, .8);
  const auto held = stream.align(start, 1, 0.);
  const Quat turn(Eigen::AngleAxisd(M_PI / 2, Vec::UnitZ()));
  for (auto &part : start) {
    part.p = turn * part.p + Vec(1., 2., 0.);
    part.q = turn * part.q;
  }
  auto attached = stream.align(start, 2, 1., reconnect);
  CHECK(!stream.blending && (attached[20].p - held[20].p).norm() < 1e-5);
  CHECK(attached[0].q.angularDistance(held[0].q) < 1e-5);
  start[20].p.y() += .02;
  attached = stream.align(start, 3, 1.02);
  CHECK(std::abs((attached[20].p - held[20].p).norm() - .02) < 1e-5);
  // A changed arm pose still triggers protection after XY and yaw alignment.
  start[20].p.y() += .4;
  auto protected_pose = stream.align(start, 4, 2., reconnect);
  CHECK(stream.blending && (protected_pose[20].p - attached[20].p).norm() < 1e-5);
  stream.align(start, 5, 2.5);
  CHECK(!stream.blending);
  start[20].q = turn * start[20].q;
  stream.align(start, 6, 3., reconnect);
  CHECK(stream.blending);
  Alignment relocalized;
  relocalized.height.automatic = false;
  relocalized.ground.required = 1;
  Body before;
  for (int i = 0; i < 24; ++i)
    before[i].p = Vec(-9., 3., -.22 + .1 * i);
  auto first = relocalized.align(before, 1, 0.);
  CHECK(!relocalized.reset_requested);
  Body after = before;
  for (auto &part : after)
    part.p += Vec(9., -3., -.45);
  auto recovered = relocalized.align(after, 2, 1. / 30.);
  CHECK(relocalized.reset_requested);
  CHECK(relocalized.ground.revision == 2);
  CHECK((recovered[0].p - first[0].p).norm() < 1e-5);
  std::cout << "state tests passed\n";
}
