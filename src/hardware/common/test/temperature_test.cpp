#include "robot_hardware/temperature_status.hpp"
#include <cassert>
#include <unistd.h>

using namespace robot_hardware::temperature;

struct LabSensor : Source {
  Sample sample{42, 10, {{"controller", {80}}, {"pack", {50, 79, 81.5}}}};
  Sample read(double) override { return sample; }
};

template <class F>
void rejects(F f) {
  try { f(); } catch (const std::exception&) { return; }
  assert(false);
}

int main() {
  rejects([] { Monitor invalid(70, 80, 1); });
  rejects([] { Monitor invalid(80, 70, NAN); });
  LabSensor source;
  Monitor monitor(80, 75, 1);
  auto poll = [&] { return monitor.poll(source, 10.5); };
  auto first = poll();
  assert(first.alarm_count == 1 && first.hottest_alarm == 1 && first.changed[1]);
  assert(!first.active[0] && first.active[1]);
  rejects([&] { monitor.poll(source, 11.01); });
  rejects([&] { monitor.poll(source, 9); });

  auto& parts = source.sample.components;
  std::swap(parts[0], parts[1]);
  parts[0].celsius = {30, 30, 30};
  parts[1].celsius = {NAN};
  rejects(poll);
  parts[1] = {"pack", {50, 50, 50}};
  rejects(poll);
  parts.pop_back();
  rejects(poll);
  parts.push_back({"controller", {}});
  rejects(poll);
  parts[1].celsius = {81};
  parts[0].celsius = {75, 30, 30};
  auto both = poll();
  assert(both.alarm_count == 2 && both.hottest_alarm == 1);
  assert(!both.changed[0] && both.changed[1]);
  parts[0].celsius[0] = parts[1].celsius[0] = 74.9;
  assert(!poll().hottest_alarm);

  char dir[] = "/tmp/robot-temperature-XXXXXX";
  assert(mkdtemp(dir));
  StatusFile status(dir, "lab");
  status.publish(first);
  status.publish(both);
  auto path = std::filesystem::path(dir) / "sim2real-temperature.json";
  auto json = nlohmann::json::parse(std::ifstream(path));
  assert(json.at("schema_version") == 1 && json.at("robot") == "lab");
  assert(json.at("sequence") == 42 && json.at("valid_until_monotonic_s") == 11);
  assert(json["components"][0]["id"] == "pack" && json["components"][0]["alarm"] == true);
  assert(json["components"][0]["celsius"].size() == 3);
  status.clear();
  assert(!std::filesystem::exists(path));
  std::filesystem::remove(dir);
}
