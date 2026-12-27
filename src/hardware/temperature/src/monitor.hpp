#pragma once
#include "reader.hpp"
#include <common/voice.hpp>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace temperature {
class Logger {
  fs::path path_;
 public:
  explicit Logger(const fs::path& dir) : path_(dir / "temperature.log") {}
  void operator()(const std::string& text) const {
    auto now = std::time(nullptr);
    std::tm tm{};
    localtime_r(&now, &tm);
    std::ostringstream line;
    line << std::put_time(&tm, "%Y-%m-%d %H:%M:%S") << " " << text << "\n";
    std::cout << line.str() << std::flush;
    try {
      fs::create_directories(path_.parent_path());
      if (fs::exists(path_) && fs::file_size(path_) >= 10 * 1024 * 1024) {
        for (int i = 4; i >= 0; --i) {
          const auto from = path_.string() + (i ? "." + std::to_string(i) : "");
          if (fs::exists(from)) fs::rename(from, path_.string() + "." + std::to_string(i + 1));
        }
      }
      std::ofstream(path_, std::ios::app) << line.str();
    } catch (const fs::filesystem_error& e) {
      std::cerr << e.what() << '\n';
    }
  }
};

class Monitor {
  const Config& cfg_;
  const SourceConfig& source_;
  Reader reader_;
  api::Monitor monitor_;
  const Logger& log_;
  robot::common::Voice& voice_;
  Json state_ = {{"state","starting"}};
  const double started_ = now_s();
  double next_log_ = 0, next_voice_ = 0;
  bool received_ = false;
  std::string announcement_;

  void announce(const std::string& event, Json args, bool urgent = false) {
    if (!cfg_.alarms || !cfg_.voice || source_.limits.empty()) return;
    const double now = now_s();
    if (event == announcement_ && (event.empty() || (!urgent && now < next_voice_))) return;
    args["source"] = source_.id;
    const auto name = "temperature." + (event.empty() ? "clear" : event);
    if (!voice_.notify(name, args)) {
      if (now >= next_voice_) log_(source_.id + " voice unavailable, will retry");
      next_voice_ = now + std::min(1., cfg_.repeat);
      if (!event.empty()) announcement_ = event;
      return;
    }
    announcement_ = event;
    next_voice_ = now + cfg_.repeat;
    log_(source_.id + " queued " + name);
  }

  void accept(Json frame) {
    const auto reading = monitor_.evaluate(decode(frame), now_s());
    const bool resumed = state_.at("state") != "online";
    bool urgent = resumed;
    if (resumed) log_(source_.id + " receiving temperature data");
    received_ = true;
    frame["valid_until_monotonic_s"] = reading.valid_until_s;
    for (size_t i = 0; i < reading.sample.components.size(); ++i) {
      auto& component = frame["components"][i];
      component["alarm"] = bool(reading.active[i]);
      if (!reading.changed[i]) continue;
      urgent |= reading.active[i];
      log_(source_.id + (reading.active[i] ? " alarm_enter " : " alarm_clear ") + component.dump());
    }
    if (reading.hottest_alarm) {
      const auto& part = reading.sample.components.at(*reading.hottest_alarm);
      auto label = [&](const std::string& language, const std::string& prefix) {
        const auto it = part.labels.find(language);
        return prefix + " " + (it == part.labels.end() ? part.id : it->second);
      };
      announce(reading.alarm_count > 1 ? "multiple" : "high",
               {{"joint", {{"zh-CN", label("zh-CN",source_.zh)}, {"en", label("en",source_.en)}}},
                {"degrees", static_cast<int>(part.peak())}}, urgent);
    } else announce("", Json::object());
    state_ = std::move(frame);
    if (cfg_.logging && now_s() >= next_log_) {
      Json values = Json::object(), diagnostics = Json::object();
      for (const auto& part : reading.sample.components) {
        values[part.id] = part.celsius;
        if (!part.diagnostics.empty()) diagnostics[part.id] = part.diagnostics;
      }
      log_(source_.id + " sample " + Json{{"sequence",reading.sample.sequence},
           {"temperatures",values},{"diagnostics",diagnostics},{"alarm_count",reading.alarm_count}}.dump());
      next_log_ = now_s() + 1 / cfg_.log_hz;
    }
  }
 public:
  Monitor(const Config& cfg, const SourceConfig& source, const Logger& log, robot::common::Voice& voice)
      : cfg_(cfg), source_(source), reader_(cfg, source),
        monitor_(cfg.alarms ? source.limits : api::Monitor::Groups{}, source.timeout), log_(log), voice_(voice) {}

  Json update(int lock_fd) {
    const auto previous = state_.at("state");
    try {
      auto next = reader_.latest(lock_fd);
      if (next && next->at("state") == "online") accept(std::move(*next));
      else if (next) state_ = std::move(*next);
      if (state_.at("state") == "online" && now_s() > state_.at("valid_until_monotonic_s").get<double>())
        throw std::runtime_error("temperature data expired");
    } catch (const std::exception& e) {
      state_ = {{"state","unavailable"}, {"error",e.what()}};
    }
    if (state_.at("state") != "online") {
      if (state_.at("state") != previous) log_(source_.id + " " + state_.dump());
      if (received_ || (source_.required && now_s() - started_ >= cfg_.startup))
        announce(received_ ? "source_interrupted" : "source_unavailable",
                 {{"device", {{"zh-CN",source_.zh},{"en",source_.en}}}});
    }
    Json result = state_;
    result["driver"] = source_.driver;
    result["required"] = source_.required;
    result["alarms_enabled"] = cfg_.alarms && !source_.limits.empty();
    result["label"] = {{"zh-CN",source_.zh},{"en",source_.en}};
    return result;
  }
};
}  // namespace temperature
