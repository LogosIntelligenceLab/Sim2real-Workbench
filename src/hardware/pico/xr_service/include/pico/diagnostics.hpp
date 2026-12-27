#pragma once
#include <algorithm>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace pico {
// Owned by the publishing worker. SDK timestamps are compared only with other
// SDK timestamps; they are never treated as synchronized with the host clock.
class ReceiveDiagnostics {
 public:
  static constexpr uint64_t report_period_ns = 5000000000ULL;
  static constexpr double spike_ms = 50.;
  struct Timing {
    bool new_stream = false, sdk_reset = false;
    double rx_gap_ms = 0, sdk_gap_ms = 0, queue_ms = 0, work_ms = 0;
    bool spike() const {
      return rx_gap_ms > spike_ms || sdk_gap_ms > spike_ms ||
             queue_ms > spike_ms || work_ms > spike_ms;
    }
  };
  struct Samples {
    std::vector<double> values;
    void add(double value) { values.push_back(value); }
    std::string text() {
      if (values.empty()) return "n=0";
      std::sort(values.begin(), values.end());
      double sum = 0;
      for (double v : values) sum += v;
      std::ostringstream out;
      out << std::fixed << std::setprecision(2)
          << "n=" << values.size() << ",avg=" << sum/values.size()
          << ",p99=" << values[size_t((values.size()-1)*.99)] << ",max=" << values.back();
      return out.str();
    }
  };

  Timing received(const std::string& stream, const std::string& device,
                  uint64_t received_ns, uint64_t started_ns, uint64_t dropped) {
    if (!window_start_) window_start_ = started_ns;
    Timing timing;
    timing.new_stream = !have_rx_ || stream != stream_ || device != device_;
    if (timing.new_stream) {
      stream_ = stream; device_ = device;
      have_sdk_ = false;
      ++streams_;
    } else if (received_ns >= last_rx_) {
      timing.rx_gap_ms = (received_ns-last_rx_)/1e6;
      rx_.add(timing.rx_gap_ms);
      if (timing.rx_gap_ms > spike_ms) ++rx_spikes_;
    }
    have_rx_ = true;
    last_rx_ = received_ns;
    timing.queue_ms = started_ns >= received_ns ? (started_ns-received_ns)/1e6 : 0;
    queue_.add(timing.queue_ms);
    if (timing.queue_ms > spike_ms) ++queue_spikes_;
    ++packets_;
    dropped_ = dropped;
    return timing;
  }

  void completed(Timing& timing, uint64_t sdk_ns, bool body,
                 uint64_t started_ns, uint64_t finished_ns, bool valid = true) {
    if (valid) {
      ++decoded_;
      if (body) ++bodies_;
      if (sdk_ns) {
        if (have_sdk_) {
          if (sdk_ns < last_sdk_) { timing.sdk_reset = true; ++sdk_resets_; }
          else if (sdk_ns == last_sdk_) ++sdk_repeats_;
          else {
            timing.sdk_gap_ms = (sdk_ns-last_sdk_)/1e6;
            sdk_.add(timing.sdk_gap_ms);
            if (timing.sdk_gap_ms > spike_ms) ++sdk_spikes_;
          }
        }
        last_sdk_ = sdk_ns; have_sdk_ = true;
      } else ++sdk_missing_;
    } else ++invalid_;
    timing.work_ms = finished_ns >= started_ns ? (finished_ns-started_ns)/1e6 : 0;
    work_.add(timing.work_ms);
    if (timing.work_ms > spike_ms) ++work_spikes_;
  }

  bool report_due(uint64_t now) const {
    return window_start_ && now >= window_start_ && now-window_start_ >= report_period_ns;
  }
  double idle_ms(uint64_t now) const {
    return have_rx_ && now >= last_rx_ ? (now-last_rx_)/1e6 : 0;
  }
  std::string report(uint64_t now) {
    const double seconds = now > window_start_ ? (now-window_start_)/1e9 : 0;
    std::ostringstream out;
    out << std::fixed << std::setprecision(2)
        << "PICO timing: window_s=" << seconds << " packets=" << packets_
        << " packet_hz=" << (seconds ? packets_/seconds : 0)
        << " body_hz=" << (seconds ? bodies_/seconds : 0)
        << " decoded=" << decoded_ << " invalid=" << invalid_
        << " rx_gap_ms={" << rx_.text() << "} sdk_gap_ms={" << sdk_.text()
        << "} queue_wait_ms={" << queue_.text() << "} decode_publish_ms={" << work_.text()
        << "} spikes_rx_sdk_queue_work=" << rx_spikes_ << '/' << sdk_spikes_ << '/'
        << queue_spikes_ << '/' << work_spikes_
        << " sdk_repeat=" << sdk_repeats_ << " sdk_missing=" << sdk_missing_
        << " sdk_reset=" << sdk_resets_ << " streams=" << streams_
        << " dropped_total=" << dropped_ << " idle_ms=" << idle_ms(now);
    rx_.values.clear(); sdk_.values.clear(); queue_.values.clear(); work_.values.clear();
    packets_=bodies_=decoded_=invalid_=streams_=0;
    rx_spikes_=sdk_spikes_=queue_spikes_=work_spikes_=0;
    sdk_repeats_=sdk_missing_=sdk_resets_=0;
    window_start_=now;
    return out.str();
  }

 private:
  std::string stream_, device_;
  bool have_rx_=false, have_sdk_=false;
  uint64_t window_start_=0, last_rx_=0, last_sdk_=0, dropped_=0;
  uint64_t packets_=0, bodies_=0, decoded_=0, invalid_=0, streams_=0;
  uint64_t rx_spikes_=0, sdk_spikes_=0, queue_spikes_=0, work_spikes_=0;
  uint64_t sdk_repeats_=0, sdk_missing_=0, sdk_resets_=0;
  Samples rx_, sdk_, queue_, work_;
};
}
