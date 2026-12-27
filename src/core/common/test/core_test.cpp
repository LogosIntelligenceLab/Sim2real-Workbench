#include "common/config.hpp"
#include "common/joints.hpp"
#include "common/joint_packets.hpp"
#include "common/stream.hpp"
#include "common/hash.hpp"
#include "common/voice.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <variant>

#include <unistd.h>

namespace {

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void test_joint_layout() {
  using robot::common::JointValues;
  using robot::common::JointPackets;
  JointValues joints{1.f, 2.f};
  joints.resize(256);
  require(joints.valid() && joints[1] == 2.f && joints[255] == 0.f, "joint growth");
  joints[255] = 9.f;
  auto copy = joints;
  require(copy == joints && copy.data() != joints.data(), "joint ownership");
  copy.resize(2);
  copy.resize(256);
  require(copy[1] == 2.f && copy[255] == 0.f && joints[255] == 9.f, "joint shrink");
  copy.resize(65);
  copy.resize(128);
  require(copy[127] == 0.f, "joint expansion");
  bool rejected = false;
  try { joints.resize(0); } catch (const std::invalid_argument&) { rejected = true; }
  require(rejected && joints.size() == 256, "zero joint count");
  rejected = false;
  try { (void)static_cast<std::array<float, 29>>(joints); }
  catch (const std::invalid_argument&) { rejected = true; }
  require(rejected, "truncated fixed model joints");
  const JointPackets packets(256);
  require(packets.max_command() == 5140 && packets.max_state() == 3136, "joint packet size");
  rejected = false;
  try { (void)JointPackets(std::numeric_limits<std::size_t>::max()); }
  catch (const std::invalid_argument&) { rejected = true; }
  require(rejected, "overflowing joint packet size");
}

void test_stream_contract() {
  robot::common::StreamValidator validator(100);
  using robot::common::ErrorCode;
  robot::common::SampleIdentity first{"stream-a", 0, 500, true, 1000};
  require(validator.accept(first, 1050).ok(), "first sample rejected");
  require(validator.accept(first, 1050).code == ErrorCode::out_of_order,
          "duplicate sequence accepted");
  auto second = first;
  second.sequence = 1;
  second.source_timestamp_ns = 499;
  require(validator.accept(second, 1050).code == ErrorCode::out_of_order,
          "source clock regression accepted");
  second.source_timestamp_ns = 501;
  require(validator.accept(second, 1101).code == ErrorCode::stale,
          "stale sample accepted");
  require(validator.accept(second, 1050).ok(),
          "failed checks advanced the validator");
  auto restarted = first;
  restarted.stream_id = "stream-b";
  restarted.capture_monotonic_ns = 1100;
  require(validator.accept(restarted, 1100).ok(),
          "new stream did not reset sequence history");
  restarted.stream_id.clear();
  require(validator.accept(restarted, 1100).code == ErrorCode::invalid_argument,
          "missing stream ID accepted");
  validator.reset();
  require(validator.accept(first, 1050).ok(), "explicit reset failed");
}

void test_optional_voice() {
  robot::common::Voice voice("");
  require(!voice.notify("disabled"), "disabled voice must drop events");
  char directory[] = "/tmp/sim2real-voice-XXXXXX";
  require(mkdtemp(directory) != nullptr, "temporary voice directory");
  const auto path = std::string(directory) + "/test.sock";
  setenv("SIM2REAL_VOICE_SOCKET", path.c_str(), 1);
  robot::common::Voice client("fixture");
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
  for (int start = 0; start < 2; ++start) {
    require(!client.notify("record.ready"), "missing service must be optional");
    int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    require(fd >= 0 && bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0, "voice bind");
    require(client.notify("record.start", {{"count", 3}}), "client should follow restarted service");
    char bytes[2048];
    const auto size = recv(fd, bytes, sizeof(bytes), 0);
    require(size > 0, "missing event");
    auto event = nlohmann::json::parse(bytes, bytes + size);
    require(event.at("robot") == "fixture" && event.at("event") == "record.start" &&
            event.at("args").at("count") == 3 && event.at("mono_ms") > 0, "voice payload");
    require(!client.notify("record.start", {{"label", std::string(2048, 'x')}}), "oversized event");
    close(fd);
    unlink(path.c_str());
  }
  rmdir(directory);
}

void test_config_contract() {
  const auto path = std::filesystem::temp_directory_path() /
                    ("robot_common_test_" + std::to_string(getpid()) + ".yaml");
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup() { std::error_code error; std::filesystem::remove(path, error); }
  } cleanup{path};

  { std::ofstream output(path); output << "rate_hz: 50\n"; }
  auto loaded = robot::common::load_yaml_map(path);
  require(std::holds_alternative<YAML::Node>(loaded), "valid YAML rejected");
  require(std::get<YAML::Node>(loaded)["rate_hz"].as<int>() == 50,
          "config value changed");
  require(std::get<robot::common::Status>(robot::common::load_yaml_map(path, 2)).code ==
              robot::common::ErrorCode::invalid_argument,
          "oversized config accepted");
  { std::ofstream output(path); output << "- item\n"; }
  require(std::get<robot::common::Status>(robot::common::load_yaml_map(path)).code ==
              robot::common::ErrorCode::parse_error,
          "non-map config accepted");
  { std::ofstream output(path); output << "abc"; }
  require(robot::common::sha256(path) ==
              "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
          "SHA256 differs from the standard test vector");
  std::filesystem::remove(path);
  require(std::get<robot::common::Status>(robot::common::load_yaml_map(path)).code ==
              robot::common::ErrorCode::io_error,
          "missing config accepted");
}

}  // namespace

int main() {
  try {
    test_optional_voice();
    test_joint_layout();
    test_stream_contract();
    test_config_contract();
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
  return 0;
}
