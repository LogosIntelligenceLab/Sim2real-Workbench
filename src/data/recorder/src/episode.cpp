#include <robot_description/defaults.hpp>
#include "recorder/episode.hpp"
#include "recorder/profile.hpp"
#include "recorder/qos_profiles.hpp"

#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <common/hash.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_transport/qos.hpp>
#include <sys/file.h>
#include <sys/syscall.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <chrono>
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <iostream>
#include <fstream>
#include <regex>
#include <stdexcept>
#include <thread>
#include <mutex>
#include <unordered_map>
#include <unordered_set>

namespace recorder {
namespace {
int64_t now_ns() {
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

using SteadyClock = std::chrono::steady_clock;
double elapsed_ms(SteadyClock::time_point start, SteadyClock::time_point end) {
  return std::chrono::duration<double, std::milli>(end - start).count();
}

Json from_yaml(const YAML::Node& node) {
  if (node.IsMap()) {
    Json value = Json::object();
    for (const auto& item : node) value[item.first.as<std::string>()] = from_yaml(item.second);
    return value;
  }
  if (node.IsSequence()) {
    Json value = Json::array();
    for (const auto& item : node) value.push_back(from_yaml(item));
    return value;
  }
  if (node.IsNull()) return nullptr;
  const auto scalar = node.as<std::string>();
  if (scalar == "true") return true;
  if (scalar == "false") return false;
  if (std::regex_match(scalar, std::regex("-?[0-9]+"))) return std::stoll(scalar);
  if (std::regex_match(scalar, std::regex("-?[0-9]+\\.[0-9]+"))) return std::stod(scalar);
  return scalar;
}

void atomic_json(const fs::path& path, const Json& value) {
  const auto temp = fs::path(path.string() + ".tmp");
  {
    std::ofstream out(temp, std::ios::trunc);
    if (!out) throw std::runtime_error("cannot open " + temp.string());
    out << value.dump(2) << '\n';
    out.flush();
    if (!out) throw std::runtime_error("cannot write " + temp.string());
  }
  fs::rename(temp, path);
}

std::string yaml_qos(const Json& qos) {
  YAML::Emitter out;
  out << YAML::BeginMap;
  for (auto it = qos.begin(); it != qos.end(); ++it) {
    out << YAML::Key << it.key() << YAML::Value << YAML::BeginMap;
    for (auto spec = it.value().begin(); spec != it.value().end(); ++spec)
      out << YAML::Key << spec.key() << YAML::Value << (spec.value().is_number() ? std::to_string(spec.value().get<int>()) : spec.value().get<std::string>());
    out << YAML::EndMap;
  }
  out << YAML::EndMap;
  return out.c_str();
}

void rename_no_replace(const fs::path& source, const fs::path& target) {
#ifdef SYS_renameat2
  if (syscall(SYS_renameat2, AT_FDCWD, source.c_str(), AT_FDCWD, target.c_str(), 1) == 0) return;
  const int error = errno;
  if (error == EEXIST) throw std::runtime_error("refusing to overwrite episode: " + target.string());
  if (error != ENOSYS && error != EINVAL && error != EOPNOTSUPP)
    throw fs::filesystem_error("rename episode", source, target, std::error_code(error, std::generic_category()));
#endif
  // GPFS can reject RENAME_NOREPLACE. All callers hold the collection flock.
  // Reserve the name exclusively, including against empty directories and symlinks.
  if (::mkdir(target.c_str(), 0700) != 0) {
    const int failure = errno;
    if (failure == EEXIST) throw std::runtime_error("refusing to overwrite episode: " + target.string());
    throw fs::filesystem_error("reserve episode", target, std::error_code(failure, std::generic_category()));
  }
  std::error_code ec;
  fs::rename(source, target, ec);
  if (ec) {
    ::rmdir(target.c_str());  // Only an empty reservation can be removed.
    throw fs::filesystem_error("rename episode", source, target, ec);
  }
}

Json file_identity(const fs::path& path) {
  if (!fs::is_regular_file(path)) throw std::runtime_error("provenance input missing: " + path.string());
  return {{"path", fs::absolute(path).string()}, {"bytes", fs::file_size(path)},
          {"sha256", robot::common::sha256(path)}};
}

Json provenance(const RunInputs& inputs, const fs::path& run_path) {
  Json value = {{"created_unix_ns", now_ns()}, {"argv", inputs.argv},
                {"config", nullptr}, {"policy_configs", Json::array()},
                {"models", Json::array()}, {"launch_files", Json::array()},
                {"environment", Json::object()}};
  for (const auto* name : {"ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "CYCLONEDDS_URI", "ROS_LOCALHOST_ONLY"}) {
    const auto env = std::getenv(name);
    value["environment"][name] = env ? Json(env) : Json(nullptr);
  }
  fs::create_directories(run_path / "inputs");
  auto capture = [&](const fs::path& path, const std::string& label, size_t index) {
    auto identity = file_identity(path);
    if (label != "models") {
      const auto snapshot = run_path / "inputs" / (label + "_" + std::to_string(index) + path.extension().string());
      fs::copy_file(path, snapshot, fs::copy_options::none);
      identity["snapshot"] = snapshot.lexically_relative(run_path).string();
    }
    return identity;
  };
  if (!inputs.config.empty()) value["config"] = capture(inputs.config, "config", 0);
  for (size_t i = 0; i < inputs.policy_configs.size(); ++i)
    value["policy_configs"].push_back(capture(inputs.policy_configs[i], "policy_config", i));
  for (size_t i = 0; i < inputs.models.size(); ++i)
    value["models"].push_back(capture(inputs.models[i], "models", i));
  for (size_t i = 0; i < inputs.launch_files.size(); ++i)
    value["launch_files"].push_back(capture(inputs.launch_files[i], "launch_file", i));
  return value;
}
}

Profile Profile::load(const fs::path& path, bool body_only, const std::string& source, const std::string& target) {
  const auto yaml = load_profile_yaml(path, body_only, source, target);
  Profile profile;
  profile.document = from_yaml(yaml);
  const int domain = profile.document.value("ros_domain_id", -1);
  if (!profile.document.is_object() || profile.document.value("schema_version", 0) != 2 ||
      domain < 0 || domain > 232 || !yaml["topics"].IsMap() || !yaml["topics"].size())
    throw std::invalid_argument("invalid raw recording profile");
  for (const auto& item : yaml["topics"]) {
    const auto name = item.first.as<std::string>();
    const auto& spec = profile.document.at("topics").at(name);
    if (name.empty() || name.front() != '/' ||
        (name.size() >= 10 && name.substr(name.size()-10) == "/image_raw") ||
        !spec.is_object() || !spec.contains("type") || !spec.contains("required") || !spec.contains("retained") ||
        (spec.contains("recording_warning") && !spec.at("recording_warning").is_string()) ||
        (spec.contains("allow_multiple_publishers") && !spec.at("allow_multiple_publishers").is_boolean()) ||
        !spec.at("required").is_boolean() || !spec.at("retained").is_boolean() ||
        spec.at("type").get<std::string>().find("/msg/") == std::string::npos)
      throw std::invalid_argument("invalid topic: " + name);
    profile.topics.push_back(name);
  }
  return profile;
}

std::string Profile::input_source(const std::string& requested) const {
  const auto source = document.value("input_source", std::string("vr"));
  if (source.empty() || (!requested.empty() && requested != source))
    throw std::invalid_argument("Recording profile/input source mismatch");
  const auto& specs = document.at("topics");
  // The effective profile has already filtered all source-specific topics.
  // Reject a subscription list that differs from that profile.
  for (const auto& topic : topics)
    if (!specs.contains(topic))
      throw std::invalid_argument("Topic outside the selected recording profile: " + topic);
  const auto required_type = document.value("required_input_type", "");
  if (!required_type.empty() && std::none_of(topics.begin(), topics.end(), [&](const auto& name) {
        const auto& spec = specs.at(name);
        return spec.value("type", "") == required_type && spec.value("required", false);
      }))
    throw std::invalid_argument(source + " recording requires " + required_type);
  return source;
}

Json Profile::qos() const {
  Json value = Json::object();
  for (const auto& name : topics) {
    const bool retained = document.at("topics").at(name).at("retained").get<bool>();
    value[name] = {{"history", "keep_last"}, {"depth", 256},
                   {"reliability", retained ? "reliable" : "best_effort"},
                   {"durability", retained ? "transient_local" : "volatile"}};
  }
  return value;
}

StoredQos offered_qos_profiles(const std::vector<rclcpp::TopicEndpointInfo>& publishers,
                               const rclcpp::QoS& requested) {
  YAML::Node offers(YAML::NodeType::Sequence);
  for (const auto& endpoint : publishers)
    offers.push_back(YAML::convert<rosbag2_transport::Rosbag2QoS>::encode(
      rosbag2_transport::Rosbag2QoS(rclcpp::QoS(endpoint.qos_profile()))));
  const bool inferred = publishers.empty();
  if (inferred)
    offers.push_back(YAML::convert<rosbag2_transport::Rosbag2QoS>::encode(
      rosbag2_transport::Rosbag2QoS(requested)));
  return {YAML::Dump(offers), inferred};
}

struct RosbagWriter::State {
  std::shared_ptr<rclcpp::Context> context = std::make_shared<rclcpp::Context>();
  std::shared_ptr<rclcpp::Node> node;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::vector<std::shared_ptr<rclcpp::GenericSubscription>> subscriptions;
  Profile profile;
  std::unordered_set<std::string> topics_created;
  std::unordered_map<std::string, std::shared_ptr<rclcpp::SerializedMessage>> retained_messages;
  std::unique_ptr<rosbag2_cpp::Writer> bag;
  std::thread worker;
  mutable std::mutex mutex;
  std::exception_ptr error;
  bool running = false;

  // Call with mutex held. The same subscriptions survive across bag files.
  void write_locked(const std::string& topic, const std::string& type, const rclcpp::QoS& qos,
                    const std::shared_ptr<rclcpp::SerializedMessage>& message) {
    if (!bag) return;
    if (!topics_created.count(topic)) {
      const auto offers = offered_qos_profiles(node->get_publishers_info_by_topic(topic), qos);
      if (offers.inferred)
        RCLCPP_WARN(node->get_logger(),
                    "No graph publisher for %s; MCAP playback QoS inferred from subscription profile",
                    topic.c_str());
      bag->create_topic({topic, type, "cdr", offers.yaml});
      topics_created.insert(topic);
    }
    bag->write(message, topic, type, rclcpp::Time(now_ns()));
  }
};

RosbagWriter::RosbagWriter() = default;
RosbagWriter::~RosbagWriter() { shutdown(); }

void RosbagWriter::prepare(const Profile& profile) {
  if (state_) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->profile.document != profile.document)
      throw std::runtime_error("recorder profile changed after preparation");
    if (!state_->running || state_->error) throw std::runtime_error("recorder subscription worker failed");
    return;
  }
  const auto begin = SteadyClock::now();
  state_ = std::make_unique<State>();
  auto& state = *state_;
  auto* state_ptr = &state;
  try {
    // The recorder's primary ROS context already owns process-wide logging.
    state.context->init(0, nullptr, rclcpp::InitOptions().auto_initialize_logging(false));
    const auto context_ready = SteadyClock::now();
    rclcpp::NodeOptions options;
    options.context(state.context).start_parameter_services(false).start_parameter_event_publisher(false);
    state.node = std::make_shared<rclcpp::Node>("episode_recorder", options);
    const auto node_ready = SteadyClock::now();
    state.profile = profile;
    for (const auto& topic : profile.topics) {
      const auto& spec = profile.document.at("topics").at(topic);
      const auto type = spec.at("type").get<std::string>();
      const bool required = spec.at("required").get<bool>();
      const bool retained = spec.at("retained").get<bool>();
      auto qos = rclcpp::QoS(rclcpp::KeepLast(256));
      qos.reliability(retained ? RMW_QOS_POLICY_RELIABILITY_RELIABLE : RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
      qos.durability(retained ? RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL : RMW_QOS_POLICY_DURABILITY_VOLATILE);
      try {
        state.subscriptions.push_back(state.node->create_generic_subscription(
        topic, type, qos, [state_ptr, topic, type, qos, retained](std::shared_ptr<rclcpp::SerializedMessage> message) {
          try {
            std::lock_guard<std::mutex> lock(state_ptr->mutex);
            if (retained)
              state_ptr->retained_messages[topic] =
                std::make_shared<rclcpp::SerializedMessage>(*message);
            state_ptr->write_locked(topic, type, qos, message);
          } catch (...) {
            {
              std::lock_guard<std::mutex> lock(state_ptr->mutex);
              state_ptr->error = std::current_exception();
              state_ptr->running = false;
            }
            state_ptr->executor->cancel();
          }
        }));
      } catch (const std::exception& e) {
        if (required) throw;
        try {
          ament_index_cpp::get_package_prefix(type.substr(0, type.find('/')));
        } catch (const ament_index_cpp::PackageNotFoundError&) {
          RCLCPP_WARN(state.node->get_logger(), "Skipping optional topic %s (%s): %s",
                      topic.c_str(), type.c_str(), e.what());
          continue;
        }
        throw;
      }
    }
    const auto subscriptions_ready = SteadyClock::now();
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = state.context;
    state.executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    state.executor->add_node(state.node);
    state.running = true;
    state.worker = std::thread([state_ptr] {
      try { state_ptr->executor->spin(); }
      catch (...) { std::lock_guard<std::mutex> lock(state_ptr->mutex); state_ptr->error = std::current_exception(); }
      std::lock_guard<std::mutex> lock(state_ptr->mutex);
      state_ptr->running = false;
    });
    const auto ready = SteadyClock::now();
    std::cerr << "RECORDER_PREPARE_TIMING " << Json({
      {"context_ms", elapsed_ms(begin, context_ready)},
      {"node_ms", elapsed_ms(context_ready, node_ready)},
      {"subscriptions_ms", elapsed_ms(node_ready, subscriptions_ready)},
      {"executor_ms", elapsed_ms(subscriptions_ready, ready)},
      {"total_ms", elapsed_ms(begin, ready)}}).dump() << '\n';
  } catch (...) {
    shutdown();
    throw;
  }
}

void RosbagWriter::start(const fs::path& output, const Profile& profile) {
  prepare(profile);
  const auto begin = SteadyClock::now();
  if (fs::exists(output) || fs::is_symlink(output))
    throw std::runtime_error("refusing to overwrite rosbag: " + output.string());
  output_ = output;
  fs::create_directories(output.parent_path());
  const auto qos_path = output.parent_path() / "state-qos.yaml";
  { std::ofstream stream(qos_path); stream << yaml_qos(profile.qos()) << '\n'; }
  const auto qos_ready = SteadyClock::now();
  auto& state = *state_;
  std::lock_guard<std::mutex> lock(state.mutex);
  if (!state.running || state.error || state.bag)
    throw std::runtime_error("recorder is not ready for a new bag");
  auto bag = std::make_unique<rosbag2_cpp::Writer>();
  rosbag2_storage::StorageOptions storage;
  storage.uri = output.string();
  storage.storage_id = "mcap";
  bag->open(storage);
  state.bag = std::move(bag);
  state.topics_created.clear();
  const auto bag_ready = SteadyClock::now();
  // Durable publishers may send only once. Seed every episode with the last value.
  for (const auto& topic : profile.topics) {
    const auto& spec = profile.document.at("topics").at(topic);
    if (!spec.at("retained").get<bool>()) continue;
    const auto cached = state.retained_messages.find(topic);
    if (cached == state.retained_messages.end()) continue;
    if (state.node->get_publishers_info_by_topic(topic).empty()) continue;
    auto qos = rclcpp::QoS(rclcpp::KeepLast(256)).reliable().transient_local();
    state.write_locked(topic, spec.at("type").get<std::string>(), qos,
                       std::make_shared<rclcpp::SerializedMessage>(*cached->second));
  }
  const auto ready = SteadyClock::now();
  std::cerr << "RECORDER_WRITER_TIMING " << Json({
    {"qos_ms", elapsed_ms(begin, qos_ready)},
    {"bag_open_ms", elapsed_ms(qos_ready, bag_ready)},
    {"retained_ms", elapsed_ms(bag_ready, ready)},
    {"total_ms", elapsed_ms(begin, ready)}}).dump() << '\n';
}

bool RosbagWriter::alive() const {
  if (!state_) return false;
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->running && !state_->error && bool(state_->bag);
}

void RosbagWriter::stop() {
  if (!state_) return;
  std::unique_ptr<rosbag2_cpp::Writer> bag;
  std::exception_ptr error;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    bag = std::move(state_->bag);
    state_->topics_created.clear();
    error = state_->error;
  }
  if (!bag) return;
  try { bag->close(); } catch (...) { if (!error) error = std::current_exception(); }
  if (error) std::rethrow_exception(error);
  if (!fs::is_regular_file(output_ / "metadata.yaml"))
    throw std::runtime_error("rosbag writer did not produce metadata.yaml");
}

void RosbagWriter::shutdown() noexcept {
  try { stop(); } catch (...) {}
  auto state = std::move(state_);
  if (!state) return;
  // cancel() before spin() is lost. Closing this writer's private context
  // wakes a blocked executor and keeps a late worker from entering its loop.
  try {
    state->context->shutdown("recorder stopped");
  } catch (...) {
    try { if (state->executor) state->executor->cancel(); } catch (...) {}
  }
  if (state->worker.joinable()) state->worker.join();
}

EpisodeCollection::EpisodeCollection(fs::path root, Profile profile, int target, bool resume,
                                     std::unique_ptr<BagWriter> writer, RunInputs inputs)
    : root_(fs::absolute(std::move(root))), inputs_(std::move(inputs)), profile_(std::move(profile)),
      writer_(std::move(writer)), target_(target) {
  if (resume && !inputs_.instruction.empty()) throw std::invalid_argument("Resume uses the recorded instruction");
  if (target <= 0) throw std::invalid_argument("positive target required");
  if (!writer_) writer_ = std::make_unique<RosbagWriter>();
  if (!resume && (fs::exists(root_) || fs::is_symlink(root_))) throw std::runtime_error("collection exists");
  if (resume && (fs::is_symlink(root_) || !fs::is_directory(root_))) throw std::runtime_error("invalid collection root");
  if (!resume) fs::create_directories(root_);
  lock_fd_ = open(root_.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (lock_fd_ < 0 || flock(lock_fd_, LOCK_EX | LOCK_NB) != 0) {
    if (lock_fd_ >= 0) close(lock_fd_);
    throw std::runtime_error("collection locked");
  }
  try {
    if (resume) {
      std::ifstream input(root_ / "collection.json");
      if (!input) throw std::runtime_error("missing collection.json");
      input >> collection_;
      if (collection_.value("format", "") != "raw_ros_episodes_v2" ||
          !compatible_profiles(collection_.at("profile"), profile_.document, robot::description::legacy_robot) ||
          fs::is_symlink(root_ / "episodes") || !fs::is_directory(root_ / "episodes"))
        throw std::runtime_error("collection format/profile differs");
      index_ = collection_.value("next_episode_index", 0);
      collection_["profile"] = profile_.document;
      for (const auto& entry : fs::directory_iterator(root_ / "episodes")) {
        if (entry.path().filename().string().rfind("episode_", 0) != 0) continue;
        if (entry.is_symlink() || !entry.is_directory() ||
            !std::regex_match(entry.path().filename().string(), std::regex("episode_[0-9]{6}")))
          throw std::runtime_error("invalid saved episode");
        const auto index = std::stoi(entry.path().filename().string().substr(8));
        std::ifstream input(entry.path() / "session.json");
        Json report; input >> report;
        if (!input || report.value("episode_index", -1) != index || !report.value("bag_closed", false) ||
            !fs::is_regular_file(entry.path() / "rosbag" / "metadata.yaml"))
          throw std::runtime_error("invalid saved episode");
        saved_.push_back(entry.path());
        index_ = std::max(index_ , index + 1);
      }
      std::sort(saved_.begin(), saved_.end());
    } else {
      fs::create_directory(root_ / "episodes");
      fs::create_directory(root_ / "runs");
      collection_ = {{"format", "raw_ros_episodes_v2"}, {"profile", profile_.document},
                     {"created_unix_ns", now_ns()}, {"events", Json::array()}};
      if (!inputs_.instruction.empty())
        collection_["export_task"] = {{"dataset_name", root_.filename().string()}, {"instruction", inputs_.instruction}};
    }
    done_ = static_cast<int>(saved_.size()) >= target_;
    if (!done_) {
      if (fs::is_symlink(root_ / "runs")) throw std::runtime_error("invalid runs directory");
      fs::create_directories(root_ / "runs");
      std::string pattern = (root_ / "runs" / "run_XXXXXX").string();
      std::vector<char> path(pattern.begin(), pattern.end()); path.push_back('\0');
      const auto made = mkdtemp(path.data());
      if (!made) throw std::runtime_error("cannot make run directory");
      run_path_ = made;
      atomic_json(run_path_ / "provenance.json", provenance(inputs_, run_path_));
    }
    if (!done_) writer_->prepare(profile_);
    // A failed startup must not reopen a previously finished collection.
    summary();
  } catch (...) { close(lock_fd_); lock_fd_ = -1; throw; }
}

EpisodeCollection::~EpisodeCollection() {
  if (!done_ && (state_ == "idle" || state_ == "record")) { try { stop(); } catch (...) {} }
  writer_.reset();
  if (lock_fd_ >= 0) close(lock_fd_);
}

void EpisodeCollection::summary() {
  Json episodes = Json::array();
  for (const auto& path : saved_) episodes.push_back(path.lexically_relative(root_).string());
  collection_["phase"] = done_ ? "finished" : "collecting";
  collection_.update({{"saved_count", saved_.size()}, {"num_episodes", target_},
                      {"episodes", episodes}, {"updated_unix_ns", now_ns()}});
  atomic_json(root_ / "collection.json", collection_);
}

void EpisodeCollection::preserve(const std::string& error) noexcept {
  state_ = "recovery";
  error_ = error;
  try {
    report_.update({{"complete", false}, {"phase", "recovery"}, {"error", error}, {"end_unix_ns", now_ns()}});
    if (!attempt_.empty()) atomic_json(attempt_ / "session.json", report_);
  } catch (...) {}
}

void EpisodeCollection::start() {
  if (done_ || state_ != "idle") throw std::runtime_error("collection is not idle");
  const auto begin = SteadyClock::now();
  std::string pattern = (root_ / "episodes" / (".episode_" + [&] {
    char buffer[16]; snprintf(buffer, sizeof(buffer), "%06d", index_); return std::string(buffer);
  }() + ".XXXXXX")).string();
  std::vector<char> path(pattern.begin(), pattern.end()); path.push_back('\0');
  const auto made = mkdtemp(path.data());
  if (!made) throw std::runtime_error("cannot make attempt directory");
  attempt_ = made;
  const auto directory_ready = SteadyClock::now();
  report_ = {{"schema_version", 2}, {"episode_index", index_}, {"complete", false},
             {"completeness_scope", "not_checked"}, {"phase", "starting"},
             {"events", Json::array()}, {"subscription_qos", profile_.qos()},
             {"provenance_path", (run_path_ / "provenance.json").lexically_relative(attempt_).string()},
             {"warnings", Json::array({"sequence pairing requires the same stream/source identity",
                                       "data validity is not checked during recording"})}};
  for (const auto& spec : profile_.document.at("topics"))
    if (spec.contains("recording_warning"))
      report_["warnings"].push_back(spec.at("recording_warning"));
  try {
    atomic_json(attempt_ / "session.json", report_);
    const auto report_ready = SteadyClock::now();
    writer_->start(attempt_ / "rosbag", profile_);
    const auto writer_ready = SteadyClock::now();
    report_.update({{"start_unix_ns", now_ns()}, {"phase", "recording"}});
    atomic_json(attempt_ / "session.json", report_);
    state_ = "record";
    const auto ready = SteadyClock::now();
    std::cerr << "RECORDER_START_TIMING " << Json({
      {"directory_ms", elapsed_ms(begin, directory_ready)},
      {"report_ms", elapsed_ms(directory_ready, report_ready)},
      {"writer_ms", elapsed_ms(report_ready, writer_ready)},
      {"final_report_ms", elapsed_ms(writer_ready, ready)},
      {"total_ms", elapsed_ms(begin, ready)}}).dump() << '\n';
  } catch (const std::exception& e) {
    try { writer_->stop(); } catch (...) {}
    preserve(e.what());
    throw;
  }
}

void EpisodeCollection::finish(bool keep) {
  if (state_ != "record") throw std::runtime_error("no recording active");
  state_ = "saving";
  try {
    writer_->stop();
    report_.update({{"bag_closed", true}, {"end_unix_ns", now_ns()}, {"phase", "saved"}});
    atomic_json(attempt_ / "session.json", report_);
    const auto old = attempt_;
    if (keep) {
      char buffer[32]; snprintf(buffer, sizeof(buffer), "episode_%06d", index_);
      const auto target = root_ / "episodes" / buffer;
      rename_no_replace(attempt_, target);
      saved_.push_back(target);
      ++index_;
    } else {
      fs::remove_all(attempt_);
    }
    collection_["events"].push_back({{"unix_ns", now_ns()}, {"kind", keep ? "saved" : "discarded"},
                                      {"attempt", old.filename().string()}});
    attempt_.clear();
    done_ = static_cast<int>(saved_.size()) >= target_;
    state_ = "idle";
    summary();
  } catch (const std::exception& e) { preserve(e.what()); throw; }
}

namespace {
// Caller owns the recorder/export flock. Keep discarded raw data outside the tree transferred by rsync.
void trash_saved_episode(const fs::path& root, Json& collection, const std::string& name, const std::string& stamp) {
  if (!std::regex_match(name, std::regex("episode_[0-9]{6}")) ||
      !std::regex_match(stamp, std::regex("[1-9][0-9]{0,18}")) ||
      collection.at("format") != "raw_ros_episodes_v2")
    throw std::runtime_error("无效的采集或 Episode 标识");
  auto next = collection;
  auto& list = next.at("episodes");
  const auto relative = "episodes/" + name;
  if (!list.is_array() || std::count(list.begin(), list.end(), Json(relative)) != 1) {
    for (const auto& event : collection.at("events"))
      if (event.value("kind", "") == "deleted" && event.value("episode", "") == name &&
          event.value("start_id", "") == stamp) return;  // Lost reply, already committed.
    throw std::runtime_error("列表已变化，请刷新后重试");
  }
  const auto episode = root / relative;
  const auto bin = root.parent_path() / ".deleted-episodes";
  const auto group = bin / root.filename();
  const auto dest = group / (name + "." + stamp);
  for (const auto& path : {root, root/"collection.json", root/"collection.json.tmp", root/"episodes", episode, bin, group, dest})
    if (fs::is_symlink(path)) throw std::runtime_error("拒绝操作符号链接");
  // A process interrupted between the two renames can finish the same request.
  const bool staged = !fs::exists(episode) && fs::is_directory(dest);
  const auto meta = (staged ? dest : episode) / "session.json";
  if (fs::is_symlink(meta) || !fs::is_regular_file(meta)) throw std::runtime_error("片段记录缺失");
  Json report; std::ifstream(meta) >> report;
  const int index = std::stoi(name.substr(8));
  if (!report.value("bag_closed", false) || report.at("episode_index") != index ||
      std::to_string(report.at("start_unix_ns").get<int64_t>()) != stamp)
    throw std::runtime_error("片段已变化或尚未保存，拒绝删除");
  list.erase(std::find(list.begin(), list.end(), Json(relative)));
  next["saved_count"] = list.size();
  next["next_episode_index"] = std::max(index + 1, next.value("next_episode_index", 0));
  next["updated_unix_ns"] = now_ns();
  next.at("events").push_back({{"kind","deleted"},{"episode",name},{"start_id",stamp},{"unix_ns",now_ns()}});
  fs::create_directories(group);
  if (!staged) rename_no_replace(episode, dest);
  try { atomic_json(root / "collection.json", next); }
  catch (...) { rename_no_replace(dest, episode); throw; }
  collection.swap(next);
}
}  // namespace

void EpisodeCollection::delete_saved(const std::string& name, const std::string& stamp) {
  if (state_ != "idle" || done_) throw std::runtime_error("请在等待下一段时删除");
  trash_saved_episode(root_, collection_, name, stamp);
  const auto path = root_ / "episodes" / name;
  saved_.erase(std::remove(saved_.begin(), saved_.end(), path), saved_.end());
}

void EpisodeCollection::delete_finished(const fs::path& root, const std::string& name, const std::string& stamp,
                                        const std::string& collection_id) {
  const int fd = open(root.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
  if (fd < 0) throw std::runtime_error("无法打开采集目录");
  try {
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) throw std::runtime_error("采集目录正在录制或转换");
    if (fs::is_symlink(root/"collection.json")) throw std::runtime_error("无效的采集清单");
    Json summary; std::ifstream(root/"collection.json") >> summary;
    if (!collection_id.empty() && (fs::canonical(root) != root ||
        std::to_string(summary.at("created_unix_ns").get<int64_t>()) != collection_id))
      throw std::runtime_error("采集目录已变化，请刷新后重试");
    const auto phase = summary.value("phase","");
    if (phase != "finished" && phase != "done" && phase != "stopped") throw std::runtime_error("采集尚未结束");
    trash_saved_episode(root, summary, name, stamp);
  } catch (...) { close(fd); throw; }
  close(fd);
}

void EpisodeCollection::save() { finish(true); }
void EpisodeCollection::discard() { finish(false); }
void EpisodeCollection::stop() { if (state_ == "record") save(); done_ = true; summary(); }
void EpisodeCollection::check_writer() {
  if (state_ == "record" && !writer_->alive()) {
    preserve("rosbag writer exited unexpectedly");
    throw std::runtime_error("rosbag writer exited unexpectedly");
  }
}
Json EpisodeCollection::status() const {
  return {{"state", done_ && state_ != "recovery" ? "done" : state_}, {"root", root_.string()},
          {"saved_count", saved_.size()}, {"num_episodes", target_}, {"episode_index", index_},
          {"attempt_id", attempt_.empty() ? Json(nullptr) : Json(attempt_.filename().string())},
          {"preserved_attempt", state_ == "recovery" && !attempt_.empty() ? Json(attempt_.string()) : Json(nullptr)},
          {"error", error_.empty() ? Json(nullptr) : Json(error_)}};
}
}  // namespace recorder
