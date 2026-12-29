#include "ros_links.hpp"
#include <algorithm>
#include <chrono>
#include <common/recorder_profile.hpp>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <thread>
#include "discovery.hpp"

namespace wb {

struct RequiredTopic {
  std::string name, type;
  bool retained = false, unique = true;
};

void preflight_topics(TopicCheck check, bool sim, bool body_only,
                      const std::string& input_source, const Json& input, const fs::path& recorder_config) {
  const bool wbc_only = check == TopicCheck::Wbc;
  const bool retarget_only = check == TopicCheck::Retarget;
  std::vector<RequiredTopic> required;
  if (check == TopicCheck::BeforeCollection) {
    auto profile = recorder::load_profile_yaml(recorder_config, body_only, input_source);
    for (const auto& item : profile["topics"]) {
      const auto& spec = item.second;
      if (!spec["required"].as<bool>()) continue;
      auto name = item.first.as<std::string>();
      // The caller starts WBC after checking collection dependencies.
      if (name == "/robot/action" || name == "/robot/state" || name == "/control/status" || name == "/sim/robot/action" ||
          name == "/sim/control/status")
        continue;
      const bool multiple = spec["allow_multiple_publishers"] && spec["allow_multiple_publishers"].as<bool>();
      required.push_back({name, spec["type"].as<std::string>(), spec["retained"].as<bool>(), !multiple});
    }
  } else if (wbc_only) {
    required.push_back({sim ? "/sim/robot/action" : "/robot/action", "robot_interfaces/msg/RobotAction"});
    required.push_back(
        {sim ? "/sim/control/status" : "/control/status", "robot_interfaces/msg/ControlStatus"});
  } else {
    required.push_back({"/robot/reference", "robot_interfaces/msg/RobotReference"});
    if (input.contains("topic")) {
      required.push_back({input.at("topic").get<std::string>(), input.at("message").get<std::string>()});
    } else if (!input.value("clip", false)) {
      throw std::runtime_error("缺少人体输入话题声明，请检查 Reference 安装");
    }
  }
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context).start_parameter_services(false).start_parameter_event_publisher(false);
  auto node = std::make_shared<rclcpp::Node>("workbench_collection_preflight", options);
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  std::vector<unsigned> seen(required.size(), 0);
  std::vector<std::shared_ptr<rclcpp::GenericSubscription>> subscriptions;
  for (size_t i = 0; i < required.size(); ++i)
    subscriptions.push_back(node->create_generic_subscription(
        required[i].name, required[i].type,
        required[i].retained ? rclcpp::QoS(1).reliable().transient_local() : rclcpp::QoS(8).best_effort(),
        [&seen, i](std::shared_ptr<rclcpp::SerializedMessage>) { ++seen[i]; }));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(retarget_only ? 2 : 5);
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    bool complete = true;
    for (size_t i = 0; i < required.size(); ++i) {
      auto offers = node->get_publishers_info_by_topic(required[i].name);
      if (offers.empty() || (required[i].unique && offers.size() != 1) ||
          std::any_of(offers.begin(), offers.end(),
                      [&](const auto& offer) { return offer.topic_type() != required[i].type; }) ||
          seen[i] < (wbc_only ? 2u : 1u))
        complete = false;
    }
    if (complete) {
      executor.remove_node(node);
      context->shutdown("preflight done");
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  std::string missing;
  for (size_t i = 0; i < required.size(); ++i) {
    auto offers = node->get_publishers_info_by_topic(required[i].name);
    if (offers.empty() || (required[i].unique && offers.size() != 1) ||
        std::any_of(offers.begin(), offers.end(),
                    [&](const auto& offer) { return offer.topic_type() != required[i].type; }) ||
        seen[i] < (wbc_only ? 2u : 1u))
      missing += required[i].name + " ";
  }
  executor.remove_node(node);
  context->shutdown("preflight failed");
  throw std::runtime_error("required topic has no matching publisher or fresh frame: " + missing);
}
// Keeps reference status in memory; browser polling never starts ROS subprocesses.
class RosReferenceLink final : public ReferenceLink {
 public:
  RosReferenceLink() {
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context_).start_parameter_services(false).start_parameter_event_publisher(false);
    node_ = std::make_shared<rclcpp::Node>("workbench_reference", options);
    for (bool sim : {false, true}) {
      const std::string prefix = sim ? "/sim/reference" : "/reference";
      publishers_[sim] = node_->create_publisher<std_msgs::msg::String>(prefix + "/command", 8);
      subscriptions_[sim] = node_->create_subscription<std_msgs::msg::String>(
          prefix + "/status", rclcpp::QoS(1).reliable().transient_local(),
          [this, sim](std_msgs::msg::String::ConstSharedPtr m) {
            try {
              auto value = Json::parse(m->data);
              std::lock_guard<std::mutex> lock(mutex_);
              states_[sim] = value;
              received_[sim] = std::chrono::steady_clock::now();
            } catch (...) {
            }
          });
    }
    rclcpp::ExecutorOptions eo;
    eo.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(eo);
    executor_->add_node(node_);
    thread_ = std::thread([this] { executor_->spin(); });
  }
  ~RosReferenceLink() override {
    context_->shutdown("workbench exit");
    thread_.join();
  }
  Json state(bool sim) const override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (std::chrono::steady_clock::now() - received_[sim] > std::chrono::seconds(2)) return Json::object();
    return states_[sim];
  }
  void mode(bool sim, const std::string& source) override {
    if (source == "planner" || source == "retarget+planner") {
      const auto modes = state(sim).value("supported_modes", std::vector<std::string>{});
      if (std::find(modes.begin(), modes.end(), source) == modes.end())
        throw std::runtime_error("Reference 尚未就绪或不支持 " + source + "，请检查 Planner 配置和启动日志");
    }
    command(sim, Json{{"mode", source}});
  }
  void command(bool sim, const Json& value) override {
    if (node_->count_subscribers(sim ? "/sim/reference/command" : "/reference/command") != 1)
      throw std::runtime_error("未找到唯一的新版 Reference 模式接口；请更新并重启 Reference");
    std_msgs::msg::String m;
    m.data = value.dump();
    publishers_[sim]->publish(m);
  }

 private:
  std::shared_ptr<rclcpp::Context> context_;
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publishers_[2];
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscriptions_[2];
  mutable std::mutex mutex_;
  Json states_[2];
  std::chrono::steady_clock::time_point received_[2];
};
// Dedicated WBC mode channel: no synthetic PICO messages or joystick ownership.
class RosWbcLink final : public WbcLink {
 public:
  RosWbcLink() {
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context_).start_parameter_services(false).start_parameter_event_publisher(false);
    node_ = std::make_shared<rclcpp::Node>("workbench_wbc_modes", options);
    for (bool sim : {false, true}) {
      const std::string prefix = sim ? "/sim/control" : "/control";
      publishers_[sim] =
          node_->create_publisher<std_msgs::msg::String>(prefix + "/command", rclcpp::QoS(1).reliable());
      subscriptions_[sim] = node_->create_subscription<std_msgs::msg::String>(
          prefix + "/mode_status", rclcpp::QoS(1).reliable(),
          [this, sim](std_msgs::msg::String::ConstSharedPtr m) {
            try {
              auto value = Json::parse(m->data);
              if (value.value("protocol", "") != "sim2real_wbc_mode_v1") return;
              std::lock_guard<std::mutex> lock(mutex_);
              if (states_[sim].value("stream_id", "") != value.value("stream_id", ""))
                results_[sim].clear();
              states_[sim] = value;
              received_[sim] = std::chrono::steady_clock::now();
              auto result = value.value("result", Json::object());
              if (result.contains("request_id") &&
                  (results_[sim].empty() ||
                   results_[sim].back().at("request_id") != result.at("request_id"))) {
                results_[sim].push_back(result);
                if (results_[sim].size() > 64) results_[sim].pop_front();
              }
              changed_.notify_all();
            } catch (...) {
            }
          });
    }
    rclcpp::ExecutorOptions eo;
    eo.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(eo);
    executor_->add_node(node_);
    thread_ = std::thread([this] { executor_->spin(); });
  }
  ~RosWbcLink() override {
    context_->shutdown("workbench exit");
    thread_.join();
  }
  Json state(bool sim) const override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (std::chrono::steady_clock::now() - received_[sim] > std::chrono::milliseconds(700) ||
        node_->count_publishers(sim ? "/sim/control/mode_status" : "/control/mode_status") != 1 ||
        node_->count_subscribers(sim ? "/sim/control/command" : "/control/command") != 1)
      return Json::object();
    return states_[sim];
  }
  Json velocity(bool sim, const Json& body) override {
    const auto current = state(sim);
    if (current.value("state", "") != "velocity" || !current.value("keyboard_velocity", false) ||
        body.at("stream_id") != current.at("stream_id"))
      throw std::runtime_error("键盘速度接口未就绪或控制器不在 Velocity 模式");
    const auto forward = body.at("forward").get<int>(), left = body.at("left").get<int>(),
               yaw = body.value("yaw", 0);
    if (forward < -1 || forward > 1 || left < -1 || left > 1 || yaw < -1 || yaw > 1)
      throw std::runtime_error("无效的键盘速度输入");
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count();
    std_msgs::msg::String m;
    m.data = Json{{"kind", "velocity"},
                  {"stream_id", current.at("stream_id")},
                  {"sequence", body.at("sequence").get<uint64_t>()},
                  {"forward", forward},
                  {"left", left},
                  {"yaw", yaw},
                  {"expires_ns", ns + 250000000LL}}
                 .dump();
    publishers_[sim]->publish(m);
    return {{"ok", true}};
  }
  Json request(bool sim, const Json& body) override {
    const auto id = body.at("request_id").get<std::string>(), target = body.at("state").get<std::string>();
    if (id.empty() || id.size() > 128) throw std::runtime_error("无效的模式请求 ID");
    const auto current = state(sim);
    if (current.empty())
      throw std::runtime_error("控制器网页控制接口未就绪；请检查连接，旧版控制器需停止后重新启动");
    if (body.at("stream_id") != current.at("stream_id")) throw std::runtime_error("控制器实例已变化，请刷新");
    std::unique_lock<std::mutex> lock(mutex_);
    auto result = [&]() -> Json {
      for (const auto& r : results_[sim])
        if (r.at("request_id") == id) return r;
      return Json::object();
    };
    auto reply = result();
    if (reply.empty()) {
      if (target != "passive" && body.at("expected_state") != current.at("state"))
        throw std::runtime_error("控制器状态已变化，请刷新");
      const auto allowed = current.at("allowed").get<std::vector<std::string>>();
      if (std::find(allowed.begin(), allowed.end(), target) == allowed.end())
        throw std::runtime_error("当前状态不能这样切换，请按状态顺序操作并等待站立过渡完成");
      const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();
      std_msgs::msg::String m;
      m.data = Json{{"request_id", id},
                    {"stream_id", current.at("stream_id")},
                    {"expected_state", body.at("expected_state")},
                    {"state", target},
                    {"expires_ns", ns + 750000000LL}}
                   .dump();
      publishers_[sim]->publish(m);
      changed_.wait_for(lock, std::chrono::milliseconds(1500), [&] {
        return !result().empty() || states_[sim].value("stream_id", "") != current.at("stream_id");
      });
      reply = result();
    }
    if (reply.empty()) throw std::runtime_error("未收到控制器切换确认，请查看当前状态后重试");
    if (!reply.value("ok", false)) throw std::runtime_error(reply.value("error", "控制器拒绝切换"));
    return {{"ok", true}, {"request_id", id}};
  }

 private:
  std::shared_ptr<rclcpp::Context> context_;
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publishers_[2];
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscriptions_[2];
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  Json states_[2] = {Json::object(), Json::object()};
  std::deque<Json> results_[2];
  std::chrono::steady_clock::time_point received_[2];
};

std::unique_ptr<ReferenceLink> open_reference_link() {
  return std::make_unique<RosReferenceLink>();
}
std::unique_ptr<WbcLink> open_wbc_link() {
  return std::make_unique<RosWbcLink>();
}

}  // namespace wb
