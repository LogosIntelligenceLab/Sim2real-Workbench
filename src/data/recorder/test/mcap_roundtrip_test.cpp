#include "recorder/episode.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_transport/qos.hpp>
#include <yaml-cpp/yaml.h>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/string.hpp>
#include <robot_interfaces/msg/hand_status.hpp>
#include <fstream>
#include <iostream>
#include <thread>
#include <unistd.h>

void require(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }

int main() {
  try {
    // Use an isolated DDS domain and loopback only; no robot topics are read.
    unsetenv("CYCLONEDDS_URI");
    setenv("ROS_DOMAIN_ID", "217", 1);
    setenv("ROS_LOCALHOST_ONLY", "1", 1);
    char pattern[] = "/tmp/robot-mcap-test-XXXXXX";
    const auto root = recorder::fs::path(mkdtemp(pattern));
    const auto profile_path = root / "profile.yaml";
    std::ofstream(profile_path) <<
      "schema_version: 2\nros_domain_id: 0\ntopics:\n"
      "  /camera/head_rgb/image_raw/compressed:\n    type: sensor_msgs/msg/CompressedImage\n    required: true\n    retained: false\n"
      "  /camera/head_rgb/frame_metadata:\n    type: std_msgs/msg/String\n    required: true\n    retained: false\n"
      "  /hand/left/status:\n    type: robot_interfaces/msg/HandStatus\n    required: true\n    retained: true\n"
      "  /optional/unavailable:\n    type: absent_optional_msgs/msg/Absent\n    required: false\n    retained: false\n";
    const auto profile = recorder::Profile::load(profile_path);
    rclcpp::init(0, nullptr);
    // A resumed recorder may receive stop on stdin before its worker starts.
    // Tear down immediately, without a publisher or timer to wake the executor.
    for (int i = 0; i < 4; ++i) {
      recorder::RosbagWriter idle;
      idle.prepare(profile);
    }
    auto publisher_node = std::make_shared<rclcpp::Node>("fake_camera_source");
    auto qos = rclcpp::SensorDataQoS().keep_last(2);
    auto image_pub = publisher_node->create_publisher<sensor_msgs::msg::CompressedImage>(
      "/camera/head_rgb/image_raw/compressed", qos);
    auto metadata_pub = publisher_node->create_publisher<std_msgs::msg::String>(
      "/camera/head_rgb/frame_metadata", qos);
    auto retained_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    auto hand_pub = publisher_node->create_publisher<robot_interfaces::msg::HandStatus>(
      "/hand/left/status", retained_qos);
    recorder::RosbagWriter writer;
    writer.prepare(profile);
    const auto bag_path = root / "rosbag";
    writer.start(bag_path, profile);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while ((image_pub->get_subscription_count() < 1 || metadata_pub->get_subscription_count() < 1 ||
            hand_pub->get_subscription_count() < 1) &&
           std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    require(image_pub->get_subscription_count() == 1 && metadata_pub->get_subscription_count() == 1 &&
            hand_pub->get_subscription_count() == 1,
            "native recorder did not subscribe");
    sensor_msgs::msg::CompressedImage image;
    image.header.stamp.sec = 1700000000;
    image.header.stamp.nanosec = 123456789;
    image.header.frame_id = "head_rgb_stereo_frame";
    image.format = "bgr8; jpeg compressed bgr8";
    image.data = {0xff, 0xd8, 0x01, 0x02, 0xff, 0xd9};
    std_msgs::msg::String metadata;
    metadata.data = R"({"sequence":7,"width":1280,"height":720,"timestamp_source":"v4l2_monotonic"})";
    robot_interfaces::msg::HandStatus hand;
    hand.name = "left";
    hand.stream_id = "synthetic-hand";
    hand.connected = true;
    hand.successful_reads = 42;
    hand.last_error = "";
    image_pub->publish(image);
    metadata_pub->publish(metadata);
    hand_pub->publish(hand);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    require(writer.alive(), "native recorder failed during capture");
    writer.stop();
    require(recorder::fs::is_regular_file(bag_path / "metadata.yaml"), "MCAP metadata missing");
    rosbag2_cpp::Reader reader;
    reader.open(bag_path.string());
    const auto topics = reader.get_all_topics_and_types();
    require(topics.size() == 3, "MCAP topic definitions missing");
    for (const auto& topic : topics) {
      require(topic.serialization_format == "cdr" && !topic.offered_qos_profiles.empty(),
              "MCAP offered QoS missing");
      const auto offers = YAML::Load(topic.offered_qos_profiles);
      require(offers.IsSequence() && offers.size() == 1, "MCAP offered QoS count changed");
      const auto offer = offers[0].as<rosbag2_transport::Rosbag2QoS>();
      const auto expected_reliability = topic.name == "/hand/left/status" ?
        RMW_QOS_POLICY_RELIABILITY_RELIABLE : RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
      const auto expected_durability = topic.name == "/hand/left/status" ?
        RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL : RMW_QOS_POLICY_DURABILITY_VOLATILE;
      require(offer.get_rmw_qos_profile().reliability == expected_reliability &&
              offer.get_rmw_qos_profile().durability == expected_durability, "MCAP offered QoS value changed");
    }
    bool got_image = false, got_metadata = false, got_hand = false;
    while (reader.has_next()) {
      const auto record = reader.read_next();
      rclcpp::SerializedMessage serial(*record->serialized_data);
      if (record->topic_name == "/camera/head_rgb/image_raw/compressed") {
        sensor_msgs::msg::CompressedImage restored;
        rclcpp::Serialization<sensor_msgs::msg::CompressedImage>().deserialize_message(&serial, &restored);
        require(restored.data == image.data && restored.header == image.header && restored.format == image.format,
                "MCAP image bytes or header changed");
        got_image = true;
      } else if (record->topic_name == "/camera/head_rgb/frame_metadata") {
        std_msgs::msg::String restored;
        rclcpp::Serialization<std_msgs::msg::String>().deserialize_message(&serial, &restored);
        require(restored.data == metadata.data, "MCAP metadata changed");
        got_metadata = true;
      } else if (record->topic_name == "/hand/left/status") {
        robot_interfaces::msg::HandStatus restored;
        rclcpp::Serialization<robot_interfaces::msg::HandStatus>().deserialize_message(&serial, &restored);
        require(restored.name == hand.name && restored.stream_id == hand.stream_id &&
                restored.connected == hand.connected && restored.successful_reads == hand.successful_reads,
                "MCAP custom HandStatus changed");
        got_hand = true;
      }
    }
    require(got_image && got_metadata && got_hand, "MCAP missing camera or custom topic");
    reader.close();

    // The subscriptions stay alive while idle. Volatile frames from that gap must
    // not leak into the next bag, while the last durable hand status must recur.
    auto idle_image = image;
    idle_image.data = {0xff, 0xd8, 0x7a, 0xff, 0xd9};
    image_pub->publish(idle_image);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    const auto second_bag = root / "rosbag_second";
    writer.start(second_bag, profile);
    auto second_image = image;
    second_image.data = {0xff, 0xd8, 0x31, 0x32, 0xff, 0xd9};
    image_pub->publish(second_image);
    metadata_pub->publish(metadata);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    require(writer.alive(), "persistent recorder failed in second episode");
    writer.stop();
    require(image_pub->get_subscription_count() == 1 && hand_pub->get_subscription_count() == 1,
            "subscriptions were recreated or lost between episodes");
    reader.open(second_bag.string());
    bool second_got_image = false, second_got_hand = false;
    while (reader.has_next()) {
      const auto record = reader.read_next();
      rclcpp::SerializedMessage serial(*record->serialized_data);
      if (record->topic_name == "/camera/head_rgb/image_raw/compressed") {
        sensor_msgs::msg::CompressedImage restored;
        rclcpp::Serialization<sensor_msgs::msg::CompressedImage>().deserialize_message(&serial, &restored);
        require(restored.data == second_image.data, "idle camera frame leaked into next bag");
        second_got_image = true;
      } else if (record->topic_name == "/hand/left/status") {
        robot_interfaces::msg::HandStatus restored;
        rclcpp::Serialization<robot_interfaces::msg::HandStatus>().deserialize_message(&serial, &restored);
        require(restored.name == hand.name && restored.successful_reads == hand.successful_reads,
                "durable hand status changed on replay");
        second_got_hand = true;
      }
    }
    require(second_got_image && second_got_hand, "second MCAP missing fresh image or retained hand status");
    reader.close();
    rclcpp::shutdown();
    recorder::fs::remove_all(root);
    std::cout << "C++ MCAP roundtrip: exact JPEG, metadata, custom HandStatus and offered QoS passed\n";
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
