// Display-only PICO -> standard SMPL FK. Never publishes reference or control topics.
#include "human_input/sample.hpp"
#include "human_input/smpl.hpp"
#include "common/viewer.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/pico_body.hpp>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>

int main(int argc, char** argv) {
  try {
    rclcpp::init(argc, argv);
    int port = 8083;
    std::string mesh_assets = ament_index_cpp::get_package_share_directory("robot_human_input") +
                             "/data/smplh_viewer/manifest.json";
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    for (size_t i = 1; i < args.size(); ++i) {
      if (i + 1 >= args.size()) throw std::invalid_argument("missing value for " + args[i]);
      const auto option = args[i++];
      if (option == "--port") port = std::stoi(args[i]);
      else if (option == "--mesh-assets") mesh_assets = args[i];
      else throw std::invalid_argument("unknown argument " + option);
    }
    if (port <= 0 || port > 65535) throw std::invalid_argument("invalid viewer port");
    std::ifstream asset_file(mesh_assets);
    if (!asset_file) throw std::runtime_error("Missing SMPL-H mesh assets; run src/motion/human_input/tools/prepare_smpl_viewer.py and rebuild robot_human_input");
    nlohmann::json assets; asset_file >> assets;
    if (assets.at("format") != "sim2real_smplh_viewer_v1")
      throw std::runtime_error("Unsupported SMPL-H viewer asset format");
    const auto parents = assets.at("parents").get<std::array<int, 52>>();
    std::array<Eigen::Vector3d, 52> rest;
    for (int j = 0; j < 52; ++j) {
      rest[j] = Eigen::Vector3d(assets.at("joints").at(j).at(0),
          assets.at("joints").at(j).at(1), assets.at("joints").at(j).at(2));
      if (!rest[j].allFinite() || (j == 0 ? parents[j] != -1 : parents[j] < 0 || parents[j] >= j))
        throw std::runtime_error("Invalid SMPL-H rest skeleton");
    }
    const auto mesh = std::filesystem::absolute(std::filesystem::path(mesh_assets)).parent_path() / "mesh.npz";
    robot::common::Viewer viewer({{"mesh_path", mesh.string()},
        {"mesh_sha256", assets.at("mesh_sha256")}, {"rest_joints", assets.at("joints")}},
        ament_index_cpp::get_package_share_directory("robot_common") + "/python",
        port, 0, "robot_common.viewer.smpl"); // Input-driven; no fixed publish rate.
    auto node = rclcpp::Node::make_shared("pico_smpl_viewer");
    using Raw = robot_interfaces::msg::PicoBody;
    auto received = std::chrono::steady_clock::now();
    std::deque<std::pair<std::chrono::steady_clock::time_point, double>> arrivals;
    std::deque<std::chrono::steady_clock::time_point> converted_arrivals;
    std::uint64_t converted_count = 0;
    std::string input_stream;
    std::string origin_stream;
    std::optional<Eigen::Vector3d> root_origin;
    double input_interval_ms = 0;
    auto sub = node->create_subscription<Raw>("/pico/body_raw", rclcpp::QoS(128).best_effort(),
        [&](Raw::ConstSharedPtr msg) {
          const auto now = std::chrono::steady_clock::now();
          if (msg->stream_id != input_stream) {
            arrivals.clear(); converted_arrivals.clear(); converted_count = 0; input_stream = msg->stream_id;
          }
          input_interval_ms = arrivals.empty() ? 0 : std::chrono::duration<double, std::milli>(now - received).count();
          arrivals.emplace_back(now, input_interval_ms);
          while (now - arrivals.front().first > std::chrono::seconds(5)) arrivals.pop_front();
          received = now;
          try {
            if (msg->header.frame_id != "pico_sdk_unity" || msg->joint_names != human_input::names)
              throw std::invalid_argument("PicoBody frame/names mismatch");
            const auto started = std::chrono::steady_clock::now();
            const auto pose = human_input::smpl_pose(msg->joint_poses);
            const Eigen::Vector3d raw_root(msg->joint_poses[0], msg->joint_poses[1], msg->joint_poses[2]);
            if (!raw_root.allFinite()) throw std::invalid_argument("Invalid PICO root position");
            if (!root_origin || origin_stream != msg->stream_id) {
              root_origin = raw_root;
              origin_stream = msg->stream_id;
            }
            // The mesh scene applies Y-up -> Z-up once, after native FK.
            std::array<Eigen::Quaterniond, 52> rotations;
            std::array<Eigen::Vector3d, 52> positions;
            rotations[0] = pose.root;
            // Both raw PICO translation and native SMPL FK are Y-up here.
            // Keep metres and the first valid frame's display placement; the
            // mesh scene rotates the complete translated pose to Z-up once.
            positions[0] = rest[0] + (raw_root - *root_origin);
            nlohmann::json bone_wxyz = nlohmann::json::array(), bone_positions = nlohmann::json::array();
            for (int j = 0; j < 52; ++j) {
              if (j) {
                const auto local = j <= 21 ? pose.local[j-1] : Eigen::Quaterniond::Identity();
                rotations[j] = (rotations[parents[j]] * local).normalized();
                positions[j] = positions[parents[j]] + rotations[parents[j]] * (rest[j] - rest[parents[j]]);
              }
              const auto& q = rotations[j]; const auto& p = positions[j];
              bone_wxyz.push_back({q.w(), q.x(), q.y(), q.z()});
              bone_positions.push_back({p.x(), p.y(), p.z()});
            }
            size_t recent = arrivals.size() - 1;
            while (recent && received - arrivals[recent-1].first <= std::chrono::seconds(1)) --recent;
            const double span = std::chrono::duration<double>(received - arrivals[recent].first).count();
            double max_interval_ms = 0;
            for (const auto& arrival : arrivals) max_interval_ms = std::max(max_interval_ms, arrival.second);
            const auto converted_at = std::chrono::steady_clock::now();
            const double convert_ms = std::chrono::duration<double, std::milli>(converted_at - started).count();
            converted_arrivals.push_back(converted_at);
            while (converted_arrivals.size() > 2 && converted_at - converted_arrivals.front() > std::chrono::seconds(1))
              converted_arrivals.pop_front();
            const double converted_span = std::chrono::duration<double>(converted_at - converted_arrivals.front()).count();
            ++converted_count;
            viewer.submit({{"bone_wxyz", bone_wxyz}, {"bone_positions", bone_positions},
                           {"input_timing", {{"fps", span > 0 ? (arrivals.size()-recent-1)/span : 0},
                               {"interval_ms", input_interval_ms}, {"max_interval_ms", max_interval_ms}}},
                           {"conversion_timing", {{"fps", converted_span > 0 ? (converted_arrivals.size()-1)/converted_span : 0},
                               {"count", converted_count}, {"duration_ms", convert_ms}}},
                           {"sequence", msg->sequence}, {"stream_id", msg->stream_id}});
          } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000, "SMPL preview: %s", e.what());
          }
    });
    auto timer = node->create_wall_timer(std::chrono::milliseconds(200), [&] { viewer.poll_events(); });
    RCLCPP_INFO(node->get_logger(), "PICO SMPL viewer on port %d; waiting for /pico/body_raw", port);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "smpl_viewer: " << e.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
