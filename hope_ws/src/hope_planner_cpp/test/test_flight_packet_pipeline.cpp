#include "hope_planner_cpp/flight_packetizer_node.hpp"
#include "hope_planner_cpp/planner_node.hpp"

#include <geometry_msgs/msg/pose_array.hpp>
#include <gtest/gtest.h>
#include <hope_msgs/msg/ball_flight_packet.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <tuple>
#include <sstream>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>
#include <unistd.h>

namespace hope_planner_cpp {
namespace {

using namespace std::chrono_literals;

class FlightPacketPipeline : public ::testing::TestWithParam<std::tuple<bool, bool, bool>> {};

TEST(FlightPacketAdmission, ExpiredOriginalTimestampsNeverReachSolver) {
  ::setenv("ROS_DOMAIN_ID", "229", 1);
  ::setenv("ROS_LOCALHOST_ONLY", "1", 1);
  int argc = 0;
  rclcpp::init(argc, nullptr);
  const auto audit_path = std::filesystem::temp_directory_path() /
      ("hope-flight-age-test-" + std::to_string(::getpid()) + ".csv");
  std::filesystem::remove(audit_path);
  rclcpp::NodeOptions options;
  options.append_parameter_override("flight_packet_input_enabled", true);
  options.append_parameter_override("flight_packet_audit_csv_path", audit_path.string());
  auto planner = std::make_shared<PlannerNode>(options);
  auto io = std::make_shared<rclcpp::Node>("flight_packet_age_test");
  auto publisher = io->create_publisher<hope_msgs::msg::BallFlightPacket>(
      "/ball/flight_packet", flight_packet_qos());
  int commands = 0;
  auto subscriber = io->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/racket/command_flat", rclcpp::QoS(10).reliable(),
      [&](const std_msgs::msg::Float64MultiArray::SharedPtr) { ++commands; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(planner);
  executor.add_node(io);
  const auto discovery_deadline = std::chrono::steady_clock::now() + 5s;
  while (publisher->get_subscription_count() == 0 &&
         std::chrono::steady_clock::now() < discovery_deadline) {
    executor.spin_some(10ms);
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_GT(publisher->get_subscription_count(), 0U);
  for (int i = 0; i < 3; ++i) {
    hope_msgs::msg::BallFlightPacket packet;
    packet.schema_version = kBallFlightPacketSchemaVersion;
    packet.payload_hash_algorithm = kBallFlightPacketHashAlgorithm;
    packet.session_id = "age_test";
    packet.producer_instance_id = "test";
    packet.trajectory_epoch = i + 1;
    packet.flight_sequence = i + 1;
    packet.transmit_count = 1;
    packet.samples.resize(1);
    const auto now = io->now().nanoseconds();
    packet.publish_wall_unix_ns = now;  // A fresh retry must not revive it.
    packet.freeze_wall_unix_ns = now - (i == 0 ? 200'000'000 : 0);
    packet.samples.back().exposure_unix_stamp_ns =
        now + (i == 1 ? -200'000'000 : i == 2 ? 200'000'000 : 0);
    publisher->publish(packet);
    executor.spin_some(10ms);
  }
  const auto drain_deadline = std::chrono::steady_clock::now() + 200ms;
  while (std::chrono::steady_clock::now() < drain_deadline) {
    executor.spin_some(10ms);
    std::this_thread::sleep_for(2ms);
  }
  EXPECT_EQ(commands, 0);
  executor.remove_node(planner);
  executor.remove_node(io);
  planner.reset();  // Flush asynchronous receive auditing.
  std::ifstream audit(audit_path);
  std::string row;
  int stale_rows = 0;
  while (std::getline(audit, row)) {
    stale_rows += row.find(",stale_transport,0,") != std::string::npos;
    EXPECT_EQ(row.find(",accepted,1,"), std::string::npos);
  }
  EXPECT_EQ(stale_rows, 3);
  std::filesystem::remove(audit_path);
  subscriber.reset();
  publisher.reset();
  io.reset();
  rclcpp::shutdown();
}

TEST_P(FlightPacketPipeline, ThreeTransmitsProduceOnePlannerCommand) {
  ::setenv("ROS_DOMAIN_ID", "229", 1);
  ::setenv("ROS_LOCALHOST_ONLY", "1", 1);
  int argc = 0;
  rclcpp::init(argc, nullptr);

  rclcpp::NodeOptions packetizer_options;
  packetizer_options.append_parameter_override("play_state_status_port",0);
  packetizer_options.append_parameter_override("adaptive_commit_enabled", std::get<0>(GetParam()));
  packetizer_options.append_parameter_override("session_id", "pipeline_test");
  packetizer_options.append_parameter_override(
      "producer_instance_id", "laptop_test_instance");
  packetizer_options.append_parameter_override(
      "retransmit_delays_ms", std::vector<std::int64_t>{0, 5, 15});
  packetizer_options.append_parameter_override("future_contact_spin_enabled", std::get<1>(GetParam()));
  auto packetizer = std::make_shared<FlightPacketizerNode>(packetizer_options);

  rclcpp::NodeOptions planner_options;
  planner_options.arguments({"--ros-args", "--params-file",
                             std::string(HOPE_PLANNER_CONFIG_DIR) + "/return_physics.yaml"});
  const auto spin_audit_path = std::filesystem::temp_directory_path() /
      ("hope-return-spin-test-" + std::to_string(::getpid()) + "-" +
       std::to_string(std::get<0>(GetParam())) + std::to_string(std::get<1>(GetParam())) +
       std::to_string(std::get<2>(GetParam())) + ".csv");
  std::filesystem::remove(spin_audit_path);
  planner_options.append_parameter_override("debug_csv_path", spin_audit_path.string());
  planner_options.append_parameter_override("return_spin_v1_enabled", true);
  planner_options.append_parameter_override("future_contact_magnus_enabled", std::get<1>(GetParam()));
  planner_options.append_parameter_override("flight_packet_input_enabled", true);
  planner_options.append_parameter_override("post_net_one_shot_enabled", true);
  planner_options.append_parameter_override("spin_shadow_enabled", false);
  planner_options.append_parameter_override("robot_pose_topic", "/test/pipeline_base");
  planner_options.append_parameter_override("future_contact_spin_enabled", std::get<1>(GetParam()));
  planner_options.append_parameter_override("ball_y_filter_enabled", true);
  planner_options.append_parameter_override("ball_y_filter_min_m", -1.3895904353652275);
  planner_options.append_parameter_override("ball_y_filter_max_m",
      std::get<2>(GetParam()) ? -0.3 : -0.5543593239924284);
  auto planner = std::make_shared<PlannerNode>(planner_options);

  auto io_node = std::make_shared<rclcpp::Node>("flight_packet_pipeline_io");
  std::atomic<int> packet_messages{0};
  std::atomic<int> command_messages{0};
  std::atomic<bool> command_valid{false};
  std::atomic<bool> exact_source_stamps{true};
  std::mutex packet_mutex;
  std::set<std::string> payload_hashes;
  std::set<std::uint8_t> transmit_indices;
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  auto start_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count() + 123;
  std::set<std::int64_t> published_source_stamps;
  auto packet_subscription =
      io_node->create_subscription<hope_msgs::msg::BallFlightPacket>(
          "/ball/flight_packet", flight_packet_qos(),
          [&packet_messages, &exact_source_stamps, &packet_mutex,
           &payload_hashes, &transmit_indices, &published_source_stamps](
              const hope_msgs::msg::BallFlightPacket::SharedPtr message) {
            std::lock_guard<std::mutex> lock(packet_mutex);
            payload_hashes.insert(message->payload_hash);
            transmit_indices.insert(message->transmit_index);
            for (const auto& sample : message->samples) {
              if (published_source_stamps.count(
                      sample.exposure_unix_stamp_ns) == 0) {
                exact_source_stamps.store(false);
              }
            }
            ++packet_messages;
          });
  auto command_subscription =
      io_node->create_subscription<std_msgs::msg::Float64MultiArray>(
          "/racket/command_flat", rclcpp::QoS(10).reliable(),
          [&command_messages, &command_valid](
              const std_msgs::msg::Float64MultiArray::SharedPtr message) {
            command_valid.store(message->data.size() == 19 && message->data[1] == 1.0);
            ++command_messages;
          });
  auto base_publisher = io_node->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/test/pipeline_base", rclcpp::QoS(10).best_effort());
  auto pose_publisher =
      io_node->create_publisher<geometry_msgs::msg::PoseArray>(
          "/poses", rclcpp::QoS(rclcpp::KeepLast(128))
              .best_effort().durability_volatile());

  rclcpp::executors::MultiThreadedExecutor executor(
      rclcpp::ExecutorOptions(), 4);
  executor.add_node(packetizer);
  executor.add_node(planner);
  executor.add_node(io_node);

  const auto discovery_deadline = std::chrono::steady_clock::now() + 5s;
  while (pose_publisher->get_subscription_count() == 0 &&
         std::chrono::steady_clock::now() < discovery_deadline) {
    executor.spin_some(20ms);
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_GT(pose_publisher->get_subscription_count(), 0U);

  start_ns = io_node->now().nanoseconds();
  for (int index = 0; index < 180; ++index) {
    const auto stamp_ns = io_node->now().nanoseconds() + 123;
    {
      std::lock_guard<std::mutex> lock(packet_mutex);
      published_source_stamps.insert(stamp_ns);
    }
    geometry_msgs::msg::PoseArray message;
    message.header.stamp.sec = static_cast<std::int32_t>(
        stamp_ns / 1'000'000'000LL);
    message.header.stamp.nanosec = static_cast<std::uint32_t>(
        stamp_ns % 1'000'000'000LL);
    message.header.frame_id = "world";
    geometry_msgs::msg::Pose pose;
    const double t = (stamp_ns - start_ns) * 1e-9;
    pose.position.x = 2.0 - 4.0 * t;
    pose.position.y = -0.55 + 0.0002 * index;
    // A moving held-ball fixture is deliberately no longer admitted. Use a
    // timestamped free-flight arc for this transport/one-shot regression.
    pose.position.z = 0.45 + t - 4.905 * t * t;
    pose.orientation.w = std::cos(t * 20.);
    pose.orientation.y = std::sin(t * 20.);
    message.poses.push_back(pose);
    geometry_msgs::msg::PoseStamped base;
    base.header = message.header;
    base.pose.position.x = -0.58;
    base.pose.position.y = -0.7625;
    base.pose.orientation.w = 1.0;
    base_publisher->publish(base);
    pose_publisher->publish(message);
    executor.spin_some(5ms);
    std::this_thread::sleep_for(3ms);
  }

  const auto drain_deadline = std::chrono::steady_clock::now() + 1s;
  while (std::chrono::steady_clock::now() < drain_deadline) {
    executor.spin_some(10ms);
    std::this_thread::sleep_for(2ms);
  }

  EXPECT_EQ(packet_messages.load(), 3);
  EXPECT_EQ(command_messages.load(), 1);
  EXPECT_EQ(command_valid.load(), std::get<2>(GetParam()));
  EXPECT_TRUE(exact_source_stamps.load());
  {
    std::lock_guard<std::mutex> lock(packet_mutex);
    EXPECT_EQ(payload_hashes.size(), 1U);
    EXPECT_EQ(transmit_indices, (std::set<std::uint8_t>{0, 1, 2}));
  }

  executor.remove_node(io_node);
  executor.remove_node(planner);
  executor.remove_node(packetizer);
  base_publisher.reset();
  pose_publisher.reset();
  command_subscription.reset();
  packet_subscription.reset();
  io_node.reset();
  planner.reset();
  // The stage-3 audit records the actual path taken by the live packet subscriber.
  std::ifstream spin_audit(spin_audit_path);
  std::string header, data;
  EXPECT_TRUE(std::getline(spin_audit, header));
  EXPECT_TRUE(std::getline(spin_audit, data));
  std::istringstream names(header), values(data);
  std::string key, value;
  bool found = false;
  while (std::getline(names, key, ',') && std::getline(values, value, ',')) {
    if (key == "return_spin_v1_mode") {
      found = true;
      if (std::get<1>(GetParam())) EXPECT_TRUE(value == "1" || value == "2") << data;
      else EXPECT_EQ(value, "0");
    }
  }
  EXPECT_TRUE(found);
  std::filesystem::remove(spin_audit_path);
  std::filesystem::remove(spin_audit_path.string() + ".flight_packets.csv");
  packetizer.reset();
  rclcpp::shutdown();
}

INSTANTIATE_TEST_SUITE_P(FixedAndAdaptive, FlightPacketPipeline, ::testing::Combine(::testing::Bool(), ::testing::Bool(), ::testing::Bool()));

}  // namespace
}  // namespace hope_planner_cpp
