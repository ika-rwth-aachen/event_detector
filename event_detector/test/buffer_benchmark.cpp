// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <random>

#include <benchmark/benchmark.h>
#include <rosbag2_cpp/reader.hpp>

#include "event_detector/BufferManager.hpp"

/**
 * @brief Reads the sample point cloud from the test rosbag.
 *
 * @return  sample point cloud message
 */
sensor_msgs::msg::PointCloud2 readSamplePointcloud() {
  rclcpp::get_logger("rosbag2_storage").set_level(rclcpp::Logger::Level::Fatal);
  rosbag2_cpp::Reader reader;
  rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serialization;
  reader.open("/docker-ros/ws/src/target/event_detector/test/sample_pointcloud");

  // openend sample file has exactly 1 message
  auto msg = reader.read_next();
  rclcpp::SerializedMessage serialized_msg(*msg->serialized_data);
  sensor_msgs::msg::PointCloud2 deserialized_msg;
  serialization.deserialize_message(&serialized_msg, &deserialized_msg);

  return deserialized_msg;
}

/**
 * @brief Benchmarks inserting point clouds into an empty buffer.
 *
 * @param   state  benchmark state, `state.range(0)` is the number of inserted messages
 */
static void insert_pointclouds(benchmark::State& state) {
  sensor_msgs::msg::PointCloud2 msg = readSamplePointcloud();

  std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> messages;
  for (int i = 0; i < state.range(0); ++i) {
    msg.header.stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    messages.push_back(std::make_shared<sensor_msgs::msg::PointCloud2>(msg));
  }

  for (auto _ : state) {
    event_detector::BufferManager manager;

    event_detector::ClientConnection conn1;
    conn1.id = "client";
    conn1.sensor_msgs__PointCloud2.push_back({"topic", 30.0, 100});
    manager.sensor_msgs__PointCloud2.update({conn1});

    for (auto& m : messages) {
      manager.sensor_msgs__PointCloud2.insert(m, m->header.stamp, "client", "topic");
    }
  }
}

/**
 * @brief Benchmarks inserting poses into an empty buffer.
 *
 * @param   state  benchmark state, `state.range(0)` is the number of inserted messages
 */
static void insert_poses(benchmark::State& state) {
  std::vector<geometry_msgs::msg::PoseStamped::SharedPtr> messages;
  for (int i = 0; i < state.range(0); ++i) {
    messages.push_back(std::make_shared<geometry_msgs::msg::PoseStamped>());
    messages.back()->header.stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
  }

  for (auto _ : state) {
    event_detector::BufferManager manager;

    event_detector::ClientConnection conn1;
    conn1.id = "client";
    conn1.geometry_msgs__PoseStamped.push_back({"topic", 30.0, 100});
    manager.geometry_msgs__PoseStamped.update({conn1});

    for (auto& m : messages) {
      manager.geometry_msgs__PoseStamped.insert(m, m->header.stamp, "client", "topic");
    }
  }
}

/**
 * @brief Benchmarks retrieving the latest poses from a buffer filled with 30 seconds of 100 Hz data.
 *
 * @param   state  benchmark state, `state.range(0)` is the number of retrieved messages
 */
static void retrieve_poses_from_buffer(benchmark::State& state) {
  // 30 seconds of data with 100 Hz
  event_detector::BufferManager manager;
  event_detector::ClientConnection conn1;
  conn1.id = "client";
  conn1.geometry_msgs__PoseStamped.push_back({"topic", 30.0, 100});
  manager.geometry_msgs__PoseStamped.update({conn1});
  for (int i = 0; i < 3000; ++i) {
    auto msg = std::make_shared<geometry_msgs::msg::PoseStamped>();
    msg->header.stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    manager.geometry_msgs__PoseStamped.insert(msg, msg->header.stamp, "client", "topic");
  }

  for (auto _ : state) {
    benchmark::DoNotOptimize(manager.geometry_msgs__PoseStamped.get(state.range(0), "", ""));
  }
}

/**
 * @brief Benchmarks retrieving the latest point clouds from a buffer filled with 30 seconds of 10 Hz data.
 *
 * @param   state  benchmark state, `state.range(0)` is the number of retrieved messages
 */
static void retrieve_pointclouds_from_buffer(benchmark::State& state) {
  sensor_msgs::msg::PointCloud2 pcl = readSamplePointcloud();

  // 30 seconds of data with 10 Hz
  event_detector::BufferManager manager;
  event_detector::ClientConnection conn1;
  conn1.id = "client";
  conn1.sensor_msgs__PointCloud2.push_back({"topic", 30.0, 100});
  manager.sensor_msgs__PointCloud2.update({conn1});
  for (int i = 0; i < 300; ++i) {
    auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>(pcl);
    msg->header.stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    manager.sensor_msgs__PointCloud2.insert(msg, msg->header.stamp, "client", "topic");
  }

  for (auto _ : state) {
    benchmark::DoNotOptimize(manager.sensor_msgs__PointCloud2.get(state.range(0), "", ""));
  }
}

/// @brief Registers insert_poses() for 1 to 1024 messages in powers of two.
BENCHMARK(insert_poses)->RangeMultiplier(2)->Range(1, 1 << 10);
/// @brief Registers insert_pointclouds() for 1 to 1024 messages in powers of two.
BENCHMARK(insert_pointclouds)->RangeMultiplier(2)->Range(1, 1 << 10);
/// @brief Registers retrieve_pointclouds_from_buffer() for 1 to 1024 messages in powers of two.
BENCHMARK(retrieve_pointclouds_from_buffer)->RangeMultiplier(2)->Range(1, 1 << 10);
/// @brief Registers retrieve_poses_from_buffer() for 1 to 1024 messages in powers of two.
BENCHMARK(retrieve_poses_from_buffer)->RangeMultiplier(2)->Range(1, 1 << 10);

/**
 * @brief Initializes ROS and runs all registered benchmarks.
 *
 * @param   argc  number of command line arguments
 * @param   argv  command line arguments
 *
 * @return  0 on completion
 */
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);  // to use rclcpp::Clock
  ::benchmark::Initialize(&argc, argv);
  ::benchmark::RunSpecifiedBenchmarks();
}