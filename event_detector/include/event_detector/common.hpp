// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cctype>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>

#include "event_detector/datatypes.hpp"

namespace event_detector {

// constants
const std::string kTransformationTopic = "/tf";               ///< topic for dynamic transforms
const std::string kStaticTransformationTopic = "/tf_static";  ///< topic for static transforms

/**
 * @brief Struct wrapping an object with a timestamp.
 *
 * @tparam  T  object datatype
 */
template <typename T>
struct Stamped {
  rclcpp::Time stamp;            ///< timestamp
  std::shared_ptr<const T> msg;  ///< ROS message
};

// convenience data structure typedefs
template <typename T>
using string_map = std::unordered_map<std::string, T>;
template <typename T>
using string_map_2d = std::unordered_map<std::string, string_map<T>>;

/**
 * @brief Struct containing all data topics from a connected client
 */
struct ClientConnection {
  std::string id;                     ///< client ID
  std::string name;                   ///< client name
  std::string base_frame;             ///< name of base frame
  std::string tf_prefix;              ///< prefix of frames
  bool buffer_all_tf = false;         ///< whether to store the full /tf topic for this client
  bool buffer_all_tf_static = false;  ///< whether to store the full /tf_static topic for this client
#define DATATYPE(TYPE, VAR) \
  std::vector<std::tuple<std::string, double, int>> VAR;  ///< TYPE topics with buffer time and subscriber queue size
#include "event_detector/datatypes.macro"
#undef DATATYPE
};

// definitions for distinguishing between ROS messages with/without header
// based on SFINAE (https://fekir.info/post/detect-member-variables/)
using HasRosHeaderNo = std::false_type;
using HasRosHeaderYes = std::true_type;

template <typename T, typename = std_msgs::msg::Header>
struct HasRosHeader : HasRosHeaderNo {};

template <typename T>
struct HasRosHeader<T, decltype(T::header)> : HasRosHeaderYes {};

/**
 * @brief Checks whether a ROS message has a `header` member of type `std_msgs::msg::Header`.
 *
 * @tparam  T  ROS message type
 *
 * @return  true if the message has a ROS header, false otherwise
 */
template <typename T>
bool hasRosHeader(const T&);

/**
 * @brief Returns a tag object indicating whether a ROS message has a `header` member of type `std_msgs::msg::Header`.
 *
 * Used for tag dispatching between overloads for ROS messages with and without header.
 *
 * @tparam  T  ROS message type
 *
 * @return  tag object derived from `HasRosHeaderYes` if the message has a ROS header, from `HasRosHeaderNo` otherwise
 */
template <typename T>
HasRosHeader<T> getHasRosHeader(const T&);

}  // namespace event_detector

#include "event_detector/common.tpp"