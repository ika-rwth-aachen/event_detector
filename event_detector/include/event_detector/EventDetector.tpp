// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

namespace event_detector {

template <typename T>
void EventDetector::insertPassthrough(const std::shared_ptr<const T>& sample,
                                      const std::string& client_id,
                                      const std::string& topic,
                                      std::optional<rclcpp::Time> stamp_override) {
  std::shared_lock lock{reconfigure_mutex_};

  rclcpp::Time stamp = stamp_override.value_or(this->getSampleStamp(*sample));

#define DATATYPE(TYPE, VAR)                                       \
  if constexpr (std::is_same_v<T, TYPE>) {                        \
    buffer_manager_->VAR.insert(sample, stamp, client_id, topic); \
  }
#include "event_detector/datatypes.macro"
#undef DATATYPE
}

template <typename T>
rclcpp::Time EventDetector::getSampleStamp(const T& sample) {
  if constexpr (HasRosHeader<T>::value) {
    if (buffer_config_.use_msg_stamp) return sample.header.stamp;
  }
  return this->now();
}

}  // namespace event_detector
