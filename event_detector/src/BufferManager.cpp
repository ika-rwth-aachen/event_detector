// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <sstream>
#include <stdexcept>

#include "event_detector/BufferManager.hpp"

namespace event_detector {

BufferManager::BufferManager() {
#define DATATYPE(TYPE, VAR) VAR.setBufferManager(this);
#include "event_detector/datatypes.macro"
#undef DATATYPE
}

void BufferManager::lockBuffers(const bool is_write) {
  std::unique_lock<std::mutex> lock(buffer_lock_mutex_);
  if (is_write) {
    buffer_lock_condition_variable_.wait(lock, [&] { return buffer_lock_n_threads_ >= 0; });
    buffer_lock_n_threads_++;
    RCLCPP_DEBUG(rclcpp::get_logger("event_detector"), "lockBuffers(is_write=true): buffer_lock_n_threads_ = %d -> %d",
                 buffer_lock_n_threads_ - 1, buffer_lock_n_threads_);
  } else {
    buffer_lock_condition_variable_.wait(lock, [&] { return buffer_lock_n_threads_ <= 0; });
    buffer_lock_n_threads_--;
    RCLCPP_DEBUG(rclcpp::get_logger("event_detector"), "lockBuffers(is_write=false): buffer_lock_n_threads_ = %d -> %d",
                 buffer_lock_n_threads_ + 1, buffer_lock_n_threads_);
  }
  lock.unlock();
}

void BufferManager::unlockBuffers(const bool is_write) {
  std::unique_lock<std::mutex> lock(buffer_lock_mutex_);
  if (is_write) {
    buffer_lock_n_threads_--;
    RCLCPP_DEBUG(rclcpp::get_logger("event_detector"),
                 "unlockBuffers(is_write=true): buffer_lock_n_threads_ = %d -> %d", buffer_lock_n_threads_ + 1,
                 buffer_lock_n_threads_);
  } else {
    buffer_lock_n_threads_++;
    RCLCPP_DEBUG(rclcpp::get_logger("event_detector"),
                 "unlockBuffers(is_write=false): buffer_lock_n_threads_ = %d -> %d", buffer_lock_n_threads_ - 1,
                 buffer_lock_n_threads_);
  }
  lock.unlock();
  buffer_lock_condition_variable_.notify_all();
}

std::string BufferManager::getInfo() const {
  std::stringstream ss;
  ss << std::endl << "Buffer state:" << std::endl;
#define DATATYPE(TYPE, VAR)                              \
  ss << std::string(2, ' ') << #VAR << ":" << std::endl; \
  ss << VAR.getInfo();
#include "event_detector/datatypes.macro"
#undef DATATYPE
  return ss.str();
}

}  // namespace event_detector