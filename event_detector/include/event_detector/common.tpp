// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

namespace event_detector {

template <typename T>
bool hasRosHeader(const T&) {
  return HasRosHeader<T>::value;
}

template <typename T>
HasRosHeader<T> getHasRosHeader(const T&) {
  return HasRosHeader<T>();
}

}  // namespace event_detector