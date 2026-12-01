// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <sstream>

namespace event_detector {
template <typename T>
bool AnalysisRule::loadRuleParameter(const std::string& parameter_name, T& out_value, const T& default_value) {
  return ed_->get_parameter_or("rule_params." + this->getRuleName() + ".parameters." + parameter_name, out_value,
                               default_value);
}

}  // namespace event_detector
