// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include "event_detector/AnalysisRule.hpp"
#include "event_detector/EventDetector.hpp"

namespace event_detector {

AnalysisRule::AnalysisRule() {}

void AnalysisRule::initialize(EventDetector* ed, std::shared_ptr<BufferManager> buffer) {
  ed_ = ed;
  buffer_ = buffer;

  this->onInitialize();
}

rclcpp::Parameter AnalysisRule::loadRuleParameter(const std::string& parameter_name) {
  return ed_->get_parameter("rule_params." + this->getRuleName() + ".parameters." + parameter_name);
}

}  // namespace event_detector