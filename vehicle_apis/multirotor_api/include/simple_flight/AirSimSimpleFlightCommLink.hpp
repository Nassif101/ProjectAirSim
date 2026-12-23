// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_SIMPLE_FLIGHT_AIRSIMSIMPLEFLIGHTCOMMLINK_HPP_
#define MULTIROTOR_API_SIMPLE_FLIGHT_AIRSIMSIMPLEFLIGHTCOMMLINK_HPP_

#include <exception>
#include <mutex>
#include <vector>

#include "firmware/SimpleFlightCommonUtils.hpp"
#include "firmware/interfaces/ICommLink.hpp"

namespace microsoft {
namespace projectairsim {

// Collects messages. API calls write them on other threads than Update() does.
class AirSimSimpleFlightCommLink : public simple_flight::ICommLink {
 public:  // derived class specific methods
  void GetStatusMessages(std::vector<std::string>& messages) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (messages_.size() > 0) {
      messages.insert(messages.end(), messages_.begin(), messages_.end());
      messages_.clear();
    }
  }

 public:  // implement CommLink interface
  virtual void Reset() {
    simple_flight::ICommLink::Reset();
    std::lock_guard<std::mutex> lock(mutex_);
    messages_.clear();
  }

  virtual void Update() { simple_flight::ICommLink::Update(); }

  virtual void Log(const std::string& message,
                   int32_t log_level = ICommLink::kLogLevelInfo) {
    unused_simpleflight(log_level);
    // if (log_level > 0)
    //    Utils::DebugBreak();
    std::lock_guard<std::mutex> lock(mutex_);
    messages_.push_back(std::string(message));
  }

 private:
  std::mutex mutex_;
  std::vector<std::string> messages_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // MULTIROTOR_API_SIMPLE_FLIGHT_AIRSIMSIMPLEFLIGHTCOMMLINK_HPP_