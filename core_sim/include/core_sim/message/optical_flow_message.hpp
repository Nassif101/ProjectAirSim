// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_MESSAGE_OPTICAL_FLOW_MESSAGE_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_MESSAGE_OPTICAL_FLOW_MESSAGE_HPP_

#include <string>

#include "core_sim/clock.hpp"
#include "core_sim/message/message.hpp"

namespace microsoft {
namespace projectairsim {

// How far the picture of an optical flow sensor has moved
class OpticalFlowMessage : public Message {
 public:
  // In the last `integration_time` seconds before `time_stamp`, the picture has
  // moved by `flow_x` to the right and by `flow_y` down, in rad. The quality is
  // 0 if the sensor could not follow it at all, and 255 at best.
  OpticalFlowMessage(TimeNano time_stamp, float integration_time, float flow_x,
                     float flow_y, int quality);

  // Nothing measured yet: the time is 0
  OpticalFlowMessage();

  ~OpticalFlowMessage() override;

  TimeNano GetTimeStamp() const;
  float GetIntegrationTime() const;
  float GetFlowX() const;
  float GetFlowY() const;
  int GetQuality() const;

  std::string Serialize() const override;

  void Deserialize(const std::string& buffer) override;

 private:
  class Impl;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_MESSAGE_OPTICAL_FLOW_MESSAGE_HPP_
