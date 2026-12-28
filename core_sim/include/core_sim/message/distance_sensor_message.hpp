// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_MESSAGE_DISTANCE_SENSOR_MESSAGE_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_MESSAGE_DISTANCE_SENSOR_MESSAGE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/math_utils.hpp"
#include "core_sim/message/message.hpp"
#include "core_sim/physics_common_types.hpp"

namespace microsoft {
namespace projectairsim {

class DistanceSensorMessage : public Message {
 public:
  // The distance is in m, 0 if something is closer than the sensor can measure,
  // and infinite if nothing is there. The beam angle is in rad, from one edge
  // to the other.
  DistanceSensorMessage(TimeNano time_stamp_val, float current_distance,
                        Pose pose_val, float min_distance_val = 0.0f,
                        float max_distance_val = 0.0f,
                        float beam_angle_val = 0.0f);

  // Nothing measured yet: the time is 0, and the distance infinite
  DistanceSensorMessage();

  ~DistanceSensorMessage() override;

  TimeNano GetTimeStamp() const;

  const float GetCurrentDistance() const;

  const Pose GetPose() const;

  float GetMinDistance() const;

  float GetMaxDistance() const;

  float GetBeamAngle() const;

  std::string Serialize() const override;

  void Deserialize(const std::string& buffer) override;

 private:
  class Impl;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_MESSAGE_DISTANCE_SENSOR_MESSAGE_HPP_
