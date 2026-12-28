// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_SENSORS_DISTANCE_METER_HPP_
#define CORE_SIM_SRC_SENSORS_DISTANCE_METER_HPP_

#include <Eigen/Geometry>
#include <string>
#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/message/distance_sensor_message.hpp"
#include "core_sim/rays/moving_place.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/sensors/distance_sensor.hpp"
#include "core_sim/sensors/noise_model_utils.hpp"
#include "sensors/laser_echoes.hpp"

namespace microsoft {
namespace projectairsim {

// Measures how far away the nearest thing is in the direction of its x axis
class DistanceMeter {
 public:
  // `path` is the full name of the sensor. It doesn't see the thing that is
  // called `robot`.
  DistanceMeter(const DistanceSensorSettings& settings, const std::string& path,
                const std::string& robot);

  // Everything that it measures after `start` until `end`, while its robot goes
  // this way
  std::vector<DistanceSensorMessage> Measure(TimeNano start, TimeNano end,
                                             const MovingPlace& robot,
                                             Surroundings* surroundings);

 private:
  // What the rays of a measurement tell: 0 if something is too close, and
  // infinite if nothing is there
  float GetDistance(const std::vector<Ray>& rays,
                    const std::vector<RayHit>& hits, size_t measurement);

  DistanceSensorSettings settings_;
  TimeNano interval_ = 0;  // ns, between two measurements, 0: once every step
  std::vector<Eigen::Vector3d> directions_;  // of its rays, in its own frame
  Eigen::Isometry3d origin_ = Eigen::Isometry3d::Identity();  // on the robot
  LaserEchoes echoes_;
  HiddenThings hidden_;
  SensorNoise noise_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_SENSORS_DISTANCE_METER_HPP_
