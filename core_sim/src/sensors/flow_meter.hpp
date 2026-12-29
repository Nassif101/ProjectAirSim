// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_SENSORS_FLOW_METER_HPP_
#define CORE_SIM_SRC_SENSORS_FLOW_METER_HPP_

#include <Eigen/Geometry>
#include <string>
#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/message/optical_flow_message.hpp"
#include "core_sim/rays/moving_place.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/sensors/noise_model_utils.hpp"
#include "core_sim/sensors/optical_flow_sensor.hpp"

namespace microsoft {
namespace projectairsim {

// Measures how far the picture of an optical flow sensor moves
class FlowMeter {
 public:
  // `path` is the full name of the sensor. It doesn't see the thing that is
  // called `robot`.
  FlowMeter(const OpticalFlowSettings& settings, const std::string& path,
            const std::string& robot);

  // Everything that it measures after `start` until `end`, while its robot goes
  // this way. It adds up what has moved since its last measurement, so it has
  // to know about every step.
  std::vector<OpticalFlowMessage> Measure(TimeNano start, TimeNano end,
                                          const MovingPlace& robot,
                                          Surroundings* surroundings);

 private:
  // A part of a step. Meanwhile, the sensor gets from one place to another one,
  // and everything that moves gets on by this share of its way in the step.
  struct Part {
    TimeNano end;
    double duration;  // s
    double share;
    Eigen::Isometry3d from, to;
  };

  // `hits` are the ends of all its rays at the end of this part
  void AddUp(const Part& part, const RayHit* hits);
  // Tells what has added up, and starts again with nothing
  OpticalFlowMessage Finish(TimeNano time);

  OpticalFlowSettings settings_;
  TimeNano interval_ = 0;  // ns, between two measurements, 0: once every step
  std::vector<Eigen::Vector3d> directions_;  // of its rays, in its own frame
  Eigen::Isometry3d origin_ = Eigen::Isometry3d::Identity();  // on the robot
  HiddenThings hidden_;
  SensorNoise noise_;

  // Since the last measurement
  double duration_ = 0.0;                           // s
  double seen_ = 0.0;                               // s, see Finish()
  Eigen::Vector2d flow_ = Eigen::Vector2d::Zero();  // rad, right and down
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_SENSORS_FLOW_METER_HPP_
