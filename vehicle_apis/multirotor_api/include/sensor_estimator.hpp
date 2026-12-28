// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_INCLUDE_SENSOR_ESTIMATOR_HPP_
#define MULTIROTOR_API_INCLUDE_SENSOR_ESTIMATOR_HPP_

#include <atomic>

#include "core_sim/actor/robot.hpp"
#include "core_sim/earth_utils.hpp"
#include "core_sim/physics_common_types.hpp"
#include "core_sim/sensors/barometer.hpp"
#include "core_sim/sensors/gps.hpp"
#include "core_sim/sensors/imu.hpp"
#include "core_sim/sensors/magnetometer.hpp"
#include "navigation_filter.hpp"

namespace microsoft {
namespace projectairsim {

// Works out the state of a robot from the readings of its own sensors, for a
// controller that shall not know the truth. It needs an IMU and a GPS. The
// height comes from the barometer too, if there is one, and the heading from
// the magnetometer instead of the IMU.
class SensorEstimator {
 public:
  // Throws an Error if the robot does not have the sensors that it needs
  explicit SensorEstimator(const Robot& robot);

  // Begins at the true state
  void Start(const Kinematics& truth);

  // Takes in what the sensors tell in this step. The truth is only needed for
  // what real sensors feel but the simulated ones miss, see AddUnfeltMotion()
  // and NoticeRest().
  void Update(const Kinematics& truth);

  const Kinematics& GetKinematics() const { return estimate_; }

  // False until the GPS knows where the robot is
  bool IsReady() const { return is_ready_; }

 private:
  NavigationFilter::Errors GetErrors() const;
  void AddUnfeltMotion(const Kinematics& truth);
  void ReadImu();
  void SmoothTurnRate(const NavigationFilter::Vector& turn_rate, double dt);
  void ReadGps();
  void ReadBarometer();
  void ReadMagnetometer();
  void NoticeRest(const Kinematics& truth);
  void WriteEstimate(bool jumps);

  const Robot& robot_;
  const Imu* imu_ = nullptr;
  const Gps* gps_ = nullptr;
  const Barometer* barometer_ = nullptr;        // Can be missing
  const Magnetometer* magnetometer_ = nullptr;  // Can be missing

  NavigationFilter filter_;
  NavigationFilter::State state_;       // The filter's, but without its jumps
  NavigationFilter::Vector turn_rate_;  // Smoothed, rad/s
  NavigationFilter::Vector turn_rate_change_;  // rad/s^2
  Kinematics estimate_;
  std::atomic<bool> is_ready_{false};  // Other threads ask for it

  TimeNano start_time_ = 0;
  TimeNano now_ = 0, step_ = 0;  // The time of this step, and its length
  Kinematics last_truth_;
  TimeNano moved_at_ = 0;
  // When each sensor told something last
  TimeNano last_imu_time_ = -1, last_gps_time_ = -1;
  TimeNano last_barometer_time_ = 0, last_magnetometer_time_ = 0;
  TimeNano last_turn_time_ = 0;  // When the last turn rate was measured
  double magnetic_heading_ = 0;  // Where the magnetic field points to, rad
  double compass_noise_ = 0;     // rad
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // MULTIROTOR_API_INCLUDE_SENSOR_ESTIMATOR_HPP_
