// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_INCLUDE_SENSOR_ESTIMATOR_HPP_
#define MULTIROTOR_API_INCLUDE_SENSOR_ESTIMATOR_HPP_

#include <atomic>
#include <deque>
#include <mutex>
#include <optional>
#include <vector>

#include "core_sim/actor/robot.hpp"
#include "core_sim/earth_utils.hpp"
#include "core_sim/physics_common_types.hpp"
#include "core_sim/sensors/barometer.hpp"
#include "core_sim/sensors/distance_sensor.hpp"
#include "core_sim/sensors/gps.hpp"
#include "core_sim/sensors/imu.hpp"
#include "core_sim/sensors/magnetometer.hpp"
#include "core_sim/sensors/optical_flow_sensor.hpp"
#include "navigation_filter.hpp"

namespace microsoft {
namespace projectairsim {

// Works out the state of a robot from the readings of its own sensors, for a
// controller that shall not know the truth. It needs an IMU, and something that
// tells the position: a GPS, another program that finds out where the robot is,
// or an optical flow sensor. With optical flow it counts how far it has moved
// since the start. That needs a distance sensor, too, and both have to look
// down. If there are two such sensors, they also help the GPS or the program.
// The height comes from the barometer too, if there is one, and the heading
// from the magnetometer instead of the IMU, unless the other program tells the
// heading.
class SensorEstimator {
 public:
  enum class PositionSource { kGps, kExternal, kOpticalFlow };

  // Where the robot was according to another program, such as a SLAM
  struct ExternalPosition {
    TimeNano time;
    std::vector<double> position;   // m to the north and east, maybe also down
    std::optional<double> heading;  // rad to the right of north
    double position_noise = 0.1;    // m, the standard deviation
    double heading_noise = 0.1;     // rad
  };

  // Throws an Error if the robot does not have the sensors that it needs
  SensorEstimator(const Robot& robot, PositionSource source);

  // Begins at the true state
  void Start(const Kinematics& truth);

  // Takes in what the sensors tell in this step. The truth is only needed for
  // what real sensors feel but the simulated ones miss, see AddUnfeltMotion()
  // and NoticeRest().
  void Update(const Kinematics& truth);

  // Takes it in with the next Update(). Returns false if it is too old. Another
  // thread may call this. Throws an Error if the time is in the future.
  bool AddExternalPosition(const ExternalPosition& position);

  const Kinematics& GetKinematics() const { return estimate_; }

  // False until something has told the position. For optical flow that is the
  // start, as soon as its sensors work. Also false while the speed is unknown.
  bool IsReady() const { return is_ready_ && knows_speed_; }

  // False if nothing has told for some seconds how the robot moves. A
  // controller should keep it level then.
  bool KnowsSpeed() const { return knows_speed_; }

 private:
  NavigationFilter::Errors GetErrors() const;
  void AddUnfeltMotion(const Kinematics& truth);
  void ReadImu();
  void SmoothTurnRate(const NavigationFilter::Vector& turn_rate, double dt);
  void ReadGps();
  void ReadExternalPositions();
  void ReadBarometer();
  void ReadMagnetometer();
  void ReadDistance();
  void ReadFlow();
  void NoticeRest(const Kinematics& truth);
  void WriteEstimate(bool jumps);

  const Robot& robot_;
  const PositionSource source_;
  const Imu* imu_ = nullptr;
  const Gps* gps_ = nullptr;  // Missing if another program tells the position
  const Barometer* barometer_ = nullptr;        // Can be missing
  const Magnetometer* magnetometer_ = nullptr;  // Can be missing
  // Both look down. If one is missing, the other one is not used.
  const OpticalFlowSensor* flow_ = nullptr;
  const DistanceSensor* distance_ = nullptr;

  NavigationFilter filter_;
  NavigationFilter::State state_;       // The filter's, but without its jumps
  NavigationFilter::Vector turn_rate_;  // Smoothed, rad/s
  NavigationFilter::Vector turn_rate_change_;  // rad/s^2
  Kinematics estimate_;
  std::atomic<bool> is_ready_{false};  // Other threads ask for these two
  std::atomic<bool> knows_speed_{true};

  std::mutex external_lock_;                          // for these two
  std::vector<ExternalPosition> external_positions_;  // The new ones
  // Then it is that on the map of the other program, which can be turned
  bool is_told_heading_ = false;
  TimeNano start_time_ = 0;

  std::deque<OpticalFlowMessage> flows_;  // They wait for the IMU

  TimeNano now_ = 0, step_ = 0;  // The time of this step, and its length
  Kinematics last_truth_;
  TimeNano moved_at_ = 0;
  // When each sensor told something last
  TimeNano last_imu_time_ = -1, last_gps_time_ = -1;
  TimeNano last_barometer_time_ = 0, last_magnetometer_time_ = 0;
  TimeNano last_distance_time_ = 0, last_flow_time_ = 0;
  TimeNano last_turn_time_ = 0;  // When the last turn rate was measured
  double magnetic_heading_ = 0;  // Where the magnetic field points to, rad
  double compass_noise_ = 0;     // rad
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // MULTIROTOR_API_INCLUDE_SENSOR_ESTIMATOR_HPP_
