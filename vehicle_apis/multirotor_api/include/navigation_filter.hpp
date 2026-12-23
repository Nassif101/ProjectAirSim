// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_INCLUDE_NAVIGATION_FILTER_HPP_
#define MULTIROTOR_API_INCLUDE_NAVIGATION_FILTER_HPP_

#include <cstdint>
#include <deque>
#include <initializer_list>

#include "core_sim/clock.hpp"
#include "core_sim/physics_common_types.hpp"

namespace microsoft {
namespace projectairsim {

// Estimates where a robot is, how fast it moves, and which way it points, from
// what its sensors tell. The IMU carries the estimate on from reading to
// reading. Its small errors add up on the way, which the slower sensors
// correct. From these corrections the filter also learns the constant errors of
// the IMU and how far the heights of the barometer and of the GPS are off.
//
// It is an error-state Kalman filter with 17 states. Positions and speeds are
// along north, east and down.
class NavigationFilter {
 public:
  using Vector = Eigen::Vector3d;
  using Rotation = Eigen::Quaterniond;

  // How large the errors of the sensors are (standard deviations). A "walk" is
  // how far an error changes in one second.
  struct Errors {
    double acceleration_noise = 0.03;      // (m/s^2)/sqrt(Hz)
    double acceleration_bias = 0.02;       // m/s^2
    double acceleration_bias_walk = 1e-4;  // m/s^2
    double turn_rate_noise = 1e-3;         // (rad/s)/sqrt(Hz)
    double turn_rate_bias = 1e-3;          // rad/s
    double turn_rate_bias_walk = 1e-5;     // rad/s
    double gps_walk = 0.01;                // m, to the north and to the east
    double gps_height_drift = 0;           // m
    double gps_height_drift_time = 400;    // s, over which it changes
    double barometer_walk = 0.02;          // m
    double longest_delay = 0;  // s, the age of a measurement that comes in
  };

  struct State {
    Vector position = Vector::Zero();      // m
    Vector velocity = Vector::Zero();      // m/s
    Vector acceleration = Vector::Zero();  // m/s^2
    Rotation orientation = Rotation::Identity();
    Vector angular_velocity = Vector::Zero();  // rad/s, along its own axes
  };

  explicit NavigationFilter(const Errors& errors);

  // Begins at a known place
  void Start(TimeNano time, const State& state);

  // A reading of the IMU, which is the average since the last one. The force
  // for each kilogram (m/s^2) and the angular velocity (rad/s) are along the
  // robot's own axes.
  void AddMotion(TimeNano time, const Vector& specific_force,
                 const Vector& angular_velocity);

  // Something happened that the IMU has not felt
  void AddUnfeltMotion(const Vector& velocity_change, const Rotation& turn);

  // What the other sensors have measured at `time`, and the standard deviation
  // of their noise. Until the first position from the GPS, the filter stays
  // with the place where it has started. Heights are always seen from there.
  void AddGpsPosition(TimeNano time, double north, double east, double noise);
  void AddGpsHeight(TimeNano time, double down, double noise);
  void AddBarometerHeight(TimeNano time, double down, double noise);
  void AddVelocity(TimeNano time, const Vector& velocity, double noise);
  // How much further to the right the robot really faces, in rad
  void AddHeadingError(double heading_error, double noise);

  // The last reading of the IMU also tells what has happened since then
  State GetState(TimeNano now) const;

 private:
  static constexpr int kStates = 17;
  using StateVector = Eigen::Matrix<double, kStates, 1>;
  using StateMatrix = Eigen::Matrix<double, kStates, kStates>;

  // A state in the past, without the corrections. Those are added to all of
  // them alike, or the next measurements would correct the same error again.
  struct Past {
    TimeNano time;
    Vector position, velocity;
  };

  void Remember();
  Past GetPast(TimeNano time) const;
  // The uncertainty grows with the time since the last call
  void GrowUncertainty();
  // Something that is the sum of these states is off by `error`
  void Correct(std::initializer_list<int> states, double error, double noise);

  Errors errors_;
  TimeNano time_ = 0;  // of the last reading of the IMU
  State state_;
  Vector acceleration_bias_, turn_rate_bias_;
  double barometer_offset_ = 0, gps_height_offset_ = 0;
  bool has_gps_position_ = false;
  StateMatrix covariance_;  // of the errors of all these

  // What the IMU has told since the last GrowUncertainty()
  double new_time_ = 0;
  Vector new_force_;              // times seconds
  Eigen::Matrix3d new_rotation_;  // times seconds

  std::deque<Past> past_;  // oldest first
  Vector position_corrections_, velocity_corrections_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // MULTIROTOR_API_INCLUDE_NAVIGATION_FILTER_HPP_
