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
// It is an error-state Kalman filter with 18 states. Positions and speeds are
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
    double ground_walk = 0.1;              // m, after flying one meter instead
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

  // False if nothing has told for some seconds how the robot moves sideways.
  // Until something does again, the filter takes it that the robot hardly
  // moves. That is good enough to know how far one leans that keeps level.
  bool KnowsSpeed() const;

  // A reading of the IMU, which is the average since the last one. The force
  // for each kilogram (m/s^2) and the angular velocity (rad/s) are along the
  // robot's own axes.
  void AddMotion(TimeNano time, const Vector& specific_force,
                 const Vector& angular_velocity);

  // Something happened that the IMU has not felt
  void AddUnfeltMotion(const Vector& velocity_change, const Rotation& turn);

  // What the other sensors have measured at `time`, and the standard deviation
  // of their noise. Until the first position, the filter stays with the place
  // where it has started. The GPS and the barometer only tell how the height
  // changes. AddHeight() is for something that knows it, and from then on
  // counts instead of the height of the start.
  void AddPosition(TimeNano time, double north, double east, double noise);
  void AddHeight(TimeNano time, double down, double noise);
  void AddGpsHeight(TimeNano time, double down, double noise);
  void AddBarometerHeight(TimeNano time, double down, double noise);
  void AddVelocity(TimeNano time, const Vector& velocity, double noise);
  // Where the robot faced at `time`, in rad to the right of north. The first
  // one counts instead of the heading at the start.
  void AddHeading(TimeNano time, double heading, double noise);
  // How much further to the right the robot really faces now, in rad
  void AddHeadingError(double heading_error, double noise);

  // Where a sensor is on the robot. It looks along its X axis. On its picture,
  // Y is to the right and Z downwards.
  using Mount = Eigen::Isometry3d;

  // How far away the nearest ground is, in m, for a sensor that looks down. Its
  // beam reaches `half_beam` rad to all sides. This tells how high the robot is
  // above the ground, but also how high the ground is.
  void AddDistance(TimeNano time, const Mount& sensor, double half_beam,
                   double distance, double noise);
  // How far the picture of a camera that looks down has moved to the right and
  // downwards from `start` to `end`, in rad. The noise is in rad/s. Together
  // with the height above the ground this tells how fast the robot is, so it
  // has no effect before the first distance.
  void AddFlow(TimeNano start, TimeNano end, const Mount& camera,
               const Eigen::Vector2d& flow, double noise);

  // The last reading of the IMU also tells what has happened since then
  State GetState(TimeNano now) const;

 private:
  static constexpr int kStates = 18;
  using StateVector = Eigen::Matrix<double, kStates, 1>;
  using StateMatrix = Eigen::Matrix<double, kStates, kStates>;

  // A state in the past, without the corrections. Those are added to all of
  // them alike, or the next measurements would correct the same error again.
  struct Past {
    TimeNano time;
    Vector position, velocity;
    Rotation orientation;
  };

  void Remember();
  Past GetPast(TimeNano time) const;
  // The same as well as it is known now, with the corrections
  Past LookBack(TimeNano time) const;
  // The uncertainty grows with the time since the last call
  void GrowUncertainty();
  // From now on this state can be anything, about so far from where it is
  void Forget(int state, double uncertainty);
  // The height above the ground is the sum of all states times these weights
  static StateVector GetHeightWeights();
  // Something tells how the robot moves sideways
  void NoticeSpeed();
  void GuessSpeed();

  // What a measurement may correct while the speed is unknown. Otherwise the
  // filter would take the noise of a barometer or a compass for a sign that the
  // robot moves sideways, and correct that by many meters.
  enum class About { kEverything, kHeight, kHeading };
  static StateVector GetStates(About about);
  // Something that is the sum of these states is off by `error`
  void Correct(std::initializer_list<int> states, double error, double noise,
               About about = About::kEverything);
  // The same for the sum of all states times their weights
  void Correct(const StateVector& weights, double error, double noise,
               About about = About::kEverything);
  double GetVariance(const StateVector& weights) const;
  // `shared` is the covariance of such a sum with each state
  void Apply(const StateVector& shared, double variance, double error,
             About about);

  Errors errors_;
  TimeNano time_ = 0;  // of the last reading of the IMU
  State state_;
  Vector acceleration_bias_, turn_rate_bias_;
  double barometer_offset_ = 0, gps_height_offset_ = 0;
  double ground_ = 0;  // how far down it is, in m
  bool has_position_ = false, has_height_ = false, has_heading_ = false;
  // When something has last told the speed, and when it was last guessed
  TimeNano speed_time_ = 0, guess_time_ = 0;
  StateMatrix covariance_;  // of the errors of all these

  // What the IMU has told since the last GrowUncertainty()
  double new_time_ = 0;
  Vector new_force_;              // times seconds
  Eigen::Matrix3d new_rotation_;  // times seconds

  std::deque<Past> past_;  // oldest first
  Vector position_corrections_, velocity_corrections_;
  Rotation turn_corrections_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // MULTIROTOR_API_INCLUDE_NAVIGATION_FILTER_HPP_
