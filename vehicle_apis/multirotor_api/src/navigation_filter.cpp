// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "navigation_filter.hpp"

#include <cmath>

#include "core_sim/earth_utils.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Vector = NavigationFilter::Vector;
using Rotation = NavigationFilter::Rotation;

// Where the errors of the states are in the vectors and matrices
constexpr int kTurn = 0;  // From the estimated orientation to the real one
constexpr int kVelocity = 3;
constexpr int kPosition = 6;
constexpr int kTurnRateBias = 9;
constexpr int kAccelerationBias = 12;
constexpr int kBarometerOffset = 15;
constexpr int kGpsHeightOffset = 16;

// How well the start is known
constexpr double kTiltAtStart = 0.01;      // rad
constexpr double kHeadingAtStart = 0.02;   // rad
constexpr double kVelocityAtStart = 0.05;  // m/s
constexpr double kPositionAtStart = 0.01;  // m
constexpr double kUnknown = 1000;          // m

constexpr double kUnknownHeading = M_PI;  // rad

// The uncertainty does not have to grow in every step
constexpr double kGrowthInterval = 0.01;  // s

Rotation ToRotation(const Vector& turn) {
  const double angle = turn.norm();
  if (angle == 0) return Rotation::Identity();
  return Rotation(Eigen::AngleAxisd(angle, turn / angle));
}

double Square(double value) { return value * value; }

double GetHeading(const Rotation& rotation) {
  const Vector ahead = rotation * Vector::UnitX();
  return std::atan2(ahead.y(), ahead.x());
}

// a.cross(b) = GetCrossMatrix(a) * b
Eigen::Matrix3d GetCrossMatrix(const Vector& a) {
  Eigen::Matrix3d matrix;
  matrix << 0, -a.z(), a.y(), a.z(), 0, -a.x(), -a.y(), a.x(), 0;
  return matrix;
}

}  // namespace

NavigationFilter::NavigationFilter(const Errors& errors) : errors_(errors) {
  Start(0, State());
}

void NavigationFilter::Start(TimeNano time, const State& state) {
  time_ = time;
  state_ = state;
  acceleration_bias_.setZero();
  turn_rate_bias_.setZero();
  barometer_offset_ = gps_height_offset_ = 0;
  has_position_ = has_height_ = has_heading_ = false;

  StateVector uncertainty;
  uncertainty << kTiltAtStart, kTiltAtStart, kHeadingAtStart,
      Vector::Constant(kVelocityAtStart), Vector::Constant(kPositionAtStart),
      Vector::Constant(errors_.turn_rate_bias),
      Vector::Constant(errors_.acceleration_bias), kUnknown,
      errors_.gps_height_drift;
  covariance_ = uncertainty.cwiseAbs2().asDiagonal();

  new_time_ = 0;
  new_force_.setZero();
  new_rotation_.setZero();

  position_corrections_.setZero();
  velocity_corrections_.setZero();
  heading_corrections_ = 0;
  past_.clear();
  Remember();
}

void NavigationFilter::AddMotion(TimeNano time, const Vector& specific_force,
                                 const Vector& angular_velocity) {
  const double dt = (time - time_) * 1e-9;
  if (dt <= 0) return;
  time_ = time;

  // The robot turns meanwhile, so the force points on average where it does in
  // the middle of this time
  state_.angular_velocity = angular_velocity - turn_rate_bias_;
  const Rotation half_turn = ToRotation(state_.angular_velocity * dt / 2);
  const Rotation middle = state_.orientation * half_turn;
  const Vector force = middle * (specific_force - acceleration_bias_);
  state_.acceleration = force + Vector(0, 0, EarthUtils::kGravity);
  state_.position += (state_.velocity + state_.acceleration * dt / 2) * dt;
  state_.velocity += state_.acceleration * dt;
  state_.orientation = (middle * half_turn).normalized();
  Remember();

  new_time_ += dt;
  new_force_ += force * dt;
  new_rotation_ += middle.toRotationMatrix() * dt;
  if (new_time_ >= kGrowthInterval) GrowUncertainty();
}

void NavigationFilter::AddUnfeltMotion(const Vector& velocity_change,
                                       const Rotation& turn) {
  state_.velocity += velocity_change;
  state_.orientation = (state_.orientation * turn).normalized();
  if (past_.back().time == time_) past_.pop_back();
  Remember();
}

void NavigationFilter::AddPosition(TimeNano time, double north, double east,
                                   double noise) {
  if (!has_position_) {
    has_position_ = true;
    Forget(kPosition, kUnknown);
    Forget(kPosition + 1, kUnknown);
  }
  const Vector past = GetPast(time).position;
  Correct({kPosition}, north - past.x() - position_corrections_.x(), noise);
  Correct({kPosition + 1}, east - past.y() - position_corrections_.y(), noise);
}

void NavigationFilter::AddHeight(TimeNano time, double down, double noise) {
  if (!has_height_) {
    has_height_ = true;
    Forget(kPosition + 2, kUnknown);
    Forget(kBarometerOffset, kUnknown);  // It was relative to the old height
  }
  const double past = GetPast(time).position.z() + position_corrections_.z();
  Correct({kPosition + 2}, down - past, noise);
}

void NavigationFilter::AddGpsHeight(TimeNano time, double down, double noise) {
  const double past = GetPast(time).position.z() + position_corrections_.z();
  Correct({kPosition + 2, kGpsHeightOffset}, down - past - gps_height_offset_,
          noise);
}

void NavigationFilter::AddBarometerHeight(TimeNano time, double down,
                                          double noise) {
  const double past = GetPast(time).position.z() + position_corrections_.z();
  Correct({kPosition + 2, kBarometerOffset}, down - past - barometer_offset_,
          noise);
}

void NavigationFilter::AddVelocity(TimeNano time, const Vector& velocity,
                                   double noise) {
  const Vector past = GetPast(time).velocity;
  for (int axis = 0; axis < 3; ++axis)
    Correct({kVelocity + axis},
            velocity[axis] - past[axis] - velocity_corrections_[axis], noise);
}

void NavigationFilter::AddHeading(TimeNano time, double heading, double noise) {
  if (!has_heading_) {
    has_heading_ = true;
    Forget(kTurn + 2, kUnknownHeading);
  }
  const double past = GetPast(time).heading + heading_corrections_;
  AddHeadingError(std::remainder(heading - past, 2 * M_PI), noise);
}

void NavigationFilter::AddHeadingError(double heading_error, double noise) {
  Correct({kTurn + 2}, heading_error, noise);
}

NavigationFilter::State NavigationFilter::GetState(TimeNano now) const {
  const double dt = (now - time_) * 1e-9;
  State state = state_;
  if (dt <= 0) return state;
  state.position += (state.velocity + state.acceleration * dt / 2) * dt;
  state.velocity += state.acceleration * dt;
  state.orientation =
      (state.orientation * ToRotation(state.angular_velocity * dt))
          .normalized();
  return state;
}

void NavigationFilter::Remember() {
  past_.push_back({time_, state_.position - position_corrections_,
                   state_.velocity - velocity_corrections_,
                   GetHeading(state_.orientation) - heading_corrections_});
  // One of them has to be as old as the oldest measurement
  const TimeNano oldest = time_ - std::llround(errors_.longest_delay * 1e9);
  while (past_.size() > 1 && past_[1].time <= oldest) past_.pop_front();
}

NavigationFilter::Past NavigationFilter::GetPast(TimeNano time) const {
  if (time >= time_) {
    const State state = GetState(time);
    return {time, state.position - position_corrections_,
            state.velocity - velocity_corrections_,
            GetHeading(state.orientation) - heading_corrections_};
  }
  auto after = past_.end() - 1;
  while (after != past_.begin() && (after - 1)->time >= time) --after;
  if (after == past_.begin()) return *after;
  const Past& before = *(after - 1);
  const double share = static_cast<double>(time - before.time) /
                       static_cast<double>(after->time - before.time);
  const double turn = std::remainder(after->heading - before.heading, 2 * M_PI);
  return {time, before.position + share * (after->position - before.position),
          before.velocity + share * (after->velocity - before.velocity),
          before.heading + share * turn};
}

void NavigationFilter::Forget(int state, double uncertainty) {
  covariance_.row(state).setZero();
  covariance_.col(state).setZero();
  covariance_(state, state) = Square(uncertainty);
}

void NavigationFilter::GrowUncertainty() {
  const double dt = new_time_;
  const double keep = std::exp(-dt / errors_.gps_height_drift_time);

  // How the error of one state becomes an error of another one
  StateMatrix grow = StateMatrix::Identity();
  const Eigen::Matrix3d lean = -GetCrossMatrix(new_force_);
  grow.block<3, 3>(kTurn, kTurnRateBias) = -new_rotation_;
  grow.block<3, 3>(kVelocity, kTurn) = lean;
  grow.block<3, 3>(kVelocity, kAccelerationBias) = -new_rotation_;
  grow.block<3, 3>(kPosition, kTurn) = lean * dt / 2;
  grow.block<3, 3>(kPosition, kAccelerationBias) = -new_rotation_ * dt / 2;
  grow.block<3, 3>(kPosition, kVelocity).diagonal().setConstant(dt);
  grow(kGpsHeightOffset, kGpsHeightOffset) = keep;

  StateVector noise;
  noise << Vector::Constant(Square(errors_.turn_rate_noise)),
      Vector::Constant(Square(errors_.acceleration_noise)),
      Square(errors_.gps_walk), Square(errors_.gps_walk), 0,
      Vector::Constant(Square(errors_.turn_rate_bias_walk)),
      Vector::Constant(Square(errors_.acceleration_bias_walk)),
      Square(errors_.barometer_walk), 0;
  noise *= dt;
  noise[kGpsHeightOffset] =
      Square(errors_.gps_height_drift) * (1 - keep * keep);

  covariance_ = (grow * covariance_ * grow.transpose()).eval();
  covariance_.diagonal() += noise;
  // Rounding must not make it lopsided
  covariance_ = (0.5 * (covariance_ + covariance_.transpose())).eval();
  gps_height_offset_ *= keep;

  new_time_ = 0;
  new_force_.setZero();
  new_rotation_.setZero();
}

void NavigationFilter::Correct(std::initializer_list<int> states, double error,
                               double noise) {
  StateVector shared = StateVector::Zero();  // with each state
  for (const int state : states) shared += covariance_.col(state);
  double variance = Square(noise);
  for (const int state : states) variance += shared[state];

  const StateVector change = shared * (error / variance);
  covariance_ -= shared * shared.transpose() / variance;

  state_.orientation =
      (ToRotation(change.segment<3>(kTurn)) * state_.orientation).normalized();
  state_.velocity += change.segment<3>(kVelocity);
  state_.position += change.segment<3>(kPosition);
  velocity_corrections_ += change.segment<3>(kVelocity);
  position_corrections_ += change.segment<3>(kPosition);
  heading_corrections_ += change[kTurn + 2];
  turn_rate_bias_ += change.segment<3>(kTurnRateBias);
  acceleration_bias_ += change.segment<3>(kAccelerationBias);
  barometer_offset_ += change[kBarometerOffset];
  gps_height_offset_ += change[kGpsHeightOffset];
}

}  // namespace projectairsim
}  // namespace microsoft
