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
constexpr int kGround = 17;

// How well the start is known
constexpr double kTiltAtStart = 0.01;      // rad
constexpr double kHeadingAtStart = 0.02;   // rad
constexpr double kVelocityAtStart = 0.05;  // m/s
constexpr double kPositionAtStart = 0.01;  // m
constexpr double kUnknown = 1000;          // m

constexpr double kUnknownHeading = M_PI;  // rad
constexpr double kUnknownSpeed = 30;      // m/s

// So long the IMU can tell the speed alone, as in PX4 (EKF2_NOAID_TOUT). After
// that, it is guessed to be about zero.
constexpr double kLongestGap = 5;       // s
constexpr double kGuessInterval = 0.2;  // s
constexpr double kGuessedSpeed = 3;     // m/s, so far it can be off

// The uncertainty does not have to grow in every step
constexpr double kGrowthInterval = 0.01;  // s

// A sensor sees the ground below if it looks down at least this steeply
constexpr double kSteepEnough = 0.7;  // cosine of the angle to straight down

// More standard deviations than this mean that a sensor has seen something else
constexpr double kSurprise = 5;

// The flow tells the speed if the height above the ground is known this well
constexpr double kWorstHeight = 0.3;  // times the height
// Lenses are not perfect, and the ground is not even
constexpr double kFlowScaleError = 0.03;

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
  barometer_offset_ = gps_height_offset_ = ground_ = 0;
  has_position_ = has_height_ = has_heading_ = false;
  speed_time_ = guess_time_ = time;

  StateVector uncertainty;
  uncertainty << kTiltAtStart, kTiltAtStart, kHeadingAtStart,
      Vector::Constant(kVelocityAtStart), Vector::Constant(kPositionAtStart),
      Vector::Constant(errors_.turn_rate_bias),
      Vector::Constant(errors_.acceleration_bias), kUnknown,
      errors_.gps_height_drift, kUnknown;
  covariance_ = uncertainty.cwiseAbs2().asDiagonal();

  new_time_ = 0;
  new_force_.setZero();
  new_rotation_.setZero();

  position_corrections_.setZero();
  velocity_corrections_.setZero();
  turn_corrections_.setIdentity();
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
  if (!KnowsSpeed()) GuessSpeed();
}

bool NavigationFilter::KnowsSpeed() const {
  return (time_ - speed_time_) * 1e-9 <= kLongestGap;
}

void NavigationFilter::NoticeSpeed() {
  if (!KnowsSpeed()) {
    // It can be anywhere by now, and the wind can have carried it
    has_position_ = false;
    for (int axis = 0; axis < 2; ++axis)
      Forget(kVelocity + axis, kUnknownSpeed);
  }
  speed_time_ = time_;
}

// If a level robot seems to get faster, it really leans a bit
void NavigationFilter::GuessSpeed() {
  if ((time_ - guess_time_) * 1e-9 < kGuessInterval) return;
  guess_time_ = time_;
  for (int axis = 0; axis < 2; ++axis)
    Correct({kVelocity + axis}, -state_.velocity[axis], kGuessedSpeed);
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
  NoticeSpeed();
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
    // They were relative to the old height
    Forget(kBarometerOffset, kUnknown);
    Forget(kGround, kUnknown);
  }
  const double past = GetPast(time).position.z() + position_corrections_.z();
  Correct({kPosition + 2}, down - past, noise, About::kHeight);
}

void NavigationFilter::AddGpsHeight(TimeNano time, double down, double noise) {
  const double past = GetPast(time).position.z() + position_corrections_.z();
  Correct({kPosition + 2, kGpsHeightOffset}, down - past - gps_height_offset_,
          noise, About::kHeight);
}

void NavigationFilter::AddBarometerHeight(TimeNano time, double down,
                                          double noise) {
  const double past = GetPast(time).position.z() + position_corrections_.z();
  Correct({kPosition + 2, kBarometerOffset}, down - past - barometer_offset_,
          noise, About::kHeight);
}

void NavigationFilter::AddVelocity(TimeNano time, const Vector& velocity,
                                   double noise) {
  NoticeSpeed();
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
  const double past = GetHeading(LookBack(time).orientation);
  AddHeadingError(std::remainder(heading - past, 2 * M_PI), noise);
}

void NavigationFilter::AddHeadingError(double heading_error, double noise) {
  Correct({kTurn + 2}, heading_error, noise, About::kHeading);
}

void NavigationFilter::AddDistance(TimeNano time, const Mount& sensor,
                                   double half_beam, double distance,
                                   double noise) {
  if (time < past_.front().time) return;
  const Past past = LookBack(time);
  const Vector place = past.orientation * sensor.translation();
  const Vector ahead = past.orientation * sensor.linear().col(0);
  if (ahead.z() < kSteepEnough) return;
  // A beam that reaches straight down sees the ground there first
  const double lean = std::acos(std::min(ahead.z(), 1.0));
  const double height =
      place.z() + distance * std::cos(std::max(lean - half_beam, 0.0));

  const double error = height - (ground_ - past.position.z());
  const StateVector weights = GetHeightWeights();
  // Something lies on the ground there, or the ground ends
  if (std::abs(error) >
      kSurprise * std::sqrt(GetVariance(weights) + Square(noise)))
    Forget(kGround, kUnknown);
  Correct(weights, error, noise, About::kHeight);
}

void NavigationFilter::AddFlow(TimeNano start, TimeNano end,
                               const Mount& camera, const Eigen::Vector2d& flow,
                               double noise) {
  if (start < past_.front().time || end <= start) return;
  const double dt = (end - start) * 1e-9;
  const TimeNano middle = start + (end - start) / 2;
  const Past past = LookBack(middle);
  const Eigen::Matrix3d axes = past.orientation * camera.linear();
  const double height = ground_ - past.position.z() -
                        (past.orientation * camera.translation()).z();
  const double height_error =
      std::sqrt(GetVariance(GetHeightWeights())) / height;
  if (axes(2, 0) < kSteepEnough || height <= 0 || height_error > kWorstHeight)
    return;
  NoticeSpeed();
  const double distance = height / axes(2, 0);

  // Turning the camera moves its whole picture. The rest comes from its speed.
  const Rotation before = LookBack(start).orientation;
  const Rotation after = LookBack(end).orientation;
  const Eigen::AngleAxisd turn(before.conjugate() * after);
  const Vector turned =
      camera.linear().transpose() * (turn.angle() * turn.axis());
  const Eigen::Vector2d speeds =
      (Eigen::Vector2d(-turned.z(), turned.y()) - flow) * distance / dt;
  // It also swings around the middle of the robot
  const Vector swing =
      (after * camera.translation() - before * camera.translation()) / dt;

  for (int axis = 0; axis < 2; ++axis) {
    const Vector along = axes.col(axis + 1);
    const Vector velocity = LookBack(middle).velocity;
    const double error = speeds[axis] - along.dot(velocity + swing);
    const double expected =
        std::hypot(noise * distance,
                   speeds[axis] * std::hypot(kFlowScaleError, height_error));
    StateVector weights = StateVector::Zero();
    weights.segment<3>(kTurn) = along.cross(velocity);
    weights.segment<3>(kVelocity) = along;
    // The larger the surprise, the less it counts. If the filter is wrong, it
    // gets unsure in time, and nothing surprises it any more.
    const double surprise =
        error /
        (kSurprise * std::sqrt(GetVariance(weights) + Square(expected)));
    Correct(weights, error, expected * std::max(1.0, Square(surprise)));
  }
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
                   turn_corrections_.conjugate() * state_.orientation});
  // One of them has to be as old as the oldest measurement
  const TimeNano oldest = time_ - std::llround(errors_.longest_delay * 1e9);
  while (past_.size() > 1 && past_[1].time <= oldest) past_.pop_front();
}

NavigationFilter::Past NavigationFilter::GetPast(TimeNano time) const {
  if (time >= time_) {
    const State state = GetState(time);
    return {time, state.position - position_corrections_,
            state.velocity - velocity_corrections_,
            turn_corrections_.conjugate() * state.orientation};
  }
  auto after = past_.end() - 1;
  while (after != past_.begin() && (after - 1)->time >= time) --after;
  if (after == past_.begin()) return *after;
  const Past& before = *(after - 1);
  const double share = static_cast<double>(time - before.time) /
                       static_cast<double>(after->time - before.time);
  return {time, before.position + share * (after->position - before.position),
          before.velocity + share * (after->velocity - before.velocity),
          before.orientation.slerp(share, after->orientation)};
}

NavigationFilter::Past NavigationFilter::LookBack(TimeNano time) const {
  const Past past = GetPast(time);
  return {time, past.position + position_corrections_,
          past.velocity + velocity_corrections_,
          turn_corrections_ * past.orientation};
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
      Square(errors_.barometer_walk), 0,
      Square(errors_.ground_walk) * state_.velocity.head<2>().norm();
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

NavigationFilter::StateVector NavigationFilter::GetHeightWeights() {
  StateVector weights = StateVector::Zero();
  weights[kGround] = 1;
  weights[kPosition + 2] = -1;
  return weights;
}

double NavigationFilter::GetVariance(const StateVector& weights) const {
  return weights.dot(covariance_ * weights);
}

NavigationFilter::StateVector NavigationFilter::GetStates(About about) {
  if (about == About::kEverything) return StateVector::Ones();
  StateVector states = StateVector::Zero();
  if (about == About::kHeading) {
    states[kTurn + 2] = 1;
    states.segment<3>(kTurnRateBias).setOnes();
  } else {
    for (const int state : {kVelocity + 2, kPosition + 2, kBarometerOffset,
                            kGpsHeightOffset, kGround})
      states[state] = 1;
    states.segment<3>(kAccelerationBias).setOnes();
  }
  return states;
}

void NavigationFilter::Correct(std::initializer_list<int> states, double error,
                               double noise, About about) {
  StateVector shared = StateVector::Zero();  // with each state
  for (const int state : states) shared += covariance_.col(state);
  double variance = Square(noise);
  for (const int state : states) variance += shared[state];
  Apply(shared, variance, error, about);
}

void NavigationFilter::Correct(const StateVector& weights, double error,
                               double noise, About about) {
  const StateVector shared = covariance_ * weights;
  Apply(shared, weights.dot(shared) + Square(noise), error, about);
}

void NavigationFilter::Apply(const StateVector& shared, double variance,
                             double error, About about) {
  StateVector used = shared;
  if (!KnowsSpeed()) used = shared.cwiseProduct(GetStates(about));
  const StateVector change = used * (error / variance);
  // What stays as it is does not get more certain either
  const StateVector unused = shared - used;
  covariance_ -=
      (shared * shared.transpose() - unused * unused.transpose()) / variance;

  const Rotation turn = ToRotation(change.segment<3>(kTurn));
  state_.orientation = (turn * state_.orientation).normalized();
  state_.velocity += change.segment<3>(kVelocity);
  state_.position += change.segment<3>(kPosition);
  velocity_corrections_ += change.segment<3>(kVelocity);
  position_corrections_ += change.segment<3>(kPosition);
  turn_corrections_ = (turn * turn_corrections_).normalized();
  turn_rate_bias_ += change.segment<3>(kTurnRateBias);
  acceleration_bias_ += change.segment<3>(kAccelerationBias);
  barometer_offset_ += change[kBarometerOffset];
  gps_height_offset_ += change[kGpsHeightOffset];
  ground_ += change[kGround];
}

}  // namespace projectairsim
}  // namespace microsoft
