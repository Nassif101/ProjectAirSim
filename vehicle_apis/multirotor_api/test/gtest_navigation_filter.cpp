// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <random>

#include "gtest/gtest.h"
#include "navigation_filter.hpp"

namespace {

using Filter = microsoft::projectairsim::NavigationFilter;
using State = Filter::State;
using Vector = Filter::Vector;
using Rotation = Filter::Rotation;

constexpr double kDegrees = M_PI / 180;
const Vector kGravity(0, 0, 9.80665);

double GetHeading(const Rotation& rotation) {
  const Vector forward = rotation * Vector::UnitX();
  return std::atan2(forward.y(), forward.x());
}

// How far an estimate is off
struct Difference {
  Difference() = default;
  Difference(const State& estimate, const State& truth)
      : place((estimate.position - truth.position).head<2>().norm()),
        height(std::abs(estimate.position.z() - truth.position.z())),
        velocity((estimate.velocity - truth.velocity).norm()),
        tilt((estimate.orientation.conjugate() * Vector::UnitZ() -
              truth.orientation.conjugate() * Vector::UnitZ())
                 .norm() /
             kDegrees),
        heading(std::abs(std::remainder(GetHeading(estimate.orientation) -
                                            GetHeading(truth.orientation),
                                        2 * M_PI)) /
                kDegrees) {}

  void KeepWorst(const Difference& other) {
    place = std::max(place, other.place);
    height = std::max(height, other.height);
    velocity = std::max(velocity, other.velocity);
    tilt = std::max(tilt, other.tilt);
    heading = std::max(heading, other.heading);
  }

  double place = 0, height = 0, velocity = 0;  // m, m, m/s
  double tilt = 0, heading = 0;                // degrees
};

// Flies a drone around whose sensors have the errors below
class NavigationFilterTest : public ::testing::Test {
 protected:
  // The flight. The drone also leans and turns, as in gusty wind.
  virtual State GetTruth(double t) const {
    State truth;
    truth.position =
        Vector(40 * (1 - std::cos(0.2 * t)), 15 * (1 - std::cos(0.3 * t)),
               -10 - 5 * (1 - std::cos(0.25 * t)));
    truth.velocity = Vector(8 * std::sin(0.2 * t), 4.5 * std::sin(0.3 * t),
                            -1.25 * std::sin(0.25 * t));
    truth.acceleration =
        Vector(1.6 * std::cos(0.2 * t), 1.35 * std::cos(0.3 * t),
               -0.3125 * std::cos(0.25 * t));
    truth.orientation =
        Eigen::AngleAxisd(1 + 0.3 * t, Vector::UnitZ()) *
        Eigen::AngleAxisd(0.25 * std::sin(0.5 * t), Vector::UnitY()) *
        Eigen::AngleAxisd(0.3 * std::sin(0.7 * t), Vector::UnitX());
    return truth;
  }

  void Begin() { filter.Start(0, GetTruth(0)); }

  // Returns the largest errors on the way
  Difference Fly(double seconds) {
    Difference worst;
    const double end = time_ + seconds;
    while (time_ < end - step / 2) {
      Step();
      worst.KeepWorst(GetDifference());
    }
    return worst;
  }

  Difference GetDifference() const {
    return Difference(filter.GetState(GetNanos(time_)), GetTruth(time_));
  }

  Vector GetNoise(double size) {
    return size * Vector(normal_(random_), normal_(random_), normal_(random_));
  }

  double step = 0.003;        // s
  int steps_for_reading = 1;  // of the IMU
  Vector acceleration_bias = Vector::Zero();
  Vector turn_rate_bias = Vector::Zero();
  double acceleration_noise = 0, turn_rate_noise = 0;

  bool has_gps = false;
  int steps_for_fix = 33;
  int steps_until_fix_comes = 0;
  double gps_noise = 0;  // m and m/s
  Vector gps_offset = Vector::Zero();
  Vector gps_drift = Vector::Zero();  // m/s

  bool has_barometer = false;
  double barometer_noise = 0, barometer_offset = 0;  // m, down
  double barometer_drift = 0;                        // m/s

  bool has_compass = false;
  double compass_noise = 0;  // rad

  Filter::Errors errors;
  Filter filter{errors};

 private:
  static TimeNano GetNanos(double seconds) {
    return std::llround(seconds * 1e9);
  }

  void Step() {
    ++steps_;
    time_ = steps_ * step;
    if (steps_ % steps_for_reading == 0) Move();
    const int fix = steps_ - steps_until_fix_comes;
    if (has_gps && fix >= 0 && fix % steps_for_fix == 0) Fix(fix * step);
    if (has_barometer)
      filter.AddBarometerHeight(GetNanos(time_),
                                GetTruth(time_).position.z() +
                                    barometer_offset + barometer_drift * time_ +
                                    GetNoise(barometer_noise).x(),
                                std::max(barometer_noise, 0.05));
    if (has_compass) {
      const State now = filter.GetState(GetNanos(time_));
      const double error = std::remainder(
          GetHeading(GetTruth(time_).orientation) - GetHeading(now.orientation),
          2 * M_PI);
      filter.AddHeadingError(error + GetNoise(compass_noise).x(),
                             std::max(compass_noise, 2 * kDegrees));
    }
  }

  void Move() {
    const double dt = steps_for_reading * step;
    Vector force = Vector::Zero(), turn = Vector::Zero();
    for (int i = 0; i < steps_for_reading; ++i) {
      const double end = time_ - i * step, begin = end - step;
      const State middle = GetTruth((begin + end) / 2);
      force += middle.orientation.conjugate() *
               (middle.acceleration - kGravity) / steps_for_reading;
      const Eigen::AngleAxisd way(GetTruth(begin).orientation.conjugate() *
                                  GetTruth(end).orientation);
      turn += way.angle() * way.axis() / dt;
    }
    filter.AddMotion(
        GetNanos(time_),
        force + acceleration_bias +
            GetNoise(acceleration_noise / std::sqrt(dt)),
        turn + turn_rate_bias + GetNoise(turn_rate_noise / std::sqrt(dt)));
  }

  void Fix(double measured) {
    const State truth = GetTruth(measured);
    const Vector position = truth.position + gps_offset + gps_drift * measured +
                            GetNoise(gps_noise);
    const TimeNano when = GetNanos(measured);
    const double noise = std::max(gps_noise, 0.01);
    filter.AddGpsPosition(when, position.x(), position.y(), noise);
    filter.AddGpsHeight(when, position.z(), noise);
    filter.AddVelocity(when, truth.velocity + GetNoise(gps_noise),
                       std::max(gps_noise, 0.02));
  }

  std::mt19937 random_{1};
  std::normal_distribution<double> normal_;
  int steps_ = 0;
  double time_ = 0;
};

TEST_F(NavigationFilterTest, FollowsAnExactImuWithoutOtherSensors) {
  Begin();
  const Difference worst = Fly(30);
  EXPECT_LT(worst.place, 0.02);
  EXPECT_LT(worst.height, 0.02);
  EXPECT_LT(worst.velocity, 0.002);
  EXPECT_LT(worst.tilt, 0.01);
  EXPECT_LT(worst.heading, 0.01);
}

TEST_F(NavigationFilterTest, IgnoresAnImuReadingFromBefore) {
  Begin();
  Fly(0.9);
  const State before = filter.GetState(900'000'000);
  for (const TimeNano when : {890'000'000, 900'000'000})
    filter.AddMotion(when, Vector(5, 5, 5), Vector(1, 1, 1));
  const State after = filter.GetState(910'000'000);
  EXPECT_LT((after.velocity - before.velocity).norm(), 0.03);
  EXPECT_EQ(after.angular_velocity, before.angular_velocity);
}

TEST_F(NavigationFilterTest, LearnsTheErrorsOfTheImu) {
  acceleration_bias = Vector(0.05, -0.04, 0.06);
  turn_rate_bias = Vector(0.003, -0.002, 0.004);
  acceleration_noise = 6e-4;
  turn_rate_noise = 5e-4;
  has_gps = has_barometer = has_compass = true;
  gps_noise = 0.05;
  steps_until_fix_comes = 40;
  barometer_noise = 0.1;
  compass_noise = 1 * kDegrees;
  errors.acceleration_bias = 0.05;
  errors.turn_rate_bias = 0.003;
  errors.longest_delay = 0.12;
  filter = Filter(errors);
  Begin();
  Fly(60);
  const Difference worst = Fly(60);
  EXPECT_LT(worst.place, 0.1);
  EXPECT_LT(worst.height, 0.1);
  EXPECT_LT(worst.velocity, 0.1);
  EXPECT_LT(worst.tilt, 0.5);
  EXPECT_LT(worst.heading, 0.5);
}

TEST_F(NavigationFilterTest, KnowsThatTheGpsIsLate) {
  has_gps = has_compass = true;
  steps_until_fix_comes = 67;  // 0.2 s
  errors.longest_delay = 0.2;
  filter = Filter(errors);
  Begin();
  Fly(10);
  EXPECT_LT(Fly(20).place, 0.02);  // at 8 m/s
}

// The GPS measures between two readings
TEST_F(NavigationFilterTest, LooksBackBetweenTheReadingsOfASlowImu) {
  has_gps = has_compass = true;
  steps_for_reading = 20;  // 0.06 s
  steps_until_fix_comes = 67;
  errors.longest_delay = 0.2;
  filter = Filter(errors);
  Begin();
  Fly(10);
  EXPECT_LT(Fly(20).place, 0.05);  // at 8 m/s
}

TEST_F(NavigationFilterTest, CorrectsAnErrorOnlyOnceWhileTheGpsIsLate) {
  has_gps = has_compass = true;
  gps_offset = Vector(5, -5, 0);
  steps_until_fix_comes = 100;  // three fixes are on their way
  errors.longest_delay = 0.3;
  filter = Filter(errors);
  Begin();
  EXPECT_LT(Fly(0.297).place, 0.01) << "should stay until the first position";
  double worst = 0;
  for (int i = 0; i < 1000; ++i) {
    Fly(step);
    const State truth = GetTruth(0.3 + i * step);
    const State estimate =
        filter.GetState(std::llround((0.3 + i * step) * 1e9));
    worst = std::max(
        worst,
        (estimate.position - truth.position - gps_offset).head<2>().norm());
  }
  EXPECT_LT(worst, 0.1);
}

TEST_F(NavigationFilterTest, FollowsADriftOfTheGpsWithoutAWrongSpeed) {
  has_gps = has_compass = true;
  gps_drift = Vector(0.03, 0, 0);
  errors.gps_walk = 0.05;
  filter = Filter(errors);
  Begin();
  const Difference worst = Fly(60);
  EXPECT_LT(worst.velocity, 0.05);
  EXPECT_NEAR(GetDifference().place, 1.8, 0.1);
}

TEST_F(NavigationFilterTest, SeesTheHeightFromTheStartWithABarometer) {
  has_barometer = true;
  barometer_offset = -130;
  barometer_noise = 0.2;
  Begin();
  EXPECT_LT(Fly(20).height, 0.15);
}

TEST_F(NavigationFilterTest, SeesTheHeightFromTheStartWithADriftingGps) {
  has_gps = has_compass = true;
  gps_offset = Vector(0, 0, 3);
  errors.gps_height_drift = 2.5;
  filter = Filter(errors);
  Begin();
  EXPECT_LT(Fly(20).height, 0.2);
}

TEST_F(NavigationFilterTest, ForgetsTheHeightErrorOfTheGpsInTime) {
  has_gps = has_compass = true;
  gps_offset = Vector(0, 0, 3);
  errors.gps_height_drift = 2.5;
  errors.gps_height_drift_time = 10;
  filter = Filter(errors);
  Begin();
  Fly(20);
  has_gps = false;
  Fly(100);
  has_gps = true;
  gps_offset = Vector::Zero();
  EXPECT_LT(Fly(5).height, 0.3);
}

TEST_F(NavigationFilterTest, PrefersTheHeightOfAnExactGps) {
  has_gps = has_barometer = has_compass = true;
  barometer_drift = 0.03;
  errors.barometer_walk = 0.3;
  filter = Filter(errors);
  Begin();
  EXPECT_LT(Fly(60).height, 0.05);
}

TEST_F(NavigationFilterTest, ContinuesTheMotionBetweenTheReadingsOfASlowImu) {
  has_gps = has_compass = true;
  step = 0.002;
  steps_for_reading = 10;  // 50 a second
  steps_for_fix = 50;
  Begin();
  Fly(5);
  const Difference worst = Fly(20);
  EXPECT_LT(worst.place, 0.02);
  EXPECT_LT(worst.velocity, 0.03);
  EXPECT_LT(worst.tilt, 0.2);
  EXPECT_LT(worst.heading, 0.2);
}

TEST_F(NavigationFilterTest, FindsTheHeadingWithTheCompass) {
  has_gps = has_compass = true;
  turn_rate_bias = Vector(0, 0, 0.003);
  State start = GetTruth(0);
  start.orientation =
      Eigen::AngleAxisd(20 * kDegrees, Vector::UnitZ()) * start.orientation;
  filter.Start(0, start);
  Fly(20);
  EXPECT_LT(Fly(20).heading, 0.5);
}

TEST_F(NavigationFilterTest, TakesOverWhatTheImuHasNotFelt) {
  errors.longest_delay = 0.1;
  filter = Filter(errors);
  Begin();
  Fly(0.9);
  const State before = filter.GetState(900'000'000);
  const Vector change(0.5, -0.25, 1);
  const Rotation turn(Eigen::AngleAxisd(0.3, Vector(1, 2, 3).normalized()));
  filter.AddUnfeltMotion(change, turn);
  const State after = filter.GetState(900'000'000);
  EXPECT_LT((after.velocity - before.velocity - change).norm(), 1e-9);
  EXPECT_LT(after.orientation.angularDistance(before.orientation * turn), 1e-6);
  EXPECT_LT((after.position - before.position).norm(), 1e-9);
  // A measurement from that moment, which comes later, has seen it too
  Fly(step);
  const State now = filter.GetState(903'000'000);
  filter.AddVelocity(900'000'000, after.velocity, 0.01);
  EXPECT_LT((filter.GetState(903'000'000).velocity - now.velocity).norm(),
            1e-9);
}

// A drone that suddenly stops
class NavigationFilterStop : public NavigationFilterTest {
 protected:
  State GetTruth(double t) const override {
    State truth;
    truth.position.x() = std::min(t, 10.0);
    truth.velocity.x() = t < 10 ? 1 : 0;
    return truth;
  }
};

TEST_F(NavigationFilterStop, IsNoticedSoonEvenIfTheImuDidNotFeelIt) {
  has_gps = has_compass = true;
  gps_noise = 0.05;
  Begin();
  Fly(10);
  EXPECT_LT(Fly(1).tilt, 3);
  const Difference later = Fly(5);
  EXPECT_LT(later.velocity, 0.2);
  EXPECT_LT(later.tilt, 3);
}

TEST_F(NavigationFilterTest, CanStartAnewElsewhere) {
  has_gps = has_compass = true;
  gps_offset = Vector(3, 0, 0);
  Begin();
  Fly(5);
  EXPECT_NEAR(GetDifference().place, 3, 0.1);
  State elsewhere;
  elsewhere.position = Vector(100, -50, -30);
  elsewhere.velocity = Vector(1, 2, 3);
  filter.Start(5'000'000'000, elsewhere);
  const State now = filter.GetState(5'000'000'000);
  EXPECT_EQ(now.position, elsewhere.position);
  EXPECT_EQ(now.velocity, elsewhere.velocity);
  // The next position from the GPS counts fully again
  filter.AddGpsPosition(5'000'000'000, 104, -50, 0.05);
  EXPECT_NEAR(filter.GetState(5'000'000'000).position.x(), 104, 0.01);
}

TEST_F(NavigationFilterTest, ForgetsTheErrorsOfTheImuWhenItStartsAnew) {
  acceleration_bias = Vector(0.05, -0.04, 0.06);
  turn_rate_bias = Vector(0.003, -0.002, 0.004);
  has_gps = has_compass = true;
  errors.acceleration_bias = 0.05;
  errors.turn_rate_bias = 0.003;
  filter = Filter(errors);
  Begin();
  Fly(30);
  acceleration_bias = turn_rate_bias = Vector::Zero();
  has_gps = has_compass = false;
  filter.Start(30'000'000'000, GetTruth(30));
  EXPECT_LT(Fly(5).velocity, 0.01);
}

}  // namespace
