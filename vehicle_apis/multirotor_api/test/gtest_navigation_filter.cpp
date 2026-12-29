// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <functional>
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

// A sensor that looks down, `turn` rad to the right of where the robot faces
// and `lean` rad away from straight down
Filter::Mount LookDown(const Vector& place, double turn = 0, double lean = 0) {
  return Eigen::Translation3d(place) *
         Eigen::AngleAxisd(turn, Vector::UnitZ()) *
         Eigen::AngleAxisd(lean - M_PI / 2, Vector::UnitY());
}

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

  void Begin() {
    steps_ = 0;
    time_ = 0;
    filter.Start(0, GetTruth(0));
  }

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

  // Another program that finds out where the drone is
  bool has_program = false;
  int steps_for_answer = 17;
  double steps_until_answer_comes = 0;
  double program_noise = 0, program_heading_noise = 0;  // m and rad

  bool has_compass = false;
  double compass_noise = 0;  // rad

  // A camera and a distance sensor that look at the ground
  bool sees_ground_move = false, sees_distance = false;
  int steps_for_flow = 4, steps_until_flow_comes = 0;
  double flow_noise = 0, distance_noise = 0;  // rad/s and m
  double flow_scale = 1;                      // 1.1: tells 10 % too much
  double half_beam = 0;                       // rad, of the distance sensor
  Filter::Mount camera = LookDown(Vector::Zero());
  Filter::Mount distance_sensor = LookDown(Vector::Zero());
  std::function<double(double)> get_ground = [](double /*north*/) { return 0; };
  // Something else moves in the picture meanwhile
  std::function<bool(int)> is_disturbed = [](int /*step*/) { return false; };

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
    if (has_program && steps_ >= steps_until_answer_comes &&
        steps_ % steps_for_answer == 0)
      Answer((steps_ - steps_until_answer_comes) * step);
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
    const int seen = steps_ - steps_until_flow_comes;
    if (seen > 0 && seen % steps_for_flow == 0) LookAtGround(seen);
  }

  Filter::Mount GetPlace(int step_number, const Filter::Mount& sensor) const {
    const State truth = GetTruth(step_number * step);
    return Eigen::Translation3d(truth.position) * truth.orientation * sensor;
  }

  // Up to the ground, or to a ceiling if it looks up
  double GetDistance(const Filter::Mount& place) const {
    const double down = place.linear()(2, 0);
    const double height =
        down > 0 ? get_ground(place.translation().x()) - place.translation().z()
                 : -5;
    return height / down;
  }

  // Its beam gets to the closest place first
  double GetClosest(const Filter::Mount& place) const {
    const double down = place.linear()(2, 0);
    const double lean = std::acos(std::abs(down));
    return GetDistance(place) * std::abs(down) /
           std::cos(std::max(lean - half_beam, 0.0));
  }

  void LookAtGround(int end) {
    const TimeNano now = GetNanos(end * step);
    // Everything is too far away if it looks to the side
    if (std::abs(GetPlace(end, camera).linear()(2, 0)) < 0.1) return;
    if (sees_distance)
      filter.AddDistance(now, distance_sensor, half_beam,
                         GetClosest(GetPlace(end, distance_sensor)) +
                             GetNoise(distance_noise).x(),
                         std::max(distance_noise, 0.02));
    if (!sees_ground_move) return;
    Eigen::Vector2d flow = Eigen::Vector2d::Zero();
    for (int i = end - steps_for_flow; i < end; ++i) {
      const Filter::Mount from = GetPlace(i, camera),
                          to = GetPlace(i + 1, camera);
      const Eigen::AngleAxisd turn(from.linear().transpose() * to.linear());
      const Vector way = to.linear().transpose() *
                         (to.translation() - from.translation()) /
                         GetDistance(to);
      flow += Eigen::Vector2d(-turn.angle() * turn.axis().z() - way.y(),
                              turn.angle() * turn.axis().y() - way.z());
    }
    const double dt = steps_for_flow * step;
    flow = flow_scale * flow + dt * GetNoise(flow_noise).head<2>();
    if (is_disturbed(end)) flow.x() += dt * 1.5;
    filter.AddFlow(GetNanos((end - steps_for_flow) * step), now, camera, flow,
                   std::max(flow_noise, 0.05));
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
    filter.AddPosition(when, position.x(), position.y(), noise);
    filter.AddGpsHeight(when, position.z(), noise);
    filter.AddVelocity(when, truth.velocity + GetNoise(gps_noise),
                       std::max(gps_noise, 0.02));
  }

  void Answer(double measured) {
    const State truth = GetTruth(measured);
    const Vector position = truth.position + GetNoise(program_noise);
    const TimeNano when = GetNanos(measured);
    const double noise = std::max(program_noise, 0.01);
    filter.AddPosition(when, position.x(), position.y(), noise);
    filter.AddHeight(when, position.z(), noise);
    filter.AddHeading(when,
                      GetHeading(truth.orientation) +
                          GetNoise(program_heading_noise).x() + 2 * M_PI,
                      std::max(program_heading_noise, 0.01));
  }

  std::mt19937 random_{1};
  std::normal_distribution<double> normal_;
  int steps_ = 0;
  double time_ = 0;
};

TEST_F(NavigationFilterTest, FollowsAnExactImuWithoutOtherSensors) {
  Begin();
  const Difference worst = Fly(4.9);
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
  for (int time = 20; time < 120; time += 4) {
    Fly(4);
    filter.AddVelocity((time + 4) * 1'000'000'000LL,
                       GetTruth(time + 4).velocity, 0.02);
  }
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

// It gets no height from a GPS and nothing from a compass
TEST_F(NavigationFilterTest, FollowsPositionsFromAnotherProgram) {
  acceleration_bias = Vector(0.05, -0.04, 0.06);
  turn_rate_bias = Vector(0.003, -0.002, 0.004);
  acceleration_noise = 6e-4;
  turn_rate_noise = 5e-4;
  has_program = has_barometer = true;
  program_noise = 0.03;
  program_heading_noise = 0.02;
  steps_until_answer_comes = 50;
  barometer_noise = 0.1;
  barometer_offset = 5;
  errors.acceleration_bias = 0.05;
  errors.turn_rate_bias = 0.003;
  errors.longest_delay = 0.2;
  filter = Filter(errors);
  Begin();
  Fly(60);
  const Difference worst = Fly(60);
  EXPECT_LT(worst.place, 0.08);
  EXPECT_LT(worst.height, 0.05);
  EXPECT_LT(worst.velocity, 0.12);
  EXPECT_LT(worst.tilt, 0.3);
  EXPECT_LT(worst.heading, 1);
}

// It counts how far it has flown, more than 600 m, without anything that knows
// where it is
class NavigationFilterFlow : public NavigationFilterTest {
 protected:
  NavigationFilterFlow() {
    acceleration_bias = Vector(0.05, -0.04, 0.06);
    turn_rate_bias = Vector(0.003, -0.002, 0.004);
    acceleration_noise = 6e-4;
    turn_rate_noise = 5e-4;
    sees_ground_move = sees_distance = has_compass = true;
    distance_noise = 0.03;
    errors.acceleration_bias = 0.05;
    errors.turn_rate_bias = 0.003;
    errors.longest_delay = 0.2;
    errors.ground_walk = 0.03;
    filter = Filter(errors);
  }

  State GetTruth(double t) const override {
    State truth = NavigationFilterTest::GetTruth(t);
    const double since = std::fmod(t, 20);
    if (flips && since < 1) {
      const double roll = M_PI * (1 - std::cos(M_PI * since));
      truth.orientation =
          truth.orientation * Eigen::AngleAxisd(roll, Vector::UnitX());
    }
    return truth;
  }

  bool flips = false;  // over, once in 20 s

  // In the first half minute it learns the errors of the IMU
  Difference FlyFar() {
    Begin();
    Fly(30);
    return Fly(90);
  }
};

TEST_F(NavigationFilterFlow, KnowsHowFarTheGroundWentBy) {
  for (const double noise : {0.0, 0.1}) {
    flow_noise = noise;
    const Difference worst = FlyFar();
    EXPECT_LT(worst.place, noise > 0 ? 5 : 0.5);
    EXPECT_LT(worst.height, 0.15);
    EXPECT_LT(worst.velocity, noise > 0 ? 0.45 : 0.1);
    EXPECT_LT(worst.tilt, noise > 0 ? 0.6 : 0.3);
  }
}

TEST_F(NavigationFilterFlow, KnowsWhereItsSensorsAre) {
  camera = LookDown(Vector(0.4, -0.3, 0.2), 2, 0.2);
  distance_sensor = LookDown(Vector(-0.5, 0.2, 0.1), -1, 0.15);
  const Difference worst = FlyFar();
  EXPECT_LT(worst.place, 0.5);
  EXPECT_LT(worst.height, 0.15);
  EXPECT_LT(worst.velocity, 0.1);
}

TEST_F(NavigationFilterFlow, KnowsHowWideABeamIs) {
  half_beam = 0.2;
  const Difference worst = FlyFar();
  EXPECT_LT(worst.height, 0.15);
  EXPECT_LT(worst.velocity, 0.1);
}

TEST_F(NavigationFilterFlow, KnowsHowOldAPictureIs) {
  steps_until_flow_comes = 40;
  const Difference worst = FlyFar();
  EXPECT_LT(worst.place, 0.5);
  EXPECT_LT(worst.height, 0.15);
  EXPECT_LT(worst.velocity, 0.1);
}

// It speeds up and turns until the next picture
TEST_F(NavigationFilterFlow, KnowsHowLongItTakesUntilTheNextPicture) {
  steps_for_flow = 50;
  const Difference worst = FlyFar();
  EXPECT_LT(worst.place, 1.2);
  EXPECT_LT(worst.velocity, 0.2);
}

TEST_F(NavigationFilterFlow, DoesNotUseWhatIsTooOld) {
  Begin();
  Fly(5);
  const State before = filter.GetState(5'000'000'000);
  filter.AddFlow(3'000'000'000, 3'012'000'000, camera, {0.1, 0.1}, 0.05);
  filter.AddDistance(3'000'000'000, distance_sensor, 0, 5, 0.02);
  const State after = filter.GetState(5'000'000'000);
  EXPECT_EQ(after.velocity, before.velocity);
  EXPECT_EQ(after.position, before.position);
}

// It sees the ceiling for a moment
TEST_F(NavigationFilterFlow, CanFlipOver) {
  flips = true;
  const Difference worst = FlyFar();
  EXPECT_LT(worst.height, 0.15);
  EXPECT_LT(worst.velocity, 0.15);
}

// If the flow is 4 % off, the speed is, too. A GPS knows it better if the
// ground goes by fast.
TEST_F(NavigationFilterFlow, KnowsThatCamerasAreNotExact) {
  get_ground = [](double) { return -8; };  // 2 to 12 m below the drone
  flow_scale = 1.04;
  has_gps = true;
  gps_noise = 0.05;
  const Difference worst = FlyFar();
  EXPECT_LT(worst.velocity, 0.15);
}

// The height of the ground belongs to the old zero, and it has to find it again
TEST_F(NavigationFilterFlow, TakesOverHeightsWithAnotherZero) {
  Begin();
  Fly(6);
  const TimeNano now = 6'000'000'000;
  const State truth = GetTruth(6);
  const Filter::Mount place = Eigen::Translation3d(truth.position) *
                              truth.orientation * distance_sensor;
  const double height = truth.position.z() + 0.2;
  filter.AddHeight(now, height, 0.02);
  for (int i = 0; i < 20; ++i)
    filter.AddDistance(now, distance_sensor, 0,
                       -place.translation().z() / place.linear()(2, 0), 0.02);
  EXPECT_NEAR(filter.GetState(now).position.z(), height, 0.001);
}

TEST_F(NavigationFilterFlow, KeepsItsHeightAboveARoof) {
  get_ground = [](double north) {
    return north > 20 && north < 50 ? -4.0 : 0.0;
  };
  const Difference worst = FlyFar();
  EXPECT_LT(worst.height, 0.2);
  EXPECT_LT(worst.velocity, 0.15);
}

TEST_F(NavigationFilterFlow, KeepsItsHeightAboveHillsWithABarometer) {
  get_ground = [](double north) { return 1.5 * std::sin(north / 10); };
  has_barometer = true;
  barometer_noise = 0.1;
  errors.ground_walk = Filter::Errors().ground_walk;
  filter = Filter(errors);
  const Difference worst = FlyFar();
  EXPECT_LT(worst.height, 0.08);
  EXPECT_LT(worst.velocity, 0.1);
}

TEST_F(NavigationFilterFlow, HasNoEffectWithoutADistance) {
  sees_distance = false;
  Begin();
  Fly(5);
  const State seen = filter.GetState(5'000'000'000);
  const Difference with_flow = GetDifference();
  EXPECT_GT(with_flow.velocity, 0.05);
  filter.AddFlow(4'988'000'000, 5'000'000'000, camera, {0.5, -0.5}, 0.05);
  EXPECT_EQ(filter.GetState(5'000'000'000).velocity, seen.velocity);
}

// People walk by below it, for example
TEST_F(NavigationFilterFlow, IsNotFooledBySomethingElseThatMoves) {
  is_disturbed = [](int step) { return step % 1000 < 100; };
  EXPECT_LT(FlyFar().velocity, 0.15);
}

// The drone turns by 5 degrees until an answer comes
TEST_F(NavigationFilterTest, KnowsHowOldAnAnswerIs) {
  has_program = true;
  steps_until_answer_comes = 100;
  errors.longest_delay = 0.3;
  filter = Filter(errors);
  Begin();
  const Difference worst = Fly(30);
  EXPECT_LT(worst.place, 0.02);
  EXPECT_LT(worst.height, 0.02);
  EXPECT_LT(worst.heading, 0.1);
}

TEST_F(NavigationFilterTest, KnowsWhereItWasBetweenTwoSteps) {
  has_program = true;
  steps_for_answer = 1;
  steps_until_answer_comes = 10.5;
  errors.longest_delay = 0.3;
  filter = Filter(errors);
  Begin();
  const Difference worst = Fly(30);  // It turns through all directions
  EXPECT_LT(worst.place, 1e-3);
  EXPECT_LT(worst.height, 1e-3);
  EXPECT_LT(worst.heading, 1e-3);
}

// More answers are on their way when the first one changes everything
TEST_F(NavigationFilterTest, CountsAnErrorOnceAlthoughAnswersComeLate) {
  has_program = true;
  steps_for_answer = 5;
  steps_until_answer_comes = 50;
  errors.longest_delay = 0.3;
  filter = Filter(errors);
  State wrong = GetTruth(0);
  wrong.position += Vector(7, -5, 3);
  wrong.orientation = Eigen::AngleAxisd(2, Vector::UnitZ()) * wrong.orientation;
  filter.Start(0, wrong);
  Fly(0.15);
  const Difference worst = Fly(1);
  EXPECT_LT(worst.place, 0.2);
  EXPECT_LT(worst.height, 0.05);
  EXPECT_LT(worst.heading, 1);
}

// The program may count from another place and not know where north is
TEST_F(NavigationFilterTest, TakesOverThePlaceThatAnotherProgramTells) {
  has_barometer = true;
  Begin();
  Fly(2);
  const TimeNano now = 2'001'000'000;
  const State before = filter.GetState(now);
  const Vector place = before.position + Vector(7, -5, 3);
  const double heading = GetHeading(before.orientation) + 2;
  filter.AddPosition(now, place.x(), place.y(), 0.1);
  filter.AddHeight(now, place.z(), 0.1);
  filter.AddHeading(now, heading, 0.1);
  const auto expect_place = [&](double error) {
    const State state = filter.GetState(now);
    EXPECT_LT((state.position - place).norm(), error);
    EXPECT_NEAR(
        std::remainder(GetHeading(state.orientation) - heading, 2 * M_PI), 0,
        error);
  };
  expect_place(0.01);
  // The barometer does not pull it back to the old height
  for (int i = 0; i < 100; ++i)
    filter.AddBarometerHeight(now, before.position.z(), 0.05);
  expect_place(0.01);
  // But a single odd answer later is not worth more than its noise
  for (int i = 0; i < 20; ++i) {
    filter.AddPosition(now, place.x(), place.y(), 0.1);
    filter.AddHeight(now, place.z(), 0.1);
    filter.AddHeading(now, heading, 0.1);
  }
  filter.AddPosition(now, place.x() + 1, place.y(), 0.1);
  filter.AddHeight(now, place.z() + 1, 0.1);
  filter.AddHeading(now, heading + 1, 0.1);
  expect_place(0.12);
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
  filter.AddPosition(5'000'000'000, 104, -50, 0.05);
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
  EXPECT_LT(Fly(4.9).velocity, 0.01);
}

TEST_F(NavigationFilterTest, KnowsTheSpeedForSomeSecondsWithoutHelp) {
  errors.longest_delay = 0.1;
  filter = Filter(errors);
  Begin();
  Fly(4.98);
  EXPECT_TRUE(filter.KnowsSpeed());
  Fly(0.03);
  EXPECT_FALSE(filter.KnowsSpeed());

  const TimeNano now = 5'010'000'000;
  const Filter::Mount down = LookDown(Vector::Zero());
  filter.AddHeight(now, -10, 0.1);
  filter.AddGpsHeight(now, -10, 0.1);
  filter.AddBarometerHeight(now, -10, 0.1);
  filter.AddDistance(now, down, 0, 10, 0.1);
  filter.AddHeading(now, 1, 0.1);
  // This camera looks ahead, so nobody knows how far away its picture is
  filter.AddFlow(now - 20'000'000, now, Filter::Mount::Identity(), {0, 0}, 0.1);
  EXPECT_FALSE(filter.KnowsSpeed());
  const std::vector<std::function<void(Filter*)>> helpers = {
      [&](Filter* other) { other->AddPosition(now, 0, 0, 0.1); },
      [&](Filter* other) { other->AddVelocity(now, Vector::Zero(), 0.1); },
      [&](Filter* other) {
        other->AddFlow(now - 20'000'000, now, down, {0, 0}, 0.1);
      },
      [&](Filter* other) { other->Start(now, State()); }};
  for (size_t i = 0; i < helpers.size(); ++i) {
    Filter other = filter;
    helpers[i](&other);
    EXPECT_TRUE(other.KnowsSpeed()) << i;
  }
}

// What is left of the speed is only a guess, and any small surprise would move
// it a lot
TEST_F(NavigationFilterTest, IsNotMovedSidewaysByABarometerOrACompass) {
  Begin();
  const Filter::Mount down = LookDown(Vector::Zero());
  const double height = GetTruth(0).position.z();
  filter.AddHeight(0, height, 0.05);
  filter.AddGpsHeight(0, height, 0.05);
  filter.AddBarometerHeight(0, height, 0.05);
  filter.AddDistance(0, down, 0, 10, 0.05);
  filter.AddHeading(0, GetHeading(GetTruth(0).orientation), 0.01);
  Fly(7);
  const TimeNano now = 7'000'000'000;
  const State before = filter.GetState(now);
  const double wrong = before.position.z() + 3;
  const std::vector<std::function<void(Filter*)>> surprises = {
      [&](Filter* other) { other->AddHeight(now, wrong, 0.05); },
      [&](Filter* other) { other->AddGpsHeight(now, wrong, 0.05); },
      [&](Filter* other) { other->AddBarometerHeight(now, wrong, 0.05); },
      [&](Filter* other) {
        const double lean = (before.orientation * Vector::UnitZ()).z();
        const double distance = 10 - before.position.z() + height;
        other->AddDistance(now, down, 0, distance / lean + 0.05, 0.05);
      },
      [&](Filter* other) { other->AddHeadingError(0.3, 0.01); }};
  for (size_t i = 0; i < surprises.size(); ++i) {
    SCOPED_TRACE(i);
    Filter other = filter;
    surprises[i](&other);
    const State after = other.GetState(now);
    const double turn = std::remainder(
        GetHeading(after.orientation) - GetHeading(before.orientation),
        2 * M_PI);
    const bool is_heading = i + 1 == surprises.size();
    EXPECT_EQ(std::abs(turn) > 0.01, is_heading);
    EXPECT_EQ(std::abs(after.position.z() - before.position.z()) > 1e-3,
              !is_heading);
    EXPECT_EQ(std::abs(after.velocity.z() - before.velocity.z()) > 1e-3,
              !is_heading);
    EXPECT_LT((after.position - before.position).head<2>().norm(), 1e-9);
    EXPECT_LT((after.velocity - before.velocity).head<2>().norm(), 1e-9);
    // The heading turns it without leaning it any further
    EXPECT_NEAR((after.orientation * Vector::UnitZ()).z(),
                (before.orientation * Vector::UnitZ()).z(), 1e-9);
  }
}

// The wind carries a drone away that only keeps level
class NavigationFilterDrift : public NavigationFilterTest {
 protected:
  NavigationFilterDrift() {
    acceleration_bias = Vector(0.05, -0.04, 0.06);
    turn_rate_bias = Vector(0.003, -0.002, 0.004);
    acceleration_noise = 6e-4;
    turn_rate_noise = 5e-4;
    has_barometer = has_compass = true;
    barometer_noise = gps_noise = 0.1;
    compass_noise = 1 * kDegrees;
    errors.acceleration_bias = 0.05;
    errors.turn_rate_bias = 0.003;
    filter = Filter(errors);
  }

  State GetTruth(double t) const override {
    State truth;
    truth.position = Vector(4 * t, -3 * t, -10);
    truth.velocity = Vector(4, -3, 0);
    truth.orientation = Eigen::AngleAxisd(1, Vector::UnitZ());
    return truth;
  }
};

TEST_F(NavigationFilterDrift, KnowsThatItKeepsLevel) {
  for (const bool learns_first : {true, false}) {
    Begin();
    has_gps = learns_first;
    Fly(30);
    has_gps = false;
    const Difference worst = Fly(600);
    EXPECT_LT(worst.tilt, 3);
    EXPECT_LT(GetDifference().tilt, 1);
    EXPECT_LT(worst.heading, 2);
    EXPECT_LT(worst.height, 0.5);
    // It feels no wind, so it believes that it hardly moves
    EXPECT_NEAR(worst.velocity, 5, 2);
  }
}

// They change when it gets warmer, for example
TEST_F(NavigationFilterDrift, GoesOnLearningTheErrorsOfTheImu) {
  errors.acceleration_bias_walk = 0.01;
  errors.turn_rate_bias_walk = 1e-3;
  filter = Filter(errors);
  Begin();
  Fly(30);
  acceleration_bias.z() = -0.4;
  turn_rate_bias.z() = -0.01;
  Fly(60);
  const Difference later = Fly(60);
  EXPECT_LT(later.height, 0.06);
  EXPECT_LT(later.heading, 0.3);
}

TEST_F(NavigationFilterDrift, FindsItsPlaceAndSpeedAgain) {
  Begin();
  has_gps = true;
  Fly(10);
  has_gps = false;
  Fly(60);
  const Difference before = GetDifference();
  EXPECT_GT(before.place, 100);
  EXPECT_GT(before.velocity, 2);
  // Even if they are not exact, the first ones count fully. They do not lean
  // it.
  const TimeNano now = 70'000'000'000;
  const State truth = GetTruth(70);
  Filter other = filter;
  other.AddPosition(now, truth.position.x(), truth.position.y(), 3);
  other.AddVelocity(now, truth.velocity, 1);
  const Difference at_once(other.GetState(now), truth);
  EXPECT_LT(at_once.place, 0.1);
  EXPECT_LT(at_once.velocity, 0.1);
  EXPECT_NEAR(at_once.tilt, before.tilt, 0.02);

  has_gps = true;
  Fly(1);
  const Difference after = GetDifference();
  EXPECT_LT(after.place, 0.2);
  EXPECT_LT(after.velocity, 0.2);
  EXPECT_NEAR(after.tilt, before.tilt, 0.3);
}

}  // namespace
