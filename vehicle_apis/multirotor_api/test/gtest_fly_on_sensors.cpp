// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "../../../core_sim/test/ray_targets.hpp"
#include "core_sim/error.hpp"
#include "flat_ground.hpp"
#include "flown_drone.hpp"
#include "gtest/gtest.h"

namespace {

using json = nlohmann::json;
using projectairsim::DrivetrainType;
using projectairsim::Kinematics;
using projectairsim::TransformUtils;
using projectairsim::Vector3;

constexpr float kDegrees = 3.14159265f / 180;

const json kOn = {{"fly-on-sensors", true}};
const json kPrecise = {{"fly-on-sensors", true}, {"precise-control", true}};

json GetSensor(const char* type) {
  return {
      {"id", type}, {"type", type}, {"enabled", true}, {"parent-link", "body"}};
}

// As they are without any settings: the GPS is exact
json GetDefaultSensors() {
  return {GetSensor("imu"), GetSensor("gps"), GetSensor("barometer"),
          GetSensor("magnetometer")};
}

// With errors as large as those of the sensors on real drones. Other seeds give
// other errors.
json GetRealSensors(int seed = 1) {
  json imu = GetSensor("imu"), gps = GetSensor("gps"),
       barometer = GetSensor("barometer"),
       magnetometer = GetSensor("magnetometer");
  imu["update-frequency"] = 250;
  imu["accelerometer"] = {{"velocity-random-walk", 5.8e-4},
                          {"turn-on-bias-sigma", 0.05}};
  imu["gyroscope"] = {{"angle-random-walk", 5e-4},
                      {"turn-on-bias-sigma", 0.0025}};
  imu["orientation"] = {{"tilt-error-deg", 0.5}, {"heading-error-deg", 2}};
  // Its motors turn that fast when it hovers
  imu["vibration"] = {{"accelerometer", 0.51},
                      {"gyroscope", 0.5},
                      {"motor-speed", 5413},
                      {"propeller-blades", 2}};
  gps["update-frequency"] = 10;
  gps["update-latency"] = 0.12;
  gps["horizontal-noise-sigma"] = gps["vertical-noise-sigma"] = 0.05;
  gps["velocity-noise-sigma"] = 0.05;
  gps["horizontal-drift-sigma"] = 2;
  gps["vertical-drift-sigma"] = 2.5;
  barometer["pressure-factor-sigma"] = 1e-4;
  barometer["uncorrelated-noise-sigma"] = 1.2;
  json sensors = {imu, gps, barometer, magnetometer};
  for (auto& sensor : sensors) sensor["noise-seed"] = seed;
  return sensors;
}

// Its GPS is only off by about a centimeter
json GetRtkSensors() {
  json sensors = GetRealSensors();
  json& gps = sensors[1];
  gps["horizontal-noise-sigma"] = gps["vertical-noise-sigma"] = 0.003;
  gps["horizontal-drift-sigma"] = gps["vertical-drift-sigma"] = 0.01;
  gps["horizontal-drift-time-constant"] = 60;
  gps["vertical-drift-time-constant"] = 60;
  return sensors;
}

class SensorDrone : public FlownDrone {
 public:
  using Program = std::function<void(FlownDrone&)>;

  // It hovers at `start`. The program does something in every step. Some
  // sensors look at the surroundings.
  SensorDrone(ManualClock& clock, const json& sensors, const json& settings,
              const Vector3& wind = Vector3::Zero(),
              const Program& program = nullptr,
              projectairsim::Surroundings* surroundings = nullptr)
      : FlownDrone(MakeRobot(sensors, settings, surroundings), clock, wind, 1,
                   program),
        now_(clock.now) {
    on_step = [this, program] {
      if (program) program(*this);
      Compare();
    };
  }

  using SimpleFlightApi::GetGpsLocationEstimated;

  Kinematics Estimate() const { return GetKinematicsEstimated(); }
  Vector3 GetError() const {
    return Estimate().pose.position - body.Position();
  }

  bool FlyTo(const Vector3& goal, float speed) {
    return MoveToPosition(goal.x(), goal.y(), goal.z(), speed, 60,
                          DrivetrainType::MaxDegreeOfFreedom, true, 0, -1, 1,
                          now_);
  }
  // Tries out all kinds of moves
  bool FlyAround() {
    return FlyTo({20, 10, -25}, 5) && RotateToYaw(2, 20, 0.09f, 1, now_) &&
           MoveByVelocity(-4, 0, 1, 4, DrivetrainType::MaxDegreeOfFreedom, true,
                          0, now_) &&
           MoveOnPath({{10, 10, -20}, {0, 10, -22}, {0, 0, -20}}, 4, 60,
                      DrivetrainType::ForwardOnly, false, 0, -1, 1, now_);
  }
  bool LandAt(float ground) {
    body.ground = ground;
    return Land(60, now_);
  }
  bool TakeOff() { return Takeoff(20, now_); }
  bool HasLanded() const {
    return GetLandedState() == projectairsim::LandedState::Landed;
  }

  void Forget() {
    worst_place = worst_speed = worst_tilt = worst_heading = worst_height = 0;
    squared_speed_ = squared_turn_rate_ = squared_jolt_ = 0;
    steps_ = 0;
  }
  float MeanSpeedError() const { return std::sqrt(squared_speed_ / steps_); }
  float MeanTurnRateError() const {  // rad/s
    return std::sqrt(squared_turn_rate_ / steps_);
  }
  // How much the power of a rotor changes from step to step, 1 is full power
  float MeanJolt() const { return std::sqrt(squared_jolt_ / steps_ / 4); }

  // The largest errors of the estimate
  float worst_place = 0, worst_height = 0;  // m
  float worst_speed = 0;                    // m/s
  float worst_tilt = 0, worst_heading = 0;  // degrees

 private:
  static projectairsim::Robot MakeRobot(
      const json& sensors, const json& settings,
      projectairsim::Surroundings* surroundings) {
    auto robot = projectairsim::Scene::MakePathTestRobot(
        settings.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
        sensors.dump().c_str());
    if (surroundings != nullptr) robot.LetSensorsLookAt(surroundings);
    return robot;
  }

  void Compare() {
    const Kinematics estimate = Estimate();
    const Vector3 error = GetError();
    worst_place = std::max(worst_place, error.head<2>().norm());
    worst_height = std::max(worst_height, std::abs(error.z()));
    const float speed = (estimate.twist.linear - body.Velocity()).norm();
    worst_speed = std::max(worst_speed, speed);
    squared_speed_ += speed * speed;
    squared_turn_rate_ +=
        (estimate.twist.angular - body.state.twist.angular).squaredNorm();
    ++steps_;
    const auto& truth = body.state.pose.orientation;
    const Vector3 down(0, 0, 1);
    const float tilt = (estimate.pose.orientation.conjugate() * down -
                        truth.conjugate() * down)
                           .norm();
    worst_tilt = std::max(worst_tilt, tilt / kDegrees);
    const float heading = std::remainder(
        TransformUtils::ToRPY(estimate.pose.orientation)[2] - body.Heading(),
        360 * kDegrees);
    worst_heading = std::max(worst_heading, std::abs(heading) / kDegrees);
    for (int k = 0; k < 4; ++k) {
      const float power = GetControlSignals(k).at(0);
      squared_jolt_ += (power - power_[k]) * (power - power_[k]);
      power_[k] = power;
    }
  }

  const TimeNano& now_;
  double squared_speed_ = 0, squared_turn_rate_ = 0, squared_jolt_ = 0;
  int steps_ = 0;
  float power_[4] = {};
};

class FlyOnSensors : public ::testing::Test {
 protected:
  void SetUp() override { projectairsim::SimClock::Get(clock); }
  void TearDown() override {
    projectairsim::SimClock::Get(
        std::make_shared<projectairsim::RealTimeClock>());
  }

  std::shared_ptr<ManualClock> clock = std::make_shared<ManualClock>();
};

TEST_F(FlyOnSensors, IsOffUnlessAskedFor) {
  SensorDrone drone(*clock, GetRealSensors(), json::object());
  EXPECT_TRUE(drone.FlyAround());
  EXPECT_EQ(drone.worst_place, 0);
  EXPECT_EQ(drone.worst_height, 0);
  EXPECT_EQ(drone.worst_speed, 0);
  EXPECT_LT(drone.worst_tilt, 0.001f);
  EXPECT_TRUE(drone.GetReadyState().ReadyVal);
}

TEST_F(FlyOnSensors, NeedsAnImuAndAGps) {
  json disabled = GetDefaultSensors();
  disabled[1]["enabled"] = false;
  for (const json& sensors : {json::array(), json::array({GetSensor("imu")}),
                              json::array({GetSensor("gps")}), disabled}) {
    const auto robot = projectairsim::Scene::MakePathTestRobot(
        kOn.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
        sensors.dump().c_str());
    try {
      projectairsim::SimpleFlightApi api(robot, nullptr);
      ADD_FAILURE() << "accepts " << sensors;
    } catch (const projectairsim::Error& error) {
      const std::string message = error.what();
      EXPECT_NE(message.find("fly-on-sensors"), std::string::npos) << message;
      EXPECT_NE(message.find("GPS"), std::string::npos) << message;
      EXPECT_NE(message.find("IMU"), std::string::npos) << message;
    }
  }
}

TEST_F(FlyOnSensors, BeginsAtTheTruth) {
  const auto robot = projectairsim::Scene::MakePathTestRobot(
      kOn.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
      GetRealSensors().dump().c_str());
  projectairsim::SimpleFlightApi api(robot, nullptr);
  api.BeginUpdate();
  Kinematics truth;
  truth.pose.orientation = TransformUtils::ToQuaternion(0.1f, 0.2f, 2);
  truth.twist.linear = Vector3(1, 2, 3);
  truth.twist.angular = Vector3(0.1f, 0.2f, 0.3f);
  truth.accels.linear = Vector3(1, 0, 2);
  truth.contact_accels.linear = Vector3(0, 3, -4);  // something pushes it
  api.SetKinematics(&truth);
  const projectairsim::IMultirotorApi& multirotor = api;
  const Kinematics estimate = multirotor.GetKinematicsEstimated();
  EXPECT_LT(estimate.pose.orientation.angularDistance(truth.pose.orientation),
            0.001f);
  EXPECT_LT((estimate.twist.linear - truth.twist.linear).norm(), 0.001f);
  EXPECT_LT((estimate.twist.angular - truth.twist.angular).norm(), 0.001f);
  EXPECT_LT((estimate.accels.linear - Vector3(1, 3, -2)).norm(), 0.001f);
  api.EndUpdate();
}

TEST_F(FlyOnSensors, UsesTheFirstSensorOfEachType) {
  json sensors = GetDefaultSensors(), others = GetDefaultSensors();
  others[0]["accelerometer"] = {{"turn-on-bias", "3 3 3"}};
  others[0]["gyroscope"] = {{"turn-on-bias", "1 1 1"}};
  others[1]["vertical-drift-sigma"] = others[1]["horizontal-drift-sigma"] = 99;
  others[2]["uncorrelated-noise-sigma"] = 1e4;
  others[3]["noise-bias"] = "9 9 9";
  for (json& other : others) {
    other["id"] = "other_" + other["id"].get<std::string>();
    sensors.push_back(other);
  }
  SensorDrone drone(*clock, sensors, kPrecise, {0, 5, 0});
  EXPECT_TRUE(drone.FlyAround());
  EXPECT_LT(drone.worst_place, 0.03f);
  EXPECT_LT(drone.worst_height, 0.03f);
  EXPECT_LT(drone.worst_heading, 1);
}

// The parameter tells whether it flies with precise control
class FlyOnSensorsBothWays : public FlyOnSensors,
                             public ::testing::WithParamInterface<bool> {
 protected:
  json settings = GetParam() ? kPrecise : kOn;
  // Without precise control it does not get along with wind
  Vector3 wind = GetParam() ? Vector3(0, 5, 0) : Vector3(0, 0, 0);
};

TEST_P(FlyOnSensorsBothWays, KnowsItsStateWithExactSensors) {
  SensorDrone drone(*clock, GetDefaultSensors(), settings, wind);
  EXPECT_TRUE(drone.FlyAround());
  EXPECT_LT(drone.MeanTurnRateError(), 0.04f);
  EXPECT_LT(drone.worst_speed, 0.1f);
  EXPECT_TRUE(drone.LandAt(-19));
  EXPECT_LT(drone.worst_speed, 0.2f);  // Its IMU feels the ground for a moment
  EXPECT_LT(drone.worst_place, 0.03f);
  EXPECT_LT(drone.worst_height, 0.03f);
  EXPECT_LT(drone.worst_tilt, 0.5f);
  EXPECT_LT(drone.worst_heading, 1);
}

// The motors shake its IMU, but that should not make them nervous
TEST_P(FlyOnSensorsBothWays, KeepsItsRotorsCalm) {
  SensorDrone drone(*clock, GetRealSensors(), settings, wind);
  drone.Forget();
  drone.Wait(10);
  EXPECT_LT(drone.MeanJolt(), 0.03f);
}

TEST_P(FlyOnSensorsBothWays, KnowsItsStateWithoutBarometerAndMagnetometer) {
  json sensors = GetDefaultSensors();
  sensors.erase(3);
  sensors.erase(2);
  SensorDrone drone(*clock, sensors, settings, wind);
  EXPECT_TRUE(drone.FlyAround());
  EXPECT_LT(drone.worst_speed, 0.1f);
  EXPECT_TRUE(drone.LandAt(-19));
  EXPECT_LT(drone.worst_speed, 0.2f);  // Its IMU feels the ground for a moment
  EXPECT_LT(drone.worst_place, 0.03f);
  EXPECT_LT(drone.worst_height, 0.03f);
  EXPECT_LT(drone.worst_tilt, 0.5f);
  EXPECT_LT(drone.worst_heading, 1);
}

TEST_F(FlyOnSensors, KnowsItsHeadingHoweverItsCompassWorks) {
  for (const char* source : {"constant", "dipole", "wmm-table"}) {
    json sensors = GetDefaultSensors();
    sensors[3]["ref-source"] = source;
    sensors[3]["origin"] = {{"xyz", "0 0 0"}, {"rpy-deg", "10 20 130"}};
    SensorDrone drone(*clock, sensors, kPrecise);
    EXPECT_TRUE(drone.FlyTo({10, 0, -20}, 3));
    drone.RotateToYaw(2, 20, 0.05f, 1, clock->now);
    EXPECT_NEAR(drone.body.Heading(), 2, 0.1f) << source;
    EXPECT_LT(drone.worst_heading, 1) << source;
  }
}

// Its noise does not get smaller along with the field that it shows
TEST_F(FlyOnSensors, TrustsACompassLessThatShowsAWeakField) {
  json sensors = GetDefaultSensors();
  sensors[3]["scale-factor"] = 0.1;
  sensors[3]["noise-sigma"] = "0.02 0.02 0.02";
  SensorDrone drone(*clock, sensors, kPrecise);
  drone.Wait(30);
  EXPECT_LT(drone.worst_heading, 3);
}

TEST_F(FlyOnSensors, NeedsACompassThatShowsTheField) {
  json sensors = GetDefaultSensors();
  sensors[3]["scale-factor"] = 0;
  const auto robot = projectairsim::Scene::MakePathTestRobot(
      kOn.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
      sensors.dump().c_str());
  try {
    projectairsim::SimpleFlightApi api(robot, nullptr);
    ADD_FAILURE() << "accepts it";
  } catch (const projectairsim::Error& error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("scale-factor"), std::string::npos) << message;
  }
}

TEST_F(FlyOnSensors, KnowsThatItsImuIsLate) {
  json sensors = GetDefaultSensors();
  sensors[0]["update-latency"] = 0.006;
  SensorDrone drone(*clock, sensors, kPrecise, {0, 5, 0});
  EXPECT_TRUE(drone.FlyTo({20, 10, -25}, 5));
  EXPECT_LT(drone.worst_tilt, 0.5f);
}

// The GPS can't tell where a drone points to that hovers calmly
TEST_F(FlyOnSensors, TakesTheHeadingOfTheImuWithoutAMagnetometer) {
  json sensors = GetDefaultSensors();
  sensors.erase(3);
  sensors[0]["gyroscope"] = {{"turn-on-bias", "0 0 0.002"}};
  SensorDrone drone(*clock, sensors, kPrecise);
  drone.Wait(60);
  EXPECT_LT(drone.worst_heading, 1);
}

TEST_F(FlyOnSensors, AveragesTheNoiseOfTheGps) {
  json sensors = GetDefaultSensors();
  sensors.erase(2);
  for (const char* noise : {"horizontal-noise-sigma", "vertical-noise-sigma",
                            "velocity-noise-sigma"})
    sensors[1][noise] = 0.5;
  SensorDrone drone(*clock, sensors, kPrecise);
  drone.Wait(5);
  drone.Forget();
  drone.Wait(30);
  EXPECT_LT(drone.worst_place, 0.15f);
  EXPECT_LT(drone.worst_height, 0.15f);
  EXPECT_LT(drone.worst_speed, 0.2f);
}

// It says at first that it is not exact yet, but that does not change its
// errors
TEST_F(FlyOnSensors, BelievesAnOrdinaryGpsFromTheStart) {
  json sensors = GetRealSensors();
  sensors[1].update({{"eph-initial", 50},
                     {"eph-final", 1},
                     {"eph-time-constant", 1e4},
                     {"eph-min-3d", 100},
                     {"horizontal-drift-sigma", 0}});
  SensorDrone drone(*clock, sensors, kPrecise);
  drone.Wait(60);
  EXPECT_LT(drone.worst_place, 0.3f);
}

TEST_F(FlyOnSensors, KnowsItsHeightBetterWithABarometer) {
  float height_error[2] = {0, 0};  // The sum of the largest ones
  for (const bool has_barometer : {false, true}) {
    for (int seed = 1; seed <= 3; ++seed) {
      json sensors = GetRealSensors(seed);
      sensors[1]["velocity-noise-sigma"] = 0.5;
      if (!has_barometer) sensors.erase(2);
      SensorDrone drone(*clock, sensors, kPrecise);
      drone.Wait(60);
      height_error[has_barometer] += drone.worst_height;
    }
  }
  EXPECT_LT(height_error[1], 0.5f * height_error[0]);
}

TEST_P(FlyOnSensorsBothWays, FliesOnWhatRealSensorsTell) {
  for (int seed = 1; seed <= 4; ++seed) {
    SensorDrone drone(*clock, GetRealSensors(seed), settings, wind);
    drone.Forget();  // the time before the GPS was ready
    EXPECT_TRUE(drone.FlyAround());
    // It believes that it has arrived
    const Vector3 goal(0, 0, -20);
    drone.Wait(5);
    EXPECT_LT((drone.Estimate().pose.position - goal).norm(), 1);
    // But it is as far away as the GPS is off
    EXPECT_GT(drone.worst_place, 0.2f) << "should not know the truth";
    EXPECT_LT(drone.worst_place, 8);
    EXPECT_LT(drone.worst_height, 1);
    EXPECT_LT(drone.MeanSpeedError(), 0.1f);
    EXPECT_LT(drone.worst_tilt, 1);
    EXPECT_LT(drone.worst_heading, 3);
  }
}

TEST_P(FlyOnSensorsBothWays, TakesOffAndLandsWithRealSensors) {
  for (int seed = 1; seed <= 6; ++seed) {
    SensorDrone drone(*clock, GetRealSensors(seed), settings, wind);
    EXPECT_TRUE(drone.LandAt(-19)) << seed;
    // It stays on the ground, although its GPS drifts
    drone.highest = 0;
    drone.Wait(120);
    EXPECT_EQ(drone.highest, -19) << seed;
    // Without precise control it only notices the ground once it is disarmed
    if (!GetParam()) drone.Disarm();
    drone.Wait(1);
    EXPECT_TRUE(drone.HasLanded()) << seed;
    if (!GetParam()) drone.Arm(clock->now);
    // Standing there with idle rotors is not flying
    drone.Wait(1);
    EXPECT_TRUE(drone.HasLanded()) << seed;
    EXPECT_TRUE(drone.TakeOff()) << seed;
    drone.Wait(1);
    EXPECT_FALSE(drone.HasLanded()) << seed;
    EXPECT_LT(drone.body.Position().z(), -20) << seed;
  }
}

TEST_P(FlyOnSensorsBothWays, KeepsItsRotorsStillWhileItIsDisarmed) {
  json sensors = GetRealSensors();
  sensors[0]["gyroscope"] = {{"angle-random-walk", 0.01}};  // very noisy
  SensorDrone drone(*clock, sensors, settings, wind);
  EXPECT_TRUE(drone.LandAt(-19));
  drone.Disarm();
  drone.Wait(1);
  float most = 0;
  drone.on_step = [&] {
    for (int rotor = 0; rotor < 4; ++rotor)
      most = std::max(most, drone.GetControlSignals(rotor).at(0));
  };
  drone.Wait(5);
  EXPECT_EQ(most, 0);
}

// Most of the example robots have a gyro this noisy
TEST_P(FlyOnSensorsBothWays, NoticesTheGroundWithANoisyGyro) {
  json sensors = GetDefaultSensors();
  sensors[0]["gyroscope"] = {{"angle-random-walk", 0.0123}};
  for (int seed = 1; seed <= 4; ++seed) {
    sensors[0]["noise-seed"] = seed;
    SensorDrone drone(*clock, sensors, settings, wind);
    drone.on_step = [&] { EXPECT_FALSE(drone.HasLanded()); };
    EXPECT_TRUE(drone.FlyAround());
    drone.on_step = [] {};
    EXPECT_TRUE(drone.LandAt(-19)) << seed;
    if (!GetParam()) drone.Disarm();
    drone.Wait(1);
    EXPECT_TRUE(drone.HasLanded()) << seed;
  }
}

INSTANTIATE_TEST_SUITE_P(Control, FlyOnSensorsBothWays, ::testing::Bool(),
                         [](const auto& test) {
                           return test.param ? "Precise" : "AsBefore";
                         });

TEST_F(FlyOnSensors, StaysInPlaceWithAnRtkGps) {
  SensorDrone drone(*clock, GetRtkSensors(), kPrecise, {0, 5, 0});
  EXPECT_TRUE(drone.FlyTo(drone.start, 1));
  drone.Wait(5);
  float worst = 0;
  drone.on_step = [&] {
    worst = std::max(worst, (drone.body.Position() - drone.start).norm());
  };
  drone.Wait(60);
  EXPECT_LT(worst, 0.08f);
}

// Precise control takes a jump of 0.1 m for being moved by hand, and gives up
// its goal
TEST_F(FlyOnSensors, DoesNotJumpWithASlowGps) {
  for (int seed = 1; seed <= 3; ++seed) {
    json sensors = GetRealSensors(seed);
    sensors[1]["update-frequency"] = 1;
    SensorDrone drone(*clock, sensors, kPrecise, {0, 5, 0});
    EXPECT_TRUE(drone.FlyTo(drone.start, 1)) << seed;
    drone.Wait(5);
    float largest_jump = 0;
    Kinematics last = drone.Estimate();
    drone.on_step = [&] {
      const Kinematics estimate = drone.Estimate();
      const Vector3 way = last.twist.linear * QuadBody::kStep;
      largest_jump =
          std::max(largest_jump,
                   (estimate.pose.position - last.pose.position - way).norm());
      last = estimate;
    };
    drone.Wait(120);
    EXPECT_LT(largest_jump, 0.02f) << seed;
    EXPECT_LT((last.pose.position - drone.start).norm(), 0.5f) << seed;
  }
}

TEST_F(FlyOnSensors, DoesNotThinkThatItHasLandedWhileItHovers) {
  for (int seed = 1; seed <= 3; ++seed) {
    SensorDrone drone(*clock, GetRealSensors(seed), kPrecise, {0, 5, 0});
    int landed = 0;
    drone.on_step = [&] { landed += drone.HasLanded(); };
    drone.Wait(120);
    EXPECT_EQ(landed, 0) << seed;
    EXPECT_NEAR(drone.body.Position().z(), -20, 0.7f) << seed;
  }
}

// In side wind it leans until it touches the ground, which puts it level at
// once. Its IMU does not feel that turn, and with some physics it does not feel
// either how the ground stops it.
TEST_F(FlyOnSensors, KnowsThatItStandsStillAfterTouchdown) {
  for (const bool tells_hits : {true, false}) {
    SCOPED_TRACE(tells_hits ? "the IMU feels it" : "the IMU misses it");
    SensorDrone drone(*clock, GetRealSensors(), kPrecise, {0, 8, 0});
    EXPECT_GT(drone.body.Lean(), 10 * kDegrees);
    drone.body.tells_hits = tells_hits;
    drone.body.ground = -19;
    while (drone.body.Position().z() < -19) {
      drone.MoveByVelocity(0, 0, 1, 0.1f, DrivetrainType::MaxDegreeOfFreedom,
                           true, 0, clock->now);
    }
    drone.Wait(0.1f);
    EXPECT_LT(drone.body.Lean(), 0.1f * kDegrees);
    drone.Forget();
    drone.Wait(2);
    EXPECT_LT(drone.worst_tilt, 1);
    EXPECT_LT(drone.worst_speed, 0.15f);
  }
}

// Something hits it and turns it by a few degrees within a step. Its IMU feels
// that, so nobody has to tell it again.
TEST_F(FlyOnSensors, KnowsHowAHitHasTurnedIt) {
  for (const Vector3& knock : {Vector3(0.05f, 0, 0), Vector3(0, -0.04f, 0.03f),
                               Vector3(0.007f, 0, 0)}) {
    SCOPED_TRACE(knock.transpose());
    SensorDrone drone(*clock, GetRealSensors(), kPrecise);
    for (int i = 0; i < 5; ++i) {
      drone.body.knock = knock;
      drone.Wait(0.02f);  // until the next reading
      drone.Forget();
      drone.Wait(0.5f);
      EXPECT_LT(drone.worst_tilt, 1);
      EXPECT_LT(drone.worst_heading, 1.5f);
    }
  }
}

// Their last reading is still there, but must not count again and again
TEST_F(FlyOnSensors, IgnoresSensorsThatHaveStopped) {
  for (const int stopped : {1, 2, 3}) {  // GPS, barometer and magnetometer
    for (const int seed : {1, 2, 3}) {
      SensorDrone drone(*clock, GetRealSensors(seed), kPrecise);
      drone.Wait(5);
      drone.SetFault(stopped, "stop");
      drone.Forget();
      EXPECT_TRUE(drone.FlyTo({0, 0, -40}, 5));
      EXPECT_TRUE(drone.RotateToYaw(2, 20, 0.09f, 1, clock->now));
      EXPECT_LT(drone.worst_place, 8) << stopped;
      EXPECT_LT(drone.worst_height, 0.3f) << stopped;
      EXPECT_LT(drone.worst_heading, 5) << stopped;
    }
  }
}

// Its IMU is not good enough to hold its speed for long
TEST_F(FlyOnSensors, KeepsLevelWhenItDoesNotKnowWhereItIs) {
  const Vector3 wind(0, 3, 0);
  for (const int seed : {1, 2, 3}) {
    SensorDrone drone(*clock, GetRealSensors(seed), kPrecise, wind);
    drone.Wait(5);
    drone.SetFault(1, "stop");
    drone.Wait(4.5f);
    EXPECT_TRUE(drone.GetReadyState().ReadyVal);
    EXPECT_LT((drone.body.Position() - drone.start).norm(), 5) << seed;
    drone.Wait(1);
    EXPECT_FALSE(drone.GetReadyState().ReadyVal);
    drone.Wait(10);
    drone.Forget();
    float most_lean = 0, worst_speed = 0;
    for (int i = 0; i < 60; ++i) {
      drone.Wait(1);
      most_lean = std::max(most_lean, drone.body.Lean() / kDegrees);
      worst_speed =
          std::max(worst_speed, (drone.body.Velocity() - wind).norm());
    }
    EXPECT_LT(most_lean, 3) << seed;
    EXPECT_LT(worst_speed, 1.5f) << seed;
    EXPECT_LT(drone.worst_height, 0.5f) << seed;
    EXPECT_NEAR(drone.body.Position().z(), drone.start.z(), 0.5f) << seed;

    // It does not rush back
    drone.SetFault(1, "none");
    drone.Wait(10);
    EXPECT_TRUE(drone.GetReadyState().ReadyVal);
    const Vector3 there = drone.Estimate().pose.position;
    EXPECT_GT((there - drone.start).norm(), 100);
    drone.Wait(20);
    EXPECT_LT((drone.Estimate().pose.position - there).norm(), 0.3f) << seed;
  }
}

TEST_F(FlyOnSensors, FliesBackToItsPlaceWithoutPreciseControl) {
  SensorDrone drone(*clock, GetRealSensors(), kOn, {0, 3, 0});
  drone.Wait(5);
  const Vector3 before = drone.Estimate().pose.position;
  drone.SetFault(1, "stop");
  drone.Wait(20);
  EXPECT_LT(drone.body.Lean(), 3 * kDegrees);
  EXPECT_GT((drone.body.Position() - before).norm(), 30);
  drone.SetFault(1, "none");
  drone.Wait(30);
  EXPECT_LT((drone.Estimate().pose.position - before).norm(), 0.5f);
}

TEST_F(FlyOnSensors, GoesOnWithItsMoveWhenItKnowsItsPlaceAgain) {
  TimeNano left_at = std::numeric_limits<TimeNano>::max();
  const auto fail = [&](FlownDrone& drone) {
    if (clock->now - left_at == 4'500'000'000) drone.SetFault(1, "stop");
    if (clock->now - left_at == 18'000'000'000) drone.SetFault(1, "none");
  };
  SensorDrone drone(*clock, GetRealSensors(), kPrecise, {0, 3, 0}, fail);
  drone.Wait(5);
  left_at = clock->now;
  EXPECT_TRUE(drone.FlyTo({80, 0, -20}, 5));
  EXPECT_GT(clock->now - left_at, 20'000'000'000);  // It would need 17 s
  drone.Wait(5);
  EXPECT_LT((drone.Estimate().pose.position - Vector3(80, 0, -20)).norm(),
            0.3f);
}

TEST_F(FlyOnSensors, DoesNotTumbleIfItHasNeverKnownWhereItIs) {
  for (const int seed : {1, 2, 3, 4, 5, 6}) {
    json sensors = GetRealSensors(seed);
    sensors[1]["eph-time-constant"] = 1e6;  // It never finds its position
    SensorDrone drone(*clock, sensors, kPrecise, {0, 3, 0});
    float most_lean = 0;
    for (int i = 0; i < 60; ++i) {
      drone.Wait(1);
      most_lean = std::max(most_lean, drone.body.Lean() / kDegrees);
    }
    EXPECT_LT(most_lean, 10) << seed;
    EXPECT_LT(drone.fastest, 7) << seed;
    EXPECT_FALSE(drone.GetReadyState().ReadyVal);
  }
}

TEST_F(FlyOnSensors, FollowsWhatItCanWithoutAPosition) {
  for (const json& settings : {kPrecise, kOn}) {
    SensorDrone drone(*clock, GetRealSensors(), settings);
    drone.SetFault(1, "stop");
    drone.Wait(15);
    // Not sideways, but up, and to another heading
    const Vector3 before = drone.body.Position();
    drone.MoveByVelocity(8, 0, -1, 5, DrivetrainType::MaxDegreeOfFreedom, true,
                         0, clock->now);
    EXPECT_LT(drone.body.Lean(), 3 * kDegrees);
    EXPECT_LT((drone.body.Position() - before).head<2>().norm(), 5);
    EXPECT_NEAR(drone.body.Position().z(), before.z() - 5, 1.5f);
    drone.MoveByVelocityBodyFrame(
        8, 0, 0, 3, DrivetrainType::MaxDegreeOfFreedom, true, 0, clock->now);
    EXPECT_LT(drone.body.Lean(), 3 * kDegrees);
    EXPECT_TRUE(drone.RotateToYaw(2, 20, 0.09f, 1, clock->now));
    EXPECT_NEAR(drone.body.Heading(), 2, 0.15f);
    drone.MoveByRollPitchYawZ(0, -0.2f, 2, drone.body.Position().z(), 3,
                              clock->now);
    EXPECT_NEAR(drone.body.Lean(), 0.2f, 0.05f);
    // It can land, and knows its speed again as it stands there
    EXPECT_TRUE(drone.LandAt(drone.body.Position().z() + 3));
    if (settings == kPrecise) EXPECT_TRUE(drone.HasLanded());
    drone.Wait(3);
    EXPECT_TRUE(drone.GetReadyState().ReadyVal);
  }
}

// Finds out where a drone is, but takes a while for it, like a SLAM
class OtherProgram {
 public:
  explicit OtherProgram(const ManualClock& clock, double noise = 0.03,
                        int delay = 33)
      : clock_(clock), noise_(noise), delay_(delay) {}

  void operator()(FlownDrone& drone) {
    const auto& pose = drone.body.state.pose;
    seen_.push_back({clock_.now, ToMap(pose.position),
                     TransformUtils::ToRPY(pose.orientation).z() + turn});
    if (static_cast<int>(seen_.size()) <= delay_) return;
    const Seen& seen = seen_[seen_.size() - 1 - delay_];
    if (is_off || seen_.size() % 17 != 0) return;
    std::vector<double> position;
    for (int axis = 0; axis < (knows_height ? 3 : 2); ++axis)
      position.push_back(seen.position[axis] + noise_ * normal_(random_));
    std::vector<double> heading;
    if (knows_heading) heading = {seen.heading + noise_ * normal_(random_)};
    was_useful = drone.SendExternalPosition(position, heading, seen.time,
                                            noise_, noise_);
  }

  // Where a place is on the map of the program
  Eigen::Vector3d ToMap(const Vector3& place) const {
    return Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ()) *
               place.cast<double>() +
           offset;
  }

  // Where its map begins, and how far it is turned
  Eigen::Vector3d offset = Eigen::Vector3d::Zero();
  double turn = 0;  // rad
  bool knows_height = true, knows_heading = true, is_off = false;
  bool was_useful = false;

 private:
  struct Seen {
    TimeNano time;
    Eigen::Vector3d position;
    double heading;
  };

  const ManualClock& clock_;
  const double noise_;
  const int delay_;  // steps
  std::vector<Seen> seen_;
  std::mt19937 random_{1};
  std::normal_distribution<double> normal_;
};

json GetSensorsForIndoors(int seed = 1) {
  const json sensors = GetRealSensors(seed);
  return {sensors[0], sensors[2]};  // IMU and barometer
}

const json kExternal = {{"fly-on-sensors", true},
                        {"precise-control", true},
                        {"position-source", "external"}};

TEST_F(FlyOnSensors, FliesOnPositionsFromAnotherProgram) {
  for (const int seed : {1, 3, 5}) {
    for (const bool knows_height : {true, false}) {
      for (const bool knows_heading : {true, false}) {
        SCOPED_TRACE(std::to_string(seed) + (knows_height ? " height" : "") +
                     (knows_heading ? " heading" : ""));
        OtherProgram program(*clock);
        program.knows_height = knows_height;
        program.knows_heading = knows_heading;
        SensorDrone drone(*clock, GetSensorsForIndoors(seed), kExternal,
                          Vector3::Zero(), std::ref(program));
        EXPECT_TRUE(program.was_useful);
        EXPECT_TRUE(drone.GetReadyState().ReadyVal);
        drone.Forget();
        EXPECT_TRUE(drone.FlyAround());
        EXPECT_LT(drone.worst_place, 0.08f);
        EXPECT_LT(drone.worst_height, knows_height ? 0.05f : 0.4f);
        EXPECT_LT(drone.worst_speed, knows_heading ? 0.15f : 0.3f);
        EXPECT_LT(drone.worst_tilt, 1.5f);
        EXPECT_LT(drone.worst_heading, knows_heading ? 1.2f : 8);
      }
    }
  }
}

// It does not know where the drone has started, and draws a map of its own. A
// GPS and a compass would tell the drone something else.
TEST_F(FlyOnSensors, FliesOnTheMapOfTheOtherProgram) {
  for (const double turn : {-3.0, -1.0, 0.0, 2.0}) {
    OtherProgram program(*clock);
    program.offset = Eigen::Vector3d(10, -7, 5);
    program.turn = turn;
    SensorDrone drone(*clock,
                      turn < 0 ? GetRealSensors() : GetSensorsForIndoors(),
                      kExternal, Vector3::Zero(), std::ref(program));
    EXPECT_TRUE(drone.FlyTo({5, 8, -22}, 3));
    drone.Wait(5);
    const Eigen::Vector3d goal(5, 8, -22);
    EXPECT_LT((program.ToMap(drone.body.Position()) - goal).norm(), 0.1);
    const auto pose = drone.Estimate().pose;
    EXPECT_LT((pose.position.cast<double>() - goal).norm(), 0.1);
    const double turned =
        TransformUtils::ToRPY(pose.orientation).z() -
        TransformUtils::ToRPY(drone.body.state.pose.orientation).z();
    EXPECT_NEAR(std::remainder(turned - turn, 2 * M_PI), 0, 0.03) << turn;
  }
}

// The simulated IMU knows its heading better than a real one could
TEST_F(FlyOnSensors, DoesNotUseTheHeadingOfTheImuWithoutAGps) {
  float headings[2];
  for (const bool is_wrong : {false, true}) {
    json sensors = GetSensorsForIndoors();
    sensors[0]["orientation"]["heading-error-deg"] = is_wrong ? 40 : 0;
    clock->now = 0;
    OtherProgram program(*clock);
    program.knows_heading = false;
    SensorDrone drone(*clock, sensors, kExternal, Vector3::Zero(),
                      std::ref(program));
    drone.Wait(10);
    headings[is_wrong] = drone.worst_heading;
  }
  EXPECT_EQ(headings[0], headings[1]);
}

TEST_F(FlyOnSensors, TakesTheHeadingOfItsCompassIfTheProgramTellsNone) {
  json sensors = GetRealSensors();
  sensors[0]["gyroscope"]["turn-on-bias-sigma"] = 0.02;
  OtherProgram program(*clock);
  program.knows_heading = false;
  SensorDrone drone(*clock, sensors, kExternal, Vector3::Zero(),
                    std::ref(program));
  drone.Forget();
  drone.Wait(20);
  EXPECT_LT(drone.worst_heading, 3);

  // Until the program tells one, and again after somebody has moved the drone
  program.knows_heading = true;
  drone.Wait(1);
  drone.body.state = Kinematics();
  drone.body.state.pose.position = Vector3(0, 0, -50);
  drone.Wait(0.003f);
  program.knows_heading = false;
  drone.Forget();
  drone.Wait(20);
  EXPECT_LT(drone.worst_heading, 3);
}

TEST_F(FlyOnSensors, BelievesAsMuchAsTheOtherProgramDoes) {
  for (const double noise : {0.001, 1.0}) {
    OtherProgram program(*clock);
    SensorDrone drone(*clock, GetSensorsForIndoors(), kExternal,
                      Vector3::Zero(), std::ref(program));
    program.is_off = true;
    const auto before = drone.Estimate().pose;
    const float heading = TransformUtils::ToRPY(before.orientation).z();
    EXPECT_TRUE(drone.SendExternalPosition(
        {before.position.x() + 0.2, before.position.y()}, {heading + 0.2}, -1,
        noise, noise));
    drone.Wait(0.3f);
    const auto after = drone.Estimate().pose;
    const float moved = after.position.x() - before.position.x();
    const float turned = TransformUtils::ToRPY(after.orientation).z() - heading;
    if (noise < 0.1) {
      EXPECT_NEAR(moved, 0.2, 0.06);
      EXPECT_NEAR(turned, 0.2, 0.03);
    } else {
      EXPECT_NEAR(moved, 0, 0.03);
      EXPECT_NEAR(turned, 0, 0.03);
    }
  }
}

TEST_F(FlyOnSensors, TrustsPositionsThatAreNearlyExact) {
  for (const double noise : {1e-3, 1e-9}) {
    OtherProgram program(*clock, noise, 0);
    SensorDrone drone(*clock, GetSensorsForIndoors(), kExternal,
                      Vector3::Zero(), std::ref(program));
    drone.Forget();
    EXPECT_TRUE(drone.FlyAround());
    EXPECT_LT(drone.worst_place, 0.02f);
    EXPECT_LT(drone.worst_height, 0.02f);
    EXPECT_LT(drone.worst_heading, 1.2f);
  }
}

TEST_F(FlyOnSensors, SurvivesWhenTheOtherProgramLosesTrackForAWhile) {
  OtherProgram program(*clock);
  SensorDrone drone(*clock, GetSensorsForIndoors(), kExternal, Vector3::Zero(),
                    std::ref(program));
  drone.Wait(20);
  drone.Forget();
  program.is_off = true;
  drone.Wait(3);
  EXPECT_LT(drone.worst_place, 0.5f);
  EXPECT_TRUE(drone.GetReadyState().ReadyVal);
  program.is_off = false;
  drone.Wait(3);
  drone.Forget();
  drone.Wait(10);
  EXPECT_LT(drone.worst_place, 0.06f);
}

TEST_F(FlyOnSensors, TellsWhichPositionsItDoesNotUse) {
  SensorDrone drone(*clock, GetSensorsForIndoors(), kExternal);
  EXPECT_FALSE(drone.GetReadyState().ReadyVal);
  EXPECT_FALSE(drone.GetReadyState().ReadyMessage.empty());
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInfinity = std::numeric_limits<double>::infinity();
  using Numbers = std::vector<double>;
  const TimeNano now = clock->now;
  const auto send = [&](const Numbers& position, const Numbers& heading = {},
                        TimeNano time = -1, double position_noise = 0.1,
                        double heading_noise = 0.1) {
    return drone.SendExternalPosition(position, heading, time, position_noise,
                                      heading_noise);
  };
  using projectairsim::Error;
  EXPECT_THROW(send({}), Error);
  EXPECT_THROW(send({1}), Error);
  EXPECT_THROW(send({1, 2, 3, 4}), Error);
  EXPECT_THROW(send({1, kNan}), Error);
  EXPECT_THROW(send({1, 2, kInfinity}), Error);
  EXPECT_THROW(send({1, 2}, {1, 2}), Error);
  EXPECT_THROW(send({1, 2}, {kNan}), Error);
  for (const double noise : {0.0, -1.0, kNan, kInfinity}) {
    EXPECT_THROW(send({1, 2}, {}, -1, noise), Error) << noise;
    EXPECT_THROW(send({1, 2}, {}, -1, 0.1, noise), Error) << noise;
  }
  EXPECT_THROW(send({1, 2}, {}, now + 1), Error);
  drone.Wait(0.1f);
  EXPECT_FALSE(drone.GetReadyState().ReadyVal);

  drone.Wait(2);
  const TimeNano later = clock->now;
  EXPECT_FALSE(send({0, 0}, {}, later - 1'010'000'000));
  drone.Wait(0.1f);
  EXPECT_FALSE(drone.GetReadyState().ReadyVal);
  EXPECT_TRUE(send({0, 0}, {}, later - 800'000'000));
  EXPECT_TRUE(send({0, 0}));
  drone.Wait(0.1f);
  EXPECT_TRUE(drone.GetReadyState().ReadyVal);
}

// What the program saw before says nothing about the new place
TEST_F(FlyOnSensors, ForgetsOldPositionsAfterSetPose) {
  OtherProgram program(*clock);
  SensorDrone drone(*clock, GetSensorsForIndoors(), kExternal, Vector3::Zero(),
                    std::ref(program));
  const TimeNano before = clock->now;
  program.is_off = true;
  // This one is still waiting for the next step
  EXPECT_TRUE(drone.SendExternalPosition({50, 50, 50}, {}, before, 0.1, 0.1));
  const Vector3 there(-30, 40, -25);
  drone.body.state = Kinematics();
  drone.body.state.pose.position = there;
  drone.Forget();
  drone.Wait(0.1f);
  EXPECT_FALSE(drone.SendExternalPosition({0, 0, 0}, {}, before, 0.1, 0.1));
  EXPECT_LT(drone.worst_place, 0.1f);
  EXPECT_LT(drone.worst_height, 0.1f);
  program.is_off = false;
  drone.Wait(5);
  EXPECT_LT((drone.body.Position() - there).norm(), 0.3f)
      << drone.body.Position().transpose();
  EXPECT_LT(drone.worst_place, 0.2f);
}

TEST_F(FlyOnSensors, NeedsAnImuButNoGpsForPositionsFromAnotherProgram) {
  for (const json& sensors : {json::array(), json::array({GetSensor("gps")})}) {
    const auto robot = projectairsim::Scene::MakePathTestRobot(
        kExternal.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
        sensors.dump().c_str());
    try {
      projectairsim::SimpleFlightApi api(robot, nullptr);
      ADD_FAILURE() << "accepts " << sensors;
    } catch (const projectairsim::Error& error) {
      const std::string message = error.what();
      EXPECT_NE(message.find("no enabled IMU"), std::string::npos) << message;
      EXPECT_EQ(message.find("GPS"), std::string::npos) << message;
    }
  }
}

TEST_F(FlyOnSensors, OnlyTakesPositionsIfItIsToldTo) {
  SensorDrone drone(*clock, GetRealSensors(), kPrecise);
  EXPECT_THROW(drone.SendExternalPosition({0, 0}, {}, -1, 0.1, 0.1),
               projectairsim::Error);
  for (const json& settings :
       {json{{"position-source", "external"}},  // It knows the truth
        json{{"position-source", "optical-flow"}},
        json{{"position-source", "slam"}, {"fly-on-sensors", true}},
        json{{"position-source", ""}}}) {
    const auto robot = projectairsim::Scene::MakePathTestRobot(
        settings.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
        GetRealSensors().dump().c_str());
    try {
      projectairsim::SimpleFlightApi api(robot, nullptr);
      ADD_FAILURE() << "accepts " << settings;
    } catch (const projectairsim::Error& error) {
      const std::string message = error.what();
      EXPECT_NE(message.find("position-source"), std::string::npos) << message;
    }
  }
}

// A camera and a distance sensor below the drone see the ground, which is 2 m
// lower than the start
class FlyOnOpticalFlow : public FlyOnSensors {
 protected:
  FlyOnOpticalFlow() {
    surroundings.GetThings().Add("Ground");
    surroundings.Add(ground);
    ground->depth = -18;
  }

  // In a building, so without a GPS
  static json GetSensors(int seed = 1) {
    json flow = GetSensor("optical-flow"),
         distance = GetSensor("distance-sensor");
    flow["origin"] = {{"xyz", "0.1 0 0.03"}, {"rpy-deg", "0 -90 0"}};
    flow["flow-noise-sigma"] = 0.1;
    distance["origin"] = {{"xyz", "-0.1 0 0.03"}, {"rpy-deg", "0 -90 0"}};
    distance["report-frequency"] = 50;
    distance["min-distance"] = 0.1;
    distance["max-distance"] = 12;
    distance["range-noise-sigma"] = distance["range-noise-sigma-max"] = 0.02;
    flow["noise-seed"] = distance["noise-seed"] = seed;
    const json sensors = GetRealSensors(seed);
    return {sensors[0], sensors[2], sensors[3], flow, distance};
  }

  // Also with a GPS, which hears nothing through walls and roofs
  static json GetSensorsWithGps(int seed = 1) {
    json sensors = GetSensors(seed), gps = GetRealSensors(seed)[1];
    gps["needs-open-sky"] = true;
    gps["eph-final"] = 0.7;
    gps["epv-final"] = 1.1;
    sensors.push_back(gps);
    return sensors;
  }

  const json kSettings = {{"fly-on-sensors", true},
                          {"precise-control", true},
                          {"position-source", "optical-flow"}};
  std::shared_ptr<FlatGround> ground = std::make_shared<FlatGround>();
  projectairsim::Surroundings surroundings;
};

TEST_F(FlyOnOpticalFlow, HoldsItsPlace) {
  for (const int seed : {1, 3, 5}) {
    SensorDrone drone(*clock, GetSensors(seed), kSettings, Vector3(2, -1, 0),
                      nullptr, &surroundings);
    EXPECT_TRUE(drone.GetReadyState().ReadyVal);
    float furthest = 0;
    drone.on_step = [&] {
      furthest =
          std::max(furthest, (drone.body.Position() - drone.start).norm());
    };
    drone.Wait(60);
    EXPECT_LT(furthest, 0.6f) << seed;
  }
}

// Only the noise of the flow makes it wander about
TEST_F(FlyOnOpticalFlow, HardlyMovesWithAGoodCamera) {
  json sensors = GetSensors();
  sensors[3]["flow-noise-sigma"] = 0;
  SensorDrone drone(*clock, sensors, kSettings, Vector3(2, -1, 0), nullptr,
                    &surroundings);
  drone.Wait(60);
  EXPECT_LT((drone.body.Position() - drone.start).norm(), 0.1f);
}

TEST_F(FlyOnOpticalFlow, FliesAround) {
  for (const int seed : {1, 3, 5}) {
    SensorDrone drone(*clock, GetSensors(seed), kSettings, Vector3::Zero(),
                      nullptr, &surroundings);
    drone.Forget();
    EXPECT_TRUE(drone.FlyAround());
    EXPECT_LT(drone.worst_place, 0.7f) << seed;
    EXPECT_LT(drone.worst_height, 0.2f) << seed;
    EXPECT_LT(drone.worst_speed, 0.3f) << seed;
    EXPECT_LT(drone.worst_tilt, 1.2f) << seed;
  }
}

// On the ground its sensors are too close to see anything
TEST_F(FlyOnOpticalFlow, TakesOffAndLands) {
  for (const int seed : {1, 3, 5}) {
    SensorDrone drone(*clock, GetSensors(seed), kSettings, Vector3(1, 1, 0),
                      nullptr, &surroundings);
    EXPECT_TRUE(drone.LandAt(-18.08f)) << seed;
    drone.Wait(60);
    EXPECT_TRUE(drone.HasLanded()) << seed;
    EXPECT_FLOAT_EQ(drone.body.Position().z(), -18.08f) << seed;
    EXPECT_TRUE(drone.TakeOff()) << seed;
    const Vector3 error = drone.GetError();
    EXPECT_TRUE(drone.FlyTo({3, -2, -20}, 1)) << seed;
    EXPECT_LT((drone.GetError() - error).norm(), 0.4f) << seed;
    EXPECT_LT(error.norm(), 0.6f) << seed;
  }
}

// It has no barometer. The floor tells how high it is, but not the table.
TEST_F(FlyOnOpticalFlow, KeepsItsHeightAboveATable) {
  json sensors = GetSensors();
  sensors.erase(1);
  const auto fly_over = [this](const FlownDrone& drone) {
    const float north = drone.body.Position().x();
    ground->depth = north > 1 && north < 3 ? -18.8 : -18;
  };
  SensorDrone drone(*clock, sensors, kSettings, Vector3::Zero(), fly_over,
                    &surroundings);
  drone.Forget();
  EXPECT_TRUE(drone.FlyTo({5, 0, -20}, 1));
  EXPECT_TRUE(drone.FlyTo({0, 0, -20}, 1));
  EXPECT_LT(drone.worst_height, 0.12f);
  EXPECT_LT(drone.worst_speed, 0.3f);
}

// The barometer knows better than the ground
TEST_F(FlyOnOpticalFlow, KeepsItsHeightAboveHills) {
  const auto fly_over = [this](const FlownDrone& drone) {
    ground->depth = -18 + 1.5 * std::sin(drone.body.Position().x() / 5);
  };
  for (const int seed : {1, 3, 5}) {
    SensorDrone drone(*clock, GetSensors(seed), kSettings, Vector3::Zero(),
                      fly_over, &surroundings);
    drone.Forget();
    EXPECT_TRUE(drone.FlyTo({40, 0, -22}, 3)) << seed;
    EXPECT_LT(drone.worst_height, 0.2f) << seed;
  }
}

TEST_F(FlyOnOpticalFlow, KnowsItsHeightAfterALongWayWithoutABarometer) {
  for (const int seed : {1, 3, 5}) {
    json sensors = GetSensors(seed);
    sensors.erase(1);
    SensorDrone drone(*clock, sensors, kSettings, Vector3::Zero(), nullptr,
                      &surroundings);
    drone.Forget();
    EXPECT_TRUE(drone.FlyTo({80, 0, -20}, 4)) << seed;
    EXPECT_LT(drone.worst_height, 0.1f) << seed;
  }
}

TEST_F(FlyOnOpticalFlow, HoldsItsPlaceWithASlowCamera) {
  json sensors = GetSensors();
  sensors[3]["report-frequency"] = 5;
  SensorDrone drone(*clock, sensors, kSettings, Vector3(2, -1, 0), nullptr,
                    &surroundings);
  drone.Forget();
  drone.Wait(30);
  EXPECT_LT((drone.body.Position() - drone.start).norm(), 1.0f);
  EXPECT_LT(drone.worst_speed, 0.3f);
}

// It goes on with the height that the IMU knows, and not with the last distance
TEST_F(FlyOnOpticalFlow, SurvivesWhenItsDistanceSensorStops) {
  json sensors = GetSensors();
  sensors.erase(1);  // Barometer
  SensorDrone drone(*clock, sensors, kSettings, Vector3::Zero(), nullptr,
                    &surroundings);
  drone.Wait(5);
  const Vector3 error = drone.GetError();
  drone.SetFault(3, "stop");
  EXPECT_TRUE(drone.FlyTo({0, 0, -23}, 1));
  EXPECT_LT((drone.GetError() - error).norm(), 0.07f);
}

// Less than 1 m above the ground it only knows that the ground is close
TEST_F(FlyOnOpticalFlow, TakesOffWithADistanceSensorForGreaterHeights) {
  for (const bool has_barometer : {true, false}) {
    json sensors = GetSensors();
    sensors[4]["min-distance"] = 1.0;
    if (!has_barometer) sensors.erase(1);
    SensorDrone drone(*clock, sensors, kSettings, Vector3::Zero(), nullptr,
                      &surroundings);
    EXPECT_TRUE(drone.LandAt(-18.08f));
    drone.Wait(5);
    EXPECT_LT(drone.GetError().norm(), 0.3f) << has_barometer;
    EXPECT_TRUE(drone.TakeOff()) << has_barometer;
    EXPECT_LT(drone.GetError().norm(), 0.3f) << has_barometer;
  }
}

TEST_F(FlyOnOpticalFlow, DoesNotTrustANoisyCameraMuch) {
  json sensors = GetSensors();
  sensors[3]["flow-noise-sigma"] = 0.6;
  SensorDrone drone(*clock, sensors, kSettings, Vector3(2, -1, 0), nullptr,
                    &surroundings);
  drone.Wait(5);
  drone.Forget();
  drone.Wait(30);
  EXPECT_LT(drone.MeanSpeedError(), 0.2f);
}

TEST_F(FlyOnOpticalFlow, DoesNotTrustANoisyDistanceSensorMuch) {
  json sensors = GetSensors();
  sensors[4]["range-noise-sigma"] = sensors[4]["range-noise-sigma-max"] = 0.4;
  sensors.erase(1);
  SensorDrone drone(*clock, sensors, kSettings, Vector3(2, -1, 0), nullptr,
                    &surroundings);
  drone.Wait(5);
  drone.Forget();
  drone.Wait(30);
  EXPECT_LT(drone.worst_height, 0.3f);
}

// It only sees a strip in the south. While the drone climbs, this strip moves
// to the middle of the picture, as if the drone flew south. The GPS knows
// better.
TEST_F(FlyOnOpticalFlow, TrustsItsCameraLessIfItHardlySeesAnything) {
  json sensors = GetSensors();
  sensors[4]["origin"]["xyz"] = "-1 0 0";
  sensors.push_back(GetRealSensors()[1]);
  const auto look_over_edge = [this](const FlownDrone& drone) {
    const Vector3 place = drone.body.Position();
    ground->edge = place.x() - 0.2 * (ground->depth - place.z());
  };
  SensorDrone drone(*clock, sensors, kPrecise, Vector3::Zero(), look_over_edge,
                    &surroundings);
  drone.Forget();
  EXPECT_TRUE(drone.FlyTo({0, 0, -24}, 2));
  EXPECT_LT(drone.MeanSpeedError(), 0.04f);
}

// The drone leans in the wind, but the beam still gets to the ground right
// below it
TEST_F(FlyOnOpticalFlow, KnowsHowWideTheBeamOfItsDistanceSensorIs) {
  json sensors = GetSensors();
  sensors.erase(1);
  sensors[3]["beam-angle-deg"] = 40;
  sensors[3]["max-distance"] = 30;
  ground->depth = 0;
  SensorDrone drone(*clock, sensors, kSettings, Vector3(12, 0, 0), nullptr,
                    &surroundings);
  drone.Wait(10);
  const Vector3 up = drone.Estimate().pose.orientation * Vector3::UnitZ();
  EXPECT_LT(up.z(), std::cos(0.4f));
  EXPECT_LT(std::abs(drone.GetError().z()), 0.1f);
}

TEST_F(FlyOnOpticalFlow, FindsItsSpeedAgainAfterItSawNothing) {
  SensorDrone drone(*clock, GetSensors(), kSettings, Vector3(2, -1, 0), nullptr,
                    &surroundings);
  ground->is_there = false;
  drone.Wait(10);
  ground->is_there = true;
  drone.Wait(5);
  drone.Forget();
  drone.Wait(10);
  EXPECT_LT(drone.MeanSpeedError(), 0.06f);
  EXPECT_LT(drone.body.Position().head<2>().norm(), 5);
}

// It goes on from the last place that the GPS has told
TEST_F(FlyOnOpticalFlow, HelpsWhenTheGpsStops) {
  json sensors = GetSensors();
  sensors.push_back(GetRealSensors()[1]);
  for (const bool sees_ground : {true, false}) {
    SensorDrone drone(*clock, sensors, kPrecise, Vector3::Zero(), nullptr,
                      sees_ground ? &surroundings : nullptr);
    drone.SetFault(5, "stop");
    const Vector3 error = drone.GetError();
    EXPECT_TRUE(drone.FlyTo({5, -3, -20}, 2));
    drone.Wait(30);
    const float moved = (drone.GetError() - error).head<2>().norm();
    if (sees_ground)
      EXPECT_LT(moved, 0.5f);
    else
      EXPECT_GT(moved, 2);
  }
}

// One of them alone is of no use
TEST_F(FlyOnOpticalFlow, CanDoWithoutThemIfThereIsAGps) {
  for (const int missing : {3, 4}) {
    json sensors = GetSensors();
    sensors.erase(missing);
    sensors.push_back(GetRealSensors()[1]);
    SensorDrone drone(*clock, sensors, kPrecise, Vector3::Zero(), nullptr,
                      &surroundings);
    drone.Forget();
    EXPECT_TRUE(drone.FlyTo({5, -3, -20}, 2)) << missing;
    EXPECT_LT(drone.worst_speed, 0.4f) << missing;
  }
}

// Its GPS gets worse and worse before it loses its position
TEST_F(FlyOnOpticalFlow, FliesIntoAHouseAndOutAgain) {
  surroundings.Add(std::make_shared<projectairsim::Box>(
      surroundings.GetThings().Add("Roof"), Eigen::Vector3d(-100, -90, -24),
      Eigen::Vector3d(-10, 90, -24.2)));
  for (const int seed : {1, 5, 6, 8}) {
    SensorDrone drone(*clock, GetSensorsWithGps(seed), kPrecise,
                      Vector3::Zero(), nullptr, &surroundings);
    drone.Wait(10);
    drone.Forget();
    const Vector3 before = drone.GetError();
    EXPECT_TRUE(drone.FlyTo({-40, 0, -20}, 2));
    EXPECT_LT((drone.GetError() - before).norm(), 1.3f) << seed;
    drone.Wait(20);
    EXPECT_LT((drone.GetError() - before).norm(), 1.3f) << seed;
    EXPECT_TRUE(drone.FlyTo({0, 0, -20}, 2));
    drone.Wait(10);
    EXPECT_LT((drone.GetError() - before).norm(), 2) << seed;
    EXPECT_LT(drone.worst_speed, 0.2f) << seed;
  }
}

TEST_F(FlyOnOpticalFlow, HoversBesideAHouse) {
  surroundings.Add(std::make_shared<projectairsim::Box>(
      surroundings.GetThings().Add("House"), Eigen::Vector3d(2, -60, -18),
      Eigen::Vector3d(12, 60, -28)));
  for (const bool has_flow : {true, false}) {
    json sensors = GetSensorsWithGps();
    if (!has_flow) sensors.erase(3);
    SensorDrone drone(*clock, sensors, kPrecise, {2, 1, 0}, nullptr,
                      &surroundings);
    drone.Wait(5);
    drone.Forget();
    const Vector3 before = drone.body.Position();
    drone.Wait(60);
    EXPECT_LT((drone.body.Position() - before).norm(), 1.5f) << has_flow;
    EXPECT_LT(drone.worst_speed, has_flow ? 0.12f : 0.2f);
    EXPECT_LT(drone.MeanSpeedError(), has_flow ? 0.045f : 0.075f);
  }
}

// Echoes make its GPS wrong by several meters there
TEST_F(FlyOnOpticalFlow, HoversInAStreet) {
  for (const double north : {-17.0, 7.0})
    surroundings.Add(std::make_shared<projectairsim::Box>(
        surroundings.GetThings().Add("House"), Eigen::Vector3d(north, -90, -18),
        Eigen::Vector3d(north + 10, 90, -28)));
  float way = 0;  // on average, as the satellites stand elsewhere every time
  for (const int seed : {1, 2, 3, 4, 5, 6}) {
    for (const bool has_flow : {true, false}) {
      json sensors = GetSensorsWithGps(seed);
      if (!has_flow) sensors.erase(3);
      SensorDrone drone(*clock, sensors, kPrecise, Vector3::Zero(), nullptr,
                        &surroundings);
      drone.Wait(5);
      drone.Forget();
      const Vector3 before = drone.body.Position();
      drone.Wait(60);
      way += (drone.body.Position() - before).norm() / 12;
      EXPECT_LT((drone.body.Position() - before).norm(), 4) << seed;
      EXPECT_LT(drone.worst_height, 0.5f) << seed;
      EXPECT_LT(drone.worst_speed, 0.3f) << seed;
    }
  }
  EXPECT_LT(way, 1.5f);
}

// It turns as it accelerates and brakes, and only the IMU knows how far
TEST_F(FlyOnOpticalFlow, WaitsForALateImu) {
  json sensors = GetSensors();
  sensors[0].erase("vibration");
  sensors[0]["update-latency"] = 0.01;
  sensors[3]["flow-noise-sigma"] = 0;
  SensorDrone drone(*clock, sensors, kSettings, Vector3::Zero(), nullptr,
                    &surroundings);
  drone.Forget();
  EXPECT_TRUE(drone.FlyAround());
  EXPECT_LT(drone.worst_speed, 0.12f);
  EXPECT_LT(drone.MeanSpeedError(), 0.042f);
}

TEST_F(FlyOnOpticalFlow, NeedsSensorsThatLookDown) {
  json ahead = GetSensors();
  ahead[3].erase("origin");
  json up = GetSensors();
  up[4]["origin"] = {{"xyz", "0 0 0"}, {"rpy-deg", "0 90 0"}};
  json disabled = GetSensors();
  disabled[4]["enabled"] = false;
  const json sensors = GetSensors();
  for (const auto& [given, missing] : std::vector<std::pair<json, std::string>>{
           {{sensors[3], sensors[4]}, "no enabled IMU"},
           {{sensors[0], sensors[4]}, "no enabled optical flow sensor"},
           {{sensors[0], sensors[3]}, "no enabled distance sensor"},
           {ahead, "no enabled optical flow sensor"},
           {up, "no enabled distance sensor"},
           {disabled, "no enabled distance sensor"}}) {
    const auto robot = projectairsim::Scene::MakePathTestRobot(
        kSettings.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
        given.dump().c_str());
    try {
      projectairsim::SimpleFlightApi api(robot, nullptr);
      ADD_FAILURE() << "accepts " << given;
    } catch (const projectairsim::Error& error) {
      const std::string message = error.what();
      EXPECT_NE(message.find(missing), std::string::npos) << message;
      EXPECT_EQ(message.find("GPS"), std::string::npos) << message;
    }
  }
}

// It needs both, and with a GPS they are not enough
TEST_F(FlyOnOpticalFlow, IsNotReadyIfOneOfItsSensorsHasStopped) {
  json with_gps = GetSensors();
  with_gps.push_back(GetRealSensors()[1]);
  for (const auto& [sensors, stopped, settings] :
       std::vector<std::tuple<json, int, json>>{{GetSensors(), 3, kSettings},
                                                {GetSensors(), 4, kSettings},
                                                {with_gps, 5, kPrecise}}) {
    auto robot = projectairsim::Scene::MakePathTestRobot(
        settings.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
        sensors.dump().c_str());
    robot.LetSensorsLookAt(&surroundings);
    robot.GetSensors()[stopped].get().SetFault("stop");
    projectairsim::SimpleFlightApi api(robot, nullptr);
    api.BeginUpdate();
    Kinematics truth;
    api.SetKinematics(&truth);
    robot.BeginUpdate();
    for (int i = 0; i < 100; ++i) {
      clock->now += 3'000'000;
      robot.UpdateSensors(clock->now, 3'000'000);
      api.Update();
    }
    EXPECT_FALSE(api.GetReadyState().ReadyVal) << stopped;
    robot.GetSensors()[stopped].get().SetFault("none");
    for (int i = 0; i < 1000; ++i) {
      clock->now += 3'000'000;
      robot.UpdateSensors(clock->now, 3'000'000);
      api.Update();
    }
    EXPECT_TRUE(api.GetReadyState().ReadyVal) << stopped;
    api.EndUpdate();
    robot.EndUpdate();
  }
}

TEST_F(FlyOnOpticalFlow, TakesNoPositionsOfOtherPrograms) {
  SensorDrone drone(*clock, GetSensors(), kSettings, Vector3::Zero(), nullptr,
                    &surroundings);
  EXPECT_THROW(drone.SendExternalPosition({0, 0}, {}, -1, 0.1, 0.1),
               projectairsim::Error);
}

TEST_F(FlyOnOpticalFlow, IsReadyWhenItsSensorsAre) {
  const auto robot = projectairsim::Scene::MakePathTestRobot(
      kSettings.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
      GetSensors().dump().c_str());
  auto sensors = robot;
  sensors.LetSensorsLookAt(&surroundings);
  projectairsim::SimpleFlightApi api(robot, nullptr);
  api.BeginUpdate();
  Kinematics truth;
  api.SetKinematics(&truth);
  sensors.BeginUpdate();
  const auto step = [&] {
    clock->now += 3'000'000;
    sensors.UpdateSensors(clock->now, 3'000'000);
    api.Update();
    return api.GetReadyState();
  };
  const auto state = step();
  EXPECT_FALSE(state.ReadyVal);
  EXPECT_NE(state.ReadyMessage.find("flow"), std::string::npos);
  for (int i = 0; i < 10; ++i) step();
  EXPECT_TRUE(api.GetReadyState().ReadyVal);
  api.EndUpdate();
  sensors.EndUpdate();
}

TEST_F(FlyOnSensors, KnowsWhereItIsAfterSetPose) {
  SensorDrone drone(*clock, GetRealSensors(), kPrecise);
  EXPECT_TRUE(drone.FlyTo({10, 0, -20}, 3));
  drone.body.state = Kinematics();
  const Vector3 there(-30, 40, -25);
  drone.body.state.pose.position = there;
  drone.body.state.pose.orientation = TransformUtils::ToQuaternion(0, 0, 2);
  drone.Forget();
  drone.Wait(0.05f);
  EXPECT_LT(drone.worst_place, 0.1f);
  EXPECT_LT(drone.worst_height, 0.1f);
  EXPECT_LT(drone.worst_heading, 1);
  // Then the GPS tells it again, and it stays there
  drone.Wait(10);
  EXPECT_LT(drone.worst_place, 8);
  EXPECT_LT(drone.worst_height, 1);
  EXPECT_LT(drone.worst_heading, 3);
  EXPECT_LT((drone.body.Position() - there).norm(), 1.5f)
      << drone.body.Position().transpose();
}

TEST_F(FlyOnSensors, KnowsThatSetPoseTurnedIt) {
  SensorDrone drone(*clock, GetRealSensors(), kPrecise);
  drone.body.state.pose.orientation = TransformUtils::ToQuaternion(0, 0, 2);
  drone.Forget();
  drone.Wait(0.05f);
  EXPECT_LT(drone.worst_heading, 1);
}

TEST_F(FlyOnSensors, TellsItsEstimatedCoordinates) {
  SensorDrone drone(*clock, GetRealSensors(), kPrecise);
  const projectairsim::HomeGeoPoint home(
      projectairsim::GeoPoint(47.64, -122.14, 0));
  const Vector3 place = projectairsim::EarthUtils::GeodeticToNed(
      drone.GetGpsLocationEstimated(), home);
  EXPECT_LT((place - drone.Estimate().pose.position).norm(), 0.001f);
  EXPECT_GT((place - drone.body.Position()).norm(), 0.1f);
}

TEST_F(FlyOnSensors, IsReadyWhenTheGpsIs) {
  const auto robot = projectairsim::Scene::MakePathTestRobot(
      kOn.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
      GetRealSensors().dump().c_str());
  projectairsim::SimpleFlightApi api(robot, nullptr);
  api.BeginUpdate();
  Kinematics truth;
  api.SetKinematics(&truth);
  auto sensors = robot;
  sensors.BeginUpdate();
  double ready_since = 0;
  for (int i = 1; i <= 2000; ++i) {
    clock->now = i * 3'000'000;
    sensors.UpdateSensors(clock->now, 3'000'000);
    api.Update();
    const auto state = api.GetReadyState();
    if (!state.ReadyVal) {
      ready_since = 0;
      EXPECT_FALSE(state.ReadyMessage.empty());
    } else if (ready_since == 0) {
      ready_since = i * 0.003;
    }
  }
  EXPECT_NEAR(ready_since, 3.3, 0.2);
  api.EndUpdate();
  sensors.EndUpdate();
}

}  // namespace
