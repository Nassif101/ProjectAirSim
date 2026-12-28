// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "core_sim/error.hpp"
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
  // It hovers at `start`
  SensorDrone(ManualClock& clock, const json& sensors, const json& settings,
              const Vector3& wind = Vector3::Zero())
      : FlownDrone(projectairsim::Scene::MakePathTestRobot(
                       settings.dump().c_str(), "quadrotor-x", 0.055f, 1, 0, 0,
                       sensors.dump().c_str()),
                   clock, wind),
        now_(clock.now) {
    on_step = [this] { Compare(); };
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
