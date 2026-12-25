// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for the errors of the IMU

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "core_sim/config_json.hpp"
#include "core_sim/environment.hpp"
#include "core_sim/error.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/message/imu_message.hpp"
#include "core_sim/physics_common_types.hpp"
#include "core_sim/sensors/imu.hpp"
#include "core_sim/service_manager.hpp"
#include "gtest/gtest.h"
#include "state_manager.hpp"
#include "topic_manager.hpp"

namespace microsoft {
namespace projectairsim {

class Robot {
 public:
  static Imu MakeImuAt(const std::string& id, const std::string& robot_path) {
    Logger logger([](const std::string&, LogLevel, const std::string&) {});
    return Imu(id, true, "Frame", logger, TopicManager(logger), robot_path,
               ServiceManager(logger), StateManager(logger));
  }

  static void LoadAndStartImu(Imu& imu, ConfigJson config,
                              const Kinematics& kinematics,
                              const Environment& environment) {
    imu.Load(config);
    imu.Initialize(kinematics, environment);
  }

  static void StartImu(Imu& imu, const Kinematics& kinematics,
                       const Environment& environment) {
    imu.Initialize(kinematics, environment);
  }
};

}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;
using json = nlohmann::json;

namespace {

using projectairsim::ImuMessage;
using projectairsim::Quaternion;
using projectairsim::Vector3;

constexpr TimeNano kMillisecond = 1000000;
constexpr float kDegree = static_cast<float>(M_PI / 180.0);

const json kNoNoise = {
    {"accelerometer", {{"velocity-random-walk", 0.0}, {"bias-stability", 0.0}}},
    {"gyroscope", {{"angle-random-walk", 0.0}, {"bias-stability", 0.0}}}};

// An IMU without errors, except for the ones in `settings`.
json Exact(const json& settings) {
  json config = kNoNoise;
  config.merge_patch(settings);
  return config;
}

// An IMU on a robot that is moved by the test.
class ImuFlight {
 public:
  explicit ImuFlight(const json& config, const std::string& id = "IMU1",
                     const std::string& robot = "/Drone1",
                     TimeNano step = kMillisecond)
      : step_(step),
        environment_(Vector3::Zero(), kHome),
        imu_(projectairsim::Robot::MakeImuAt(id, robot)) {
    projectairsim::Robot::LoadAndStartImu(imu_, config, kinematics,
                                          environment_);
  }

  void Restart() {
    time_ = 0;
    projectairsim::Robot::StartImu(imu_, kinematics, environment_);
  }

  // What the IMU says after one more step.
  ImuMessage Read() {
    imu_.SetMotorSpeeds(motor_speeds);
    imu_.Update(time_, step_);
    time_ += step_;
    return imu_.getOutput();
  }

  std::vector<ImuMessage> Read(int count) {
    std::vector<ImuMessage> readings;
    for (int i = 0; i < count; ++i) readings.push_back(Read());
    return readings;
  }

  projectairsim::Kinematics kinematics;
  std::vector<float> motor_speeds;  // rad/s

 private:
  inline static const projectairsim::HomeGeoPoint kHome{
      projectairsim::GeoPoint(47.641468, -122.140165, 122.0)};

  TimeNano time_ = 0;
  TimeNano step_;
  projectairsim::Environment environment_;
  projectairsim::Imu imu_;
};

TimeNano Time(const ImuMessage& reading) {
  return reading.getData()["time_stamp"].get<TimeNano>();
}

const Vector3 kResting(0.0f, 0.0f, -9.80665f);  // what a level IMU feels

std::vector<Vector3> Accelerations(const std::vector<ImuMessage>& readings) {
  std::vector<Vector3> errors;
  for (const auto& r : readings)
    errors.push_back(r.GetLinearAcceleration() - kResting);
  return errors;
}

std::vector<Vector3> Turns(const std::vector<ImuMessage>& readings) {
  std::vector<Vector3> errors;
  for (const auto& r : readings) errors.push_back(r.GetAngularVelocity());
  return errors;
}

// Root mean square of each axis.
Vector3 Size(const std::vector<Vector3>& errors) {
  Vector3 sum = Vector3::Zero();
  for (const auto& error : errors) sum += error.cwiseProduct(error);
  return (sum / static_cast<float>(errors.size())).cwiseSqrt();
}

Vector3 Mean(const std::vector<Vector3>& errors) {
  Vector3 sum = Vector3::Zero();
  for (const auto& error : errors) sum += error;
  return sum / static_cast<float>(errors.size());
}

// How alike an axis is to itself `shift` readings later: 1 the same, -1 the
// opposite.
float Alike(const std::vector<Vector3>& values, int axis, int shift) {
  double together = 0, alone = 0;
  for (size_t i = shift; i < values.size(); ++i) {
    together += values[i][axis] * values[i - shift][axis];
    alone += values[i][axis] * values[i][axis];
  }
  return static_cast<float>(together / alone);
}

// The error of a reported orientation as a rotation vector along north, east
// and down (rad).
Vector3 Turned(const Quaternion& reported, const Quaternion& real) {
  const Eigen::AngleAxisf turn(reported * real.conjugate());
  return turn.angle() * turn.axis();
}

}  // namespace

TEST(ImuErrors, RepeatForTheSameSeedOnly) {
  // General description:
  // Verifies runs can be repeated, and that other seeds, other IMUs on the same
  // robot and other robots get other errors.
  auto errors = [](int seed, const std::string& id, const std::string& robot,
                   bool restart = false) {
    ImuFlight flight({{"noise-seed", seed}}, id, robot);
    if (restart) {
      flight.Read(7);
      flight.Restart();
    }
    std::vector<float> values;
    for (const auto& reading : flight.Read(10)) {
      const Vector3 felt = reading.GetLinearAcceleration();
      const Vector3 turn = reading.GetAngularVelocity();
      values.insert(values.end(), {felt.x(), felt.y(), felt.z(), turn.x(),
                                   turn.y(), turn.z()});
    }
    return values;
  };
  const auto first = errors(1, "IMU1", "/Drone1");
  EXPECT_EQ(first, errors(1, "IMU1", "/Drone1"));
  EXPECT_EQ(first, errors(1, "IMU1", "/Drone1", true));
  EXPECT_NE(first, errors(2, "IMU1", "/Drone1"));
  EXPECT_NE(first, errors(1, "IMU2", "/Drone1"));
  EXPECT_NE(first, errors(1, "IMU1", "/Drone2"));
}

TEST(ImuErrors, AreExactWithoutErrors) {
  // General description:
  // Verifies the new errors are off by default, also with the motors running.
  ImuFlight flight(kNoNoise);
  flight.motor_speeds = {500.0f, 500.0f, 500.0f, 500.0f};
  flight.kinematics.twist.angular = Vector3(0.1f, -0.2f, 0.3f);
  flight.kinematics.pose.orientation =
      Quaternion(Eigen::AngleAxisf(0.5f, Vector3(1, 2, 3).normalized()));
  for (const auto& reading : flight.Read(100)) {
    EXPECT_EQ(reading.GetAngularVelocity(), flight.kinematics.twist.angular);
    EXPECT_NEAR(reading.GetLinearAcceleration().norm(), 9.80665f, 1e-4f);
    EXPECT_TRUE(reading.GetOrientation().isApprox(
        flight.kinematics.pose.orientation, 0.0f));
  }
}

TEST(ImuErrors, AreExactIfEverySettingIsZero) {
  // General description:
  // Verifies that this is a way to get a perfect IMU, although nothing can
  // drift within 0 seconds.
  ImuFlight flight(
      Exact({{"accelerometer", {{"tau", 0}}}, {"gyroscope", {{"tau", 0}}}}));
  for (const auto& reading : flight.Read(100)) {
    EXPECT_EQ(reading.GetAngularVelocity(), Vector3::Zero());
    EXPECT_NEAR((reading.GetLinearAcceleration() - kResting).norm(), 0, 1e-4f);
  }
}

TEST(ImuErrors, StartWithDefinedValuesWithoutSettings) {
  // General description:
  // Verifies an IMU without an accelerometer or gyroscope section uses their
  // defaults.
  ImuFlight with(
      {{"accelerometer", json::object()}, {"gyroscope", json::object()}});
  ImuFlight without(json::object());
  const auto expected = with.Read(20), readings = without.Read(20);
  for (int i = 0; i < 20; ++i) {
    EXPECT_NEAR(readings[i].GetLinearAcceleration().norm(), 9.80665f, 1.0f);
    EXPECT_EQ(readings[i].GetLinearAcceleration().x(),
              expected[i].GetLinearAcceleration().x());
  }
}

TEST(ImuErrors, DifferAtEveryStart) {
  // General description:
  // Verifies each IMU gets its own constant error on top of the fixed one.
  std::vector<Vector3> felt, turned;
  for (int seed = 0; seed < 4000; ++seed) {
    ImuFlight flight(
        Exact({{"accelerometer",
                {{"turn-on-bias", "1 2 3"}, {"turn-on-bias-sigma", 0.2}}},
               {"gyroscope", {{"turn-on-bias-sigma", 0.01}}},
               {"noise-seed", seed}}));
    const auto readings = flight.Read(3);
    felt.push_back(Accelerations(readings)[0] - Vector3(1, 2, 3));
    turned.push_back(Turns(readings)[0]);
    // It stays the same during a flight.
    EXPECT_EQ(readings[0].GetLinearAcceleration(),
              readings[2].GetLinearAcceleration());
    EXPECT_EQ(turned.back(), Turns(readings)[2]);
  }
  EXPECT_TRUE(Size(felt).isApprox(Vector3::Constant(0.2f), 0.05f));
  EXPECT_TRUE(Size(turned).isApprox(Vector3::Constant(0.01f), 0.05f));
  EXPECT_LT(Mean(felt).norm(), 0.02f);
}

TEST(ImuErrors, ReadsAtItsOwnRate) {
  // General description:
  // Verifies a reading comes every 5 ms and is the average since the last one.
  ImuFlight flight(Exact({{"update-frequency", 200}}));
  std::vector<float> readings;
  TimeNano last = -1;
  for (int i = 0; i < 1000; ++i) {
    flight.kinematics.twist.angular.x() = static_cast<float>(i);
    const ImuMessage reading = flight.Read();
    if (Time(reading) == last) continue;
    last = Time(reading);
    EXPECT_EQ(last, i * kMillisecond);
    EXPECT_EQ(i % 5, 0);
    readings.push_back(reading.GetAngularVelocity().x());
  }
  ASSERT_EQ(readings.size(), 200u);
  // The one at 15 ms holds the steps 11 to 15.
  EXPECT_FLOAT_EQ(readings[3], 13.0f);
  EXPECT_FLOAT_EQ(readings[199], 993.0f);
}

TEST(ImuErrors, KeepsStepWithTheSimulation) {
  // General description:
  // Verifies readings of 10 steps end on every 10th step, though 33.333...
  // readings per second can't be written down exactly.
  ImuFlight flight(Exact({{"update-frequency", 100.0 / 3.0}}), "IMU1",
                   "/Drone1", 3 * kMillisecond);
  TimeNano last = -1;
  for (int i = 0; i < 20000; ++i) {
    const TimeNano time = Time(flight.Read());
    if (time != last) EXPECT_EQ(i % 10, 0);
    last = time;
  }
  EXPECT_EQ(last, 19990 * 3 * kMillisecond);
}

TEST(ImuErrors, FeelsWhenTheRobotHitsSomething) {
  // General description:
  // Verifies the IMU feels a landing at 0.7 m/s. Nothing is perfectly stiff, so
  // it is a push over some milliseconds, however long a step of the physics is.
  // Slow readings don't miss a part of it.
  for (const auto& [frequency, step] :
       {std::pair(0.0, kMillisecond), std::pair(0.0, 3 * kMillisecond),
        std::pair(100.0, kMillisecond)}) {
    SCOPED_TRACE(std::to_string(frequency) + " Hz, step of " +
                 std::to_string(step) + " ns");
    ImuFlight flight(Exact({{"update-frequency", frequency}}), "IMU1",
                     "/Drone1", step);
    flight.Read(20);
    flight.kinematics.contact_accels.linear =
        Vector3(0.0f, 0.0f, -0.7e9f / step);
    auto readings = flight.Read(1);
    flight.kinematics.contact_accels.linear = Vector3::Zero();
    for (const auto& reading : flight.Read(100)) readings.push_back(reading);

    const auto felt = Accelerations(readings);
    float speed = 0.0f, hardest = 0.0f;
    for (const auto& push : felt) {
      speed -= push.z() * step * 1e-9f;
      hardest = std::max(hardest, -push.z());
    }
    EXPECT_NEAR(speed, 0.7f, 0.001f);
    EXPECT_GT(hardest, 3 * 9.81f);
    EXPECT_LT(hardest, 8 * 9.81f);
    EXPECT_NEAR(felt.back().norm(), 0.0f, 0.01f) << "Should be over";
  }
}

TEST(ImuErrors, FeelsItsWeightWhenItGlidesToAStop) {
  // General description:
  // Verifies that whatever carries the robot does it at once, only the changes
  // of its speed take some milliseconds. It falls, glides over the ground and
  // stops, which are three ways of the physics to tell how it moves.
  const TimeNano step = 3 * kMillisecond;
  const float dt = step * 1e-9f, gravity = 9.80665f, friction = 5.0f;
  ImuFlight flight(Exact({{"update-frequency", 0.0}}), "IMU1", "/Drone1", step);
  Vector3& accel = flight.kinematics.accels.linear;
  Vector3& contact = flight.kinematics.contact_accels.linear;
  accel = Vector3(0, 0, gravity);
  EXPECT_NEAR(flight.Read(20).back().GetLinearAcceleration().norm(), 0, 1e-3f);

  contact = Vector3(-friction, 0, -gravity);
  const auto gliding = Accelerations(flight.Read(100));
  for (const auto& felt : gliding) EXPECT_NEAR(felt.z(), 0, 0.02f * gravity);
  EXPECT_NEAR(gliding.back().x(), -friction, 0.01f);

  accel = Vector3::Zero();  // the ground holds it from now on
  contact = Vector3(-0.3f * friction, 0, 0);
  auto stopping = Accelerations(flight.Read(1));
  contact = Vector3::Zero();
  for (const auto& felt : Accelerations(flight.Read(50)))
    stopping.push_back(felt);
  for (const auto& felt : stopping) EXPECT_NEAR(felt.z(), 0, 0.02f * gravity);

  float speed = 0.0f;
  for (const auto& felt : gliding) speed -= felt.x() * dt;
  for (const auto& felt : stopping) speed -= felt.x() * dt;
  EXPECT_NEAR(speed, 100.3f * friction * dt, 1e-3f);
}

TEST(ImuErrors, FeelsHowAHitTurnsTheRobot) {
  // General description:
  // Verifies the gyroscope feels the whole turn of a step. After a hit the
  // robot has turned in another way than it does at the end of the step.
  ImuFlight flight(Exact({{"update-frequency", 0.0}}));
  flight.kinematics.twist.angular = Vector3(1, 2, 3);
  flight.kinematics.contact_spin = Vector3(-4, 0, 5);
  const auto hit = flight.Read();
  flight.kinematics.contact_spin = Vector3::Zero();
  const auto after = flight.Read();
  EXPECT_LT((hit.GetAngularVelocity() - Vector3(-3, 2, 8)).norm(), 1e-5f);
  EXPECT_LT((after.GetAngularVelocity() - Vector3(1, 2, 3)).norm(), 1e-5f);
}

TEST(ImuErrors, NoiseGetsSmallerWithLongerReadings) {
  // General description:
  // Verifies the noise density doesn't depend on the rate.
  const float density = 0.002f;
  for (const auto& [frequency, period] :
       {std::pair{0, 0.001f}, std::pair{100, 0.01f}}) {
    ImuFlight flight(
        {{"update-frequency", frequency},
         {"accelerometer",
          {{"velocity-random-walk", density}, {"bias-stability", 0.0}}}});
    std::vector<ImuMessage> readings;
    TimeNano last = -1;
    while (readings.size() < 5000) {
      const ImuMessage reading = flight.Read();
      if (Time(reading) == last) continue;
      last = Time(reading);
      readings.push_back(reading);
    }
    const float expected = density / std::sqrt(period);
    EXPECT_TRUE(Size(Accelerations(readings))
                    .isApprox(Vector3::Constant(expected), 0.05f));
  }
}

TEST(ImuErrors, ReadingsComeLate) {
  // General description:
  // Verifies `update-latency` delays readings without changing their rate.
  ImuFlight flight(
      Exact({{"update-frequency", 200}, {"update-latency", 0.007}}));
  TimeNano last = -1;
  std::vector<std::pair<int, float>> readings;
  for (int i = 0; i < 60; ++i) {
    flight.kinematics.twist.angular.x() = static_cast<float>(i);
    const ImuMessage reading = flight.Read();
    if (Time(reading) == last) continue;
    last = Time(reading);
    readings.push_back({i, reading.GetAngularVelocity().x()});
  }
  // The first one comes at once, so there is always a reading.
  ASSERT_GE(readings.size(), 10u);
  EXPECT_EQ(readings[0], std::pair(0, 0.0f));
  // The steps 1 to 5 end at 5 ms, 7 ms before they come out.
  EXPECT_EQ(readings[1], std::pair(12, 3.0f));
  EXPECT_EQ(readings[2], std::pair(17, 8.0f));
  EXPECT_EQ(readings[9], std::pair(52, 43.0f));
}

TEST(ImuErrors, ShakesWithTheMotors) {
  // General description:
  // Verifies the vibration has its size at the given motor speed, grows with
  // the speed squared and stops with the motors.
  const json settings = Exact({{"vibration",
                                {{"accelerometer", 3.0},
                                 {"gyroscope", 0.5},
                                 {"motor-speed", 6000.0}}}});
  const float speed = 6000.0f * 2 * static_cast<float>(M_PI) / 60;  // rad/s
  // Steps this short don't smooth the vibration.
  const TimeNano step = kMillisecond / 10;
  for (const auto& [share, size] :
       {std::pair{1.0f, 1.0f}, std::pair{0.5f, 0.25f}}) {
    ImuFlight flight(settings, "IMU1", "/Drone1", step);
    flight.motor_speeds = std::vector<float>(4, share * speed);
    const auto readings = flight.Read(600000);
    const auto felt = Accelerations(readings), turned = Turns(readings);
    EXPECT_TRUE(Size(felt).isApprox(Vector3::Constant(3.0f * size), 0.1f))
        << Size(felt).transpose();
    EXPECT_TRUE(Size(turned).isApprox(Vector3::Constant(0.5f * size), 0.1f))
        << Size(turned).transpose();
    // It shakes back and forth but doesn't push.
    EXPECT_LT(Mean(felt).norm(), 0.01f * size);
    EXPECT_LT(Mean(turned).norm(), 0.01f * size);
  }
  ImuFlight still(settings);
  still.motor_speeds = std::vector<float>(4, 0.0f);
  EXPECT_EQ(Size(Accelerations(still.Read(100))).norm(), 0.0f);
}

TEST(ImuErrors, ShakesAsFastAsThePropellersTurn) {
  // General description:
  // Verifies the vibration repeats with each turn sideways, and with each blade
  // up and down.
  ImuFlight flight(Exact({{"vibration",
                           {{"accelerometer", 1.0},
                            {"gyroscope", 1.0},
                            {"motor-speed", 6000.0},
                            {"propeller-blades", 2}}}}),
                   "IMU1", "/Drone1", kMillisecond / 10);
  // 100 turns per second: one turn takes 100 readings.
  flight.motor_speeds = std::vector<float>(4, 200 * static_cast<float>(M_PI));
  const auto readings = flight.Read(200000);
  const auto felt = Accelerations(readings), turned = Turns(readings);
  const float most = 0.9f;
  for (const auto& [values, axis] :
       {std::pair{&felt, 0}, std::pair{&felt, 1}, std::pair{&turned, 2}}) {
    EXPECT_GT(Alike(*values, axis, 100), most);
    EXPECT_LT(Alike(*values, axis, 50), -most);
  }
  for (const auto& [values, axis] :
       {std::pair{&felt, 2}, std::pair{&turned, 0}, std::pair{&turned, 1}}) {
    EXPECT_GT(Alike(*values, axis, 50), most);
    EXPECT_LT(Alike(*values, axis, 25), -most);
  }
}

TEST(ImuErrors, LongReadingsSmoothTheVibration) {
  // General description:
  // Verifies a reading averages the vibration over its time, as the filter of a
  // real IMU does, instead of catching it at one instant.
  const json settings =
      Exact({{"update-frequency", 50},
             {"vibration", {{"accelerometer", 1.0}, {"motor-speed", 5700.0}}}});
  ImuFlight flight(settings);
  flight.motor_speeds =
      std::vector<float>(4, 5700.0f * 2 * static_cast<float>(M_PI) / 60);
  EXPECT_LT(Size(Accelerations(flight.Read(60000))).norm(), 0.4f);
}

TEST(ImuErrors, LongStepsSmoothTheVibration) {
  // General description:
  // Verifies the vibration is averaged inside a simulation step too: over a
  // whole turn of the propellers nearly nothing is left.
  ImuFlight flight(
      Exact({{"vibration", {{"accelerometer", 1.0}, {"motor-speed", 6000.0}}}}),
      "IMU1", "/Drone1", 10 * kMillisecond);
  flight.motor_speeds = std::vector<float>(4, 200 * static_cast<float>(M_PI));
  EXPECT_LT(Size(Accelerations(flight.Read(6000))).maxCoeff(), 0.1f);
}

TEST(ImuErrors, MisjudgesItsOrientation) {
  // General description:
  // Verifies the reported orientation leans and points a little wrong, and that
  // this error changes slowly.
  const Quaternion real(
      Eigen::AngleAxisf(2.0f, Vector3(1, -2, 3).normalized()));
  std::vector<Vector3> first, soon, soon_change, later, later_change;
  for (int seed = 0; seed < 3000; ++seed) {
    ImuFlight flight(Exact({{"orientation",
                             {{"tilt-error-deg", 1.0},
                              {"heading-error-deg", 3.0},
                              {"error-time-constant", 60.0}}},
                            {"noise-seed", seed}}),
                     "IMU1", "/Drone1", 6000 * kMillisecond);
    flight.kinematics.pose.orientation = real;
    const auto readings = flight.Read(101);  // 10 minutes
    auto error = [&](int i) {
      return Vector3(Turned(readings[i].GetOrientation(), real) / kDegree);
    };
    first.push_back(error(0));
    soon.push_back(error(1));
    later.push_back(error(100));
    soon_change.push_back(soon.back() - first.back());
    later_change.push_back(later.back() - first.back());
    // The other readings stay exact.
    EXPECT_EQ(readings[0].GetAngularVelocity(), Vector3(Vector3::Zero()));
  }
  const Vector3 sigma(1.0f, 1.0f, 3.0f);
  EXPECT_TRUE(Size(first).isApprox(sigma, 0.05f)) << Size(first).transpose();
  EXPECT_TRUE(Size(soon).isApprox(sigma, 0.05f));
  EXPECT_TRUE(Size(later).isApprox(sigma, 0.05f));
  // 6 s are a tenth of the time constant.
  const float change = std::sqrt(2.0f * (1.0f - std::exp(-0.1f)));
  EXPECT_TRUE(Size(soon_change).isApprox(change * sigma, 0.05f));
  EXPECT_TRUE(Size(later_change).isApprox(std::sqrt(2.0f) * sigma, 0.05f));
}

TEST(ImuErrors, RejectsImpossibleSettings) {
  // General description:
  // Verifies settings that make no sense are reported instead of flown.
  for (const auto& wrong :
       {json{{"update-frequency", -1}}, json{{"update-latency", -0.1}},
        json{{"accelerometer", {{"turn-on-bias-sigma", -1.0}}}},
        json{{"gyroscope", {{"turn-on-bias-sigma", -1.0}}}},
        json{{"accelerometer", {{"tau", 0}, {"bias-stability", 1.0}}}},
        json{{"gyroscope", {{"tau", -1.0}, {"bias-stability", 1.0}}}},
        json{{"vibration", {{"accelerometer", -1.0}, {"motor-speed", 1.0}}}},
        json{{"vibration", {{"gyroscope", -1.0}, {"motor-speed", 1.0}}}},
        json{{"vibration", {{"accelerometer", 1.0}}}},
        json{{"vibration",
              {{"accelerometer", 1.0},
               {"motor-speed", 1.0},
               {"propeller-blades", 0}}}},
        json{{"orientation", {{"tilt-error-deg", -1.0}}}},
        json{{"orientation", {{"heading-error-deg", -1.0}}}},
        json{{"orientation", {{"error-time-constant", 0.0}}}}}) {
    EXPECT_THROW(ImuFlight{wrong}, projectairsim::Error) << wrong;
  }
}
