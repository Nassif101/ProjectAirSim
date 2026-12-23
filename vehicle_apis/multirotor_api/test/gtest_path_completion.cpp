// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <mutex>
#include <optional>
#include <ostream>
#include <random>
#include <thread>

#include "core_sim/clock.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/service_manager.hpp"
#include "core_sim/transforms/transform_tree.hpp"
#include "core_sim/transforms/transform_utils.hpp"
#include "flown_quad.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "simple_flight_api.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"

namespace microsoft { namespace projectairsim {
class Scene {
 public:
  // `settings` are the simple-flight-api-settings, `propeller_mass` in kg. It
  // has the size and the rotors of the sample drone. With a `strength` of 2 the
  // rotors push and turn it twice as strongly. Its home is `height` meters up.
  static Robot MakePathTestRobot(const char* settings = "{}",
                                 const char* airframe = "quadrotor-x",
                                 float propeller_mass = 0.055f,
                                 float strength = 1, float height = 0,
                                 float drag = 0) {
    Logger logger([](const std::string&, LogLevel, const std::string&) {});
    Robot robot("path_test", {{0, 0, -height}, {1, 0, 0, 0}}, logger,
                TopicManager(logger), "", ServiceManager(logger),
                StateManager(logger), "");
    auto config = nlohmann::json::parse(R"({"physics-type":"non-physics",
      "links":[{"name":"body"}],"controller":{"type":"simple-flight-api",
      "airframe-setup":"quadrotor-x"}})");
    config["controller"]["airframe-setup"] = airframe;
    config["controller"]["simple-flight-api-settings"] =
        nlohmann::json::parse(settings);
    config["links"][0]["inertial"] = nlohmann::json::parse(
        R"({"mass": 1, "inertia": {"type": "geometry",
            "geometry": {"box": {"size": "0.18 0.11 0.04"}}}})");
    for (const char* place : {"0.253 0.253 0", "-0.253 -0.253 0",
                              "0.253 -0.253 0", "-0.253 0.253 0"}) {
      const std::string name =
          "Propeller_" + std::to_string(config["links"].size());
      const nlohmann::json origin = {{"xyz", place}, {"rpy-deg", "0 0 0"}};
      config["links"].push_back({{"name", name},
                                 {"inertial",
                                  {{"origin", origin},
                                   {"mass", propeller_mass},
                                   {"inertia", {{"type", "point-mass"}}}}}});
      config["joints"].push_back({{"id", name + "_joint"},
                                  {"type", "fixed"},
                                  {"parent-link", "body"},
                                  {"child-link", name},
                                  {"axis", "0 0 1"}});
      config["actuators"].push_back({{"name", name + "_motor"},
                                     {"type", "rotor"},
                                     {"parent-link", "body"},
                                     {"child-link", name},
                                     {"origin", origin},
                                     {"rotor-settings",
                                      {{"turning-direction", "clock-wise"},
                                       {"normal-vector", "0 0 -1"},
                                       {"coeff-of-thrust", 0.109919 * strength},
                                       {"coeff-of-torque", 0.040164 * strength},
                                       {"coeff-of-inplane-drag", drag},
                                       {"max-rpm", 6396.667},
                                       {"propeller-diameter", 0.2286},
                                       {"smoothing-tc", 0.005}}}});
    }
    robot.Load(config);
    return robot;
  }
};
}}  // namespace microsoft::projectairsim

namespace projectairsim = microsoft::projectairsim;
namespace {
class ManualClock : public projectairsim::ClockBase {
 public:
  TimeNano NowSimNanos() const override { return now; }
  TimeNano now = 0;
};

class PathFollower : public projectairsim::SimpleFlightApi {
 public:
  PathFollower(const projectairsim::Robot& robot, ManualClock& clock)
      : SimpleFlightApi(robot, nullptr), clock_(clock) {}
  projectairsim::Kinematics GetKinematicsEstimated() const override { return state; }
  projectairsim::Vector3 GetPosition() const override { return state.pose.position; }
  projectairsim::Kinematics state{};
  projectairsim::Vector3 last_velocity = projectairsim::Vector3::Zero();
  // Set if the last command was to fly to a position or a height
  std::optional<projectairsim::Vector3> last_position;
  std::optional<float> last_height;
  float accuracy = 0.001f;
  bool stalled = false;
  int cancel_after = 0;
  int commands = 0;

 protected:
  float GetCommandPeriod() const override { return 1.0f / 128; }
  float GetDistanceAccuracy() const override { return accuracy; }
  float GetTakeoffZ() const override { return -2.0f; }
  void CommandVelocity(float x, float y, float z, bool, float) override {
    last_position.reset();
    last_height.reset();
    Fly({x, y, z});
  }
  void CommandVelocityZ(float x, float y, float z, bool, float) override {
    last_position.reset();
    last_height = z;
    Fly({x, y, z - state.pose.position.z()});
  }
  void CommandPosition(float x, float y, float z, bool, float) override {
    last_position = projectairsim::Vector3(x, y, z);
  }

 private:
  void Fly(const projectairsim::Vector3& velocity) {
    last_velocity = velocity;
    if (!stalled) state.pose.position += last_velocity * GetCommandPeriod();
    clock_.now += 7'812'500;
    if (++commands == cancel_after) CancelLastTask();
  }

  ManualClock& clock_;
};

class PathCompletion : public ::testing::Test {
 protected:
  void SetUp() override { projectairsim::SimClock::Get(clock); }
  void TearDown() override {
    projectairsim::SimClock::Get(std::make_shared<projectairsim::RealTimeClock>());
  }
  std::shared_ptr<ManualClock> clock = std::make_shared<ManualClock>();
  projectairsim::Robot robot = projectairsim::Scene::MakePathTestRobot();
  PathFollower api{robot, *clock};
};

TEST_F(PathCompletion, TakeoffReachesAltitudeBeforeReportingSuccess) {
  EXPECT_TRUE(api.Takeoff(10.0f, 0));
  EXPECT_NEAR(api.state.pose.position.z(), -2.0f, 0.001f);
  EXPECT_GT(api.commands, 1);
  EXPECT_TRUE(api.last_velocity.isZero());
}

TEST_F(PathCompletion, PathShorterThanLookaheadStillMovesToDestination) {
  EXPECT_TRUE(api.MoveToPosition(0.05f, 0, 0, 0.5f, 10.0f,
      projectairsim::DrivetrainType::MaxDegreeOfFreedom, true, 0, 0.1f, 0, 0));
  EXPECT_NEAR(api.state.pose.position.x(), 0.05f, 0.001f);
  EXPECT_GT(api.commands, 1);
  EXPECT_TRUE(api.last_velocity.isZero());
}

TEST_F(PathCompletion, StalledVehicleTimesOutWithoutSuccess) {
  api.stalled = true;
  EXPECT_FALSE(api.Takeoff(1.0f, 0));
  EXPECT_TRUE(api.state.pose.position.isZero());
  EXPECT_GE(clock->now, 1'000'000'000);
}

TEST_F(PathCompletion, CancelledTakeoffDoesNotReportSuccess) {
  api.cancel_after = 5;
  EXPECT_FALSE(api.Takeoff(10.0f, 0));
  EXPECT_EQ(api.commands, 5);
  EXPECT_LT(clock->now, 1'000'000'000);
}

// With "precise-control" it can hold a position by itself

constexpr const char* kPrecise = R"({"precise-control": true})";

class PathWithPreciseControl : public PathCompletion {
 protected:
  // Goes 10 m north and 0.3 m up, which is within the distance accuracy
  bool Move(PathFollower& drone) {
    drone.accuracy = 0.5f;
    return drone.MoveToPosition(
        goal.x(), goal.y(), goal.z(), 1.0f, 60.0f,
        projectairsim::DrivetrainType::MaxDegreeOfFreedom, true, 0, -1, 0, 0);
  }
  const projectairsim::Vector3 goal{10, 0, -0.3f};
};

TEST_F(PathWithPreciseControl, StaysAtTheEndOfTheMove) {
  auto precise_robot = projectairsim::Scene::MakePathTestRobot(kPrecise);
  PathFollower precise(precise_robot, *clock);
  precise.BeginUpdate();
  EXPECT_TRUE(Move(precise));
  ASSERT_TRUE(precise.last_position.has_value());
  EXPECT_EQ(*precise.last_position, goal);
}

TEST_F(PathWithPreciseControl, KeepsTheHeightOfThePath) {
  auto precise_robot = projectairsim::Scene::MakePathTestRobot(kPrecise);
  PathFollower precise(precise_robot, *clock);
  precise.BeginUpdate();
  EXPECT_TRUE(Move(precise));
  // It is still a little before the end
  const projectairsim::Vector3 position = precise.state.pose.position;
  EXPECT_NEAR(position.z(), goal.z() * position.x() / goal.x(), 0.02f);
}

TEST_F(PathWithPreciseControl, IsOffUnlessAskedFor) {
  EXPECT_TRUE(Move(api));
  EXPECT_FALSE(api.last_position.has_value());
  EXPECT_FALSE(api.last_height.has_value());
  EXPECT_TRUE(api.last_velocity.isZero());
  EXPECT_FLOAT_EQ(api.state.pose.position.z(), 0.0f);
}

TEST_F(PathWithPreciseControl, IsForMultirotorsOnly) {
  auto plane_robot =
      projectairsim::Scene::MakePathTestRobot(kPrecise, "vtol-quad-tiltrotor");
  PathFollower plane(plane_robot, *clock);
  EXPECT_TRUE(Move(plane));
  EXPECT_FALSE(plane.last_position.has_value());
}

// The poses of a robot and of its parts, as the scene keeps them
class RobotFrames : public projectairsim::TransformTree {
 public:
  explicit RobotFrames(projectairsim::Robot robot) {
    Register(robot, kRefFrameGlobal);
    Register(robot.GetHomeRefFrame(), kRefFrameGlobal);
    robot.RegisterChildTransformNodes(*this);
  }
};

// Runs the real controller of a drone that is held in place in the air
class HeldDrone : private RobotFrames, public projectairsim::SimpleFlightApi {
 public:
  HeldDrone(const char* settings, ManualClock& clock,
            float propeller_mass = 0.055f)
      : HeldDrone(projectairsim::Scene::MakePathTestRobot(
                      settings, "quadrotor-x", propeller_mass),
                  clock) {}
  HeldDrone(const projectairsim::Robot& robot, ManualClock& clock)
      : RobotFrames(robot), SimpleFlightApi(robot, this), clock_(clock) {
    BeginUpdate();
    SetKinematics(&state_);
    EnableApiControl();
    Arm(0);
    state_.twist.linear.z() = -0.5f;  // it takes off
    Try(10, {0, 0, -0.5f}, 0);
    state_.twist.linear.z() = 0;
  }
  ~HeldDrone() { EndUpdate(); }

  // Mean power of its rotors after it has tried to climb at 0.05 m/s for this
  // many more steps
  float Climb(int steps) {
    const auto power = Try(steps, {0, 0, -0.05f}, 0);
    return (power[0] + power[1] + power[2] + power[3]) / 4;
  }

  // How much more power the rear rotors get than the front ones when it has
  // tried to fly north for this many more seconds
  float FlyNorth(float seconds) {
    const auto power = Try(seconds / 0.003f, {0.5f, 0, 0}, 0);
    return power[1] + power[3] - power[0] - power[2];
  }

  // The same between the two turning directions of the rotors when it tries to
  // turn to the right
  float Turn() {
    const auto power = Try(300, {0, 0, 0}, 0.05f);
    return power[0] + power[1] - power[2] - power[3];
  }

 private:
  // Returns the power of the rotors front right, rear left, front left and
  // rear right
  std::array<float, 4> Try(int steps, const projectairsim::Vector3& velocity,
                           float yaw_rate) {
    for (int i = 0; i < steps; ++i) {
      CommandVelocity(velocity.x(), velocity.y(), velocity.z(), true, yaw_rate);
      clock_.now += 3'000'000;
      Update();
    }
    std::array<float, 4> power;
    for (int i = 0; i < 4; ++i) power[i] = GetControlSignals(i).at(0);
    return power;
  }

  projectairsim::Kinematics state_{};
  ManualClock& clock_;
};

// Flies the moves of the API with the real controller in a real quadcopter
class FlownDrone : private RobotFrames, public projectairsim::SimpleFlightApi {
 public:
  FlownDrone(const projectairsim::Robot& robot, ManualClock& clock,
             const projectairsim::Vector3& wind, float strength = 1)
      : RobotFrames(robot), SimpleFlightApi(robot, this), clock_(clock) {
    body.wind = wind;
    body.strength = strength;
    body.state.pose.position = start;
    BeginUpdate();
    SetKinematics(&body.state);
    EnableApiControl();
    Arm(0);
    CommandPosition(start.x(), start.y(), start.z(), true, 0);
    Wait(15);
    furthest = lowest = furthest_turned = -1e6f;
    highest = 1e6f;
    fastest = 0;
  }
  ~FlownDrone() { EndUpdate(); }

  using SimpleFlightApi::GetTakeoffZ;

  // Time passes without a command
  void Wait(float seconds) {
    for (int i = 0; i < seconds / QuadBody::kStep; ++i) {
      clock_.now += static_cast<TimeNano>(QuadBody::kStep * 1e9f);
      Update();
      std::vector<float> power;
      for (int k = 0; k < 4; ++k) power.push_back(GetControlSignals(k).at(0));
      body.Move(power);
      furthest = std::max(furthest, body.Position().x());
      lowest = std::max(lowest, body.Position().z());
      highest = std::min(highest, body.Position().z());
      furthest_turned = std::max(furthest_turned, body.Heading());
      fastest = std::max(fastest, body.Velocity().norm());
    }
  }

  const projectairsim::Vector3 start{0, 0, -20};
  QuadBody body;
  float furthest = 0;         // to the north
  float lowest = 0;           // down
  float highest = 0;          // down
  float furthest_turned = 0;  // to the right
  float fastest = 0;

 protected:
  // Land() asks for the speed until the drone sinks, so time passes here too
  projectairsim::Vector3 GetVelocity() const override {
    const_cast<FlownDrone*>(this)->Wait(GetCommandPeriod());
    return SimpleFlightApi::GetVelocity();
  }
  // The moves send their commands and wait for the clock, so time passes here
  void CommandVelocity(float x, float y, float z, bool is_rate,
                       float yaw) override {
    SimpleFlightApi::CommandVelocity(x, y, z, is_rate, yaw);
    Wait(GetCommandPeriod());
  }
  void CommandVelocityZ(float x, float y, float z, bool is_rate,
                        float yaw) override {
    SimpleFlightApi::CommandVelocityZ(x, y, z, is_rate, yaw);
    Wait(GetCommandPeriod());
  }
  void CommandPosition(float x, float y, float z, bool is_rate,
                       float yaw) override {
    SimpleFlightApi::CommandPosition(x, y, z, is_rate, yaw);
    Wait(GetCommandPeriod());
  }
  void CommandRollPitchYawZ(float roll, float pitch, float yaw,
                            float z) override {
    SimpleFlightApi::CommandRollPitchYawZ(roll, pitch, yaw, z);
    Wait(GetCommandPeriod());
  }
  void CommandRollPitchYawThrottle(float roll, float pitch, float yaw,
                                   float throttle) override {
    SimpleFlightApi::CommandRollPitchYawThrottle(roll, pitch, yaw, throttle);
    Wait(GetCommandPeriod());
  }
  void CommandRollPitchYawrateThrottle(float roll, float pitch, float yaw_rate,
                                       float throttle) override {
    SimpleFlightApi::CommandRollPitchYawrateThrottle(roll, pitch, yaw_rate,
                                                     throttle);
    Wait(GetCommandPeriod());
  }
  void CommandRollPitchYawrateZ(float roll, float pitch, float yaw_rate,
                                float z) override {
    SimpleFlightApi::CommandRollPitchYawrateZ(roll, pitch, yaw_rate, z);
    Wait(GetCommandPeriod());
  }
  void CommandAngleRatesZ(float roll_rate, float pitch_rate, float yaw_rate,
                          float z) override {
    SimpleFlightApi::CommandAngleRatesZ(roll_rate, pitch_rate, yaw_rate, z);
    Wait(GetCommandPeriod());
  }
  void CommandAngleRatesThrottle(float roll_rate, float pitch_rate,
                                 float yaw_rate, float throttle) override {
    SimpleFlightApi::CommandAngleRatesThrottle(roll_rate, pitch_rate, yaw_rate,
                                               throttle);
    Wait(GetCommandPeriod());
  }
  void CommandMotorPWMs(float front_right, float rear_left, float front_left,
                        float rear_right) override {
    SimpleFlightApi::CommandMotorPWMs(front_right, rear_left, front_left,
                                      rear_right);
    Wait(GetCommandPeriod());
  }

 private:
  ManualClock& clock_;
};

class FlownMoves : public PathCompletion,
                   public ::testing::WithParamInterface<float> {
 protected:
  void SetUp() override {
    PathCompletion::SetUp();
    const projectairsim::Vector3 wind(5, 0, 0);  // makes braking harder
    drone = std::make_unique<FlownDrone>(
        projectairsim::Scene::MakePathTestRobot(kPrecise), *clock, wind);
  }
  std::unique_ptr<FlownDrone> drone;
};

TEST_P(FlownMoves, BrakeInTime) {
  const projectairsim::Vector3 goal(80, 0, -22);
  EXPECT_TRUE(
      drone->MoveToPosition(goal.x(), goal.y(), goal.z(), GetParam(), 120,
                            projectairsim::DrivetrainType::MaxDegreeOfFreedom,
                            true, 0, -1, 1, clock->now));
  drone->Wait(8);
  EXPECT_LT(drone->furthest, goal.x() + 0.2f);
  EXPECT_LT((drone->body.Position() - goal).norm(), 0.03f)
      << "is at " << drone->body.Position().transpose();
}

INSTANTIATE_TEST_SUITE_P(MetersPerSecond, FlownMoves,
                         ::testing::Values(1, 3, 5, 10, 15));

TEST_F(FlownMoves, HoverStaysWhereItComesToAStop) {
  drone->MoveByVelocity(10, 0, 0, 5,
                        projectairsim::DrivetrainType::MaxDegreeOfFreedom, true,
                        0, clock->now);
  EXPECT_GT(drone->body.Velocity().x(), 9.5f);
  EXPECT_TRUE(drone->Hover(clock->now));
  drone->Wait(8);
  EXPECT_LT(drone->furthest - drone->body.Position().x(), 0.2f) << "flew back";
  EXPECT_LT(drone->body.Velocity().norm(), 0.02f);
}

// Looking ahead means that it turns a lot on the way
TEST_F(FlownMoves, KeepItsHeightWhileItLooksAhead) {
  EXPECT_TRUE(drone->MoveOnPath(
      {{20, 0, -20}, {20, 20, -20}, {0, 20, -20}, {0, 0, -20}}, 5, 60,
      projectairsim::DrivetrainType::ForwardOnly, false, 0, -1, 1, clock->now));
  EXPECT_LT(drone->lowest, -19.9f);
}

TEST_F(FlownMoves, TurnExactlyToTheHeading) {
  EXPECT_TRUE(drone->RotateToYaw(2, 10, 0.09f, 0, clock->now));
  drone->Wait(3);
  EXPECT_NEAR(drone->body.Heading(), 2, 0.005f);
  EXPECT_LT((drone->body.Position() - drone->start).norm(), 0.05f);
}

// The parameter is how fast it is asked to turn (rad/s)
using FlownTurns = FlownMoves;

TEST_P(FlownTurns, EndAtTheHeadingWithoutSwingingPastIt) {
  const TimeNano start = clock->now;
  EXPECT_TRUE(drone->RotateToYaw(2, 30, 0.09f, GetParam(), clock->now));
  EXPECT_LT((clock->now - start) * 1e-9f, 2 / GetParam() + 3);
  drone->Wait(3);
  EXPECT_LT(drone->furthest_turned, 2.02f);
  EXPECT_NEAR(drone->body.Heading(), 2, 0.005f);
}

INSTANTIATE_TEST_SUITE_P(RadiansPerSecond, FlownTurns,
                         ::testing::Values(0.2f, 1.0f, 1.5f, 2.0f, 2.5f));

// Drones with weaker and stronger rotors in strong wind. The parameter is the
// throttle at which they hover.
class FlownDrones : public PathCompletion,
                    public ::testing::WithParamInterface<float> {
 protected:
  void SetUp() override {
    PathCompletion::SetUp();
    const float strength = QuadBody::kMass * QuadBody::kGravity /
                           (4 * QuadBody::kMaxThrust * GetParam());
    drone = std::make_unique<FlownDrone>(
        projectairsim::Scene::MakePathTestRobot(kPrecise, "quadrotor-x", 0.055f,
                                                strength),
        *clock, projectairsim::Vector3(12, 0, 0), strength);
  }

  void FlyTo(float z) {
    EXPECT_TRUE(drone->MoveToPosition(
        0, 0, z, 8, 60, projectairsim::DrivetrainType::MaxDegreeOfFreedom, true,
        0, -1, 1, clock->now));
    drone->Wait(5);
    EXPECT_NEAR(drone->body.Position().z(), z, 0.05f);
  }

  std::unique_ptr<FlownDrone> drone;
};

TEST_P(FlownDrones, TurnWithoutSwingingPastTheHeading) {
  EXPECT_TRUE(drone->RotateToYaw(2, 30, 0.09f, 0, clock->now));
  drone->Wait(5);
  EXPECT_LT(drone->furthest_turned, 2.05f);
  EXPECT_NEAR(drone->body.Heading(), 2, 0.01f);
}

TEST_P(FlownDrones, StopInTimeOnTheWayDown) {
  FlyTo(40);
  EXPECT_LT(drone->lowest, 40.2f);
}

TEST_P(FlownDrones, StopInTimeOnTheWayUp) {
  FlyTo(-80);
  EXPECT_GT(drone->highest, -80.2f);
}

TEST_P(FlownDrones, KnowThatTheyHaveLanded) {
  // This simple model would hop on the ground in strong wind
  drone->body.wind = projectairsim::Vector3::Zero();
  drone->Wait(5);
  drone->body.ground = drone->body.Position().z() + 1;
  EXPECT_TRUE(drone->Land(60, clock->now));
  EXPECT_EQ(drone->GetLandedState(), projectairsim::LandedState::Landed);
  // Now it won't sink anymore, so there is nothing to wait for
  const TimeNano start = clock->now;
  EXPECT_TRUE(drone->Land(60, clock->now));
  EXPECT_LT((clock->now - start) * 1e-9f, 1);
}

INSTANTIATE_TEST_SUITE_P(HoverThrottle, FlownDrones,
                         ::testing::Values(0.2f, 0.35f, 0.5f, 0.8f, 0.88f));

TEST_F(PathCompletion, TurnsAsFastAsAskedThoughItsRotorsHaveDrag) {
  const float drag = 0.08f, revs_per_second = 6396.667f / 60,
              diameter = 0.2286f;
  FlownDrone drone(projectairsim::Scene::MakePathTestRobot(
                       kPrecise, "quadrotor-x", 0.055f, 1, 0, drag),
                   *clock, projectairsim::Vector3::Zero());
  drone.body.rotor_drag =
      drag * 1.225f * revs_per_second * std::pow(diameter, 3.0f);
  for (const float rate : {0.5f, -0.3f}) {
    EXPECT_TRUE(drone.RotateByYawRate(rate, 2, clock->now));
    EXPECT_NEAR(drone.body.state.twist.angular.z(), rate, 0.005f);
  }
}

using FlownInThinAir = PathCompletion;

TEST_F(FlownInThinAir, TurnWithoutSwingingPastTheHeading) {
  // 2000 m up, its rotors only push and turn it 0.82 times as strongly
  FlownDrone drone(projectairsim::Scene::MakePathTestRobot(
                       kPrecise, "quadrotor-x", 0.055f, 1, 2000),
                   *clock, projectairsim::Vector3(12, 0, 0), 0.82f);
  EXPECT_TRUE(drone.RotateToYaw(2, 30, 0.09f, 0, clock->now));
  drone.Wait(5);
  EXPECT_LT(drone.furthest_turned, 2.05f);
  EXPECT_NEAR(drone.body.Heading(), 2, 0.01f);
}

// The parameter is a setting that limits what the drone may do. It must arrive
// as exactly, and turn as readily, as without it.
class FlownWithALimit : public PathCompletion,
                        public ::testing::WithParamInterface<const char*> {};

TEST_P(FlownWithALimit, ArriveExactly) {
  const std::string settings =
      std::string(R"({"precise-control": true, "parameters": {)") + GetParam() +
      "}}";
  FlownDrone drone(projectairsim::Scene::MakePathTestRobot(settings.c_str()),
                   *clock, projectairsim::Vector3(3, 0, 0));
  // Facing northeast, it has to pitch and roll to fly north
  constexpr float northeast = 0.7854f;
  const TimeNano start = clock->now;
  EXPECT_TRUE(drone.RotateToYaw(northeast, 30, 0.09f, 0, clock->now));
  EXPECT_LT((clock->now - start) * 1e-9f, 5);
  drone.Wait(3);
  EXPECT_NEAR(drone.body.Heading(), northeast, 0.002f);

  const projectairsim::Vector3 goal(60, 0, -22);
  EXPECT_TRUE(
      drone.MoveToPosition(goal.x(), goal.y(), goal.z(), 8, 60,
                           projectairsim::DrivetrainType::MaxDegreeOfFreedom,
                           false, northeast, -1, 1, clock->now));
  drone.Wait(6);
  EXPECT_LT(drone.furthest, goal.x() + 0.05f);
  EXPECT_LT((drone.body.Position() - goal).norm(), 0.05f)
      << "is at " << drone.body.Position().transpose();
}

INSTANTIATE_TEST_SUITE_P(
    Settings, FlownWithALimit,
    ::testing::Values("", R"("MC_ROLL_MAX": 0.3)", R"("MC_PITCH_MAX": 0.3)",
                      R"("MC_YAWRATE_MAX": 1)", R"("MPC_XY_VEL_MAX": 15)",
                      R"("MPC_XY_VEL_MAX": 3)", R"("MPC_Z_VEL_MAX": 0.5)"));

// The path turns back sharply. The parameter is the speed in m/s.
class FlownCorners : public FlownMoves {
 protected:
  void Fly(const std::vector<std::vector<float>>& path, float length) {
    const TimeNano start = clock->now;
    EXPECT_TRUE(
        drone->MoveOnPath(path, GetParam(), 1000,
                          projectairsim::DrivetrainType::MaxDegreeOfFreedom,
                          true, 0, -1, 1, clock->now));
    EXPECT_LT((clock->now - start) * 1e-9f, 1.1f * length / GetParam() + 15);
    drone->Wait(8);
    const auto& end = path.back();
    EXPECT_LT((drone->body.Position() -
               projectairsim::Vector3(end[0], end[1], end[2]))
                  .norm(),
              0.03f)
        << "is at " << drone->body.Position().transpose();
  }
};

TEST_P(FlownCorners, FlyThereAndBack) {
  Fly({{10, 0, -20}, {0, 0, -20}}, 20);
  EXPECT_GT(drone->furthest, 9);
}

TEST_P(FlownCorners, FlyNarrowLanes) {
  Fly({{10, 0, -20}, {10, 0.4f, -20}, {0, 0.4f, -20}}, 20.4f);
  EXPECT_GT(drone->furthest, 9);
}

INSTANTIATE_TEST_SUITE_P(MetersPerSecond, FlownCorners,
                         ::testing::Values(0.3f, 0.6f, 1.5f, 5, 10));

TEST_F(FlownMoves, KeepASlowSpeedToTheEnd) {
  for (const auto& goal : {projectairsim::Vector3(1.5f, 0, -20),
                           projectairsim::Vector3(1.5f, 0, -21.5f)}) {
    EXPECT_TRUE(
        drone->MoveToPosition(goal.x(), goal.y(), goal.z(), 0.1f, 60,
                              projectairsim::DrivetrainType::MaxDegreeOfFreedom,
                              true, 0, -1, 1, clock->now));
    drone->Wait(8);
    EXPECT_LT(drone->fastest, 0.15f);
    EXPECT_LT((drone->body.Position() - goal).norm(), 0.02f);
  }
}

TEST_F(FlownMoves, LandRightAfterTakingOff) {
  drone->body.ground = -19;
  EXPECT_TRUE(drone->Land(60, clock->now));
  EXPECT_EQ(drone->GetLandedState(), projectairsim::LandedState::Landed);
  EXPECT_TRUE(drone->Takeoff(20, clock->now));
  const TimeNano start = clock->now;
  EXPECT_TRUE(drone->Land(60, clock->now));
  // 2 m at 0.2 m/s, and then it waits for a second
  EXPECT_LT((clock->now - start) * 1e-9f, 14);
  EXPECT_EQ(drone->GetLandedState(), projectairsim::LandedState::Landed);
}

// Home is on the ground, where it could not turn anymore
TEST_F(FlownMoves, EndAboveHome) {
  EXPECT_TRUE(drone->RotateToYaw(2, 10, 0.09f, 0, clock->now));
  EXPECT_TRUE(drone->GoHome(60, 3, clock->now));
  drone->Wait(3);
  const projectairsim::Vector3 above_home(0, 0, drone->GetTakeoffZ());
  EXPECT_LT((drone->body.Position() - above_home).norm(), 0.05f)
      << "is at " << drone->body.Position().transpose();
  EXPECT_NEAR(drone->body.Heading(), 0, 0.01f);
}

using SimpleFlightGains = PathCompletion;

TEST_F(SimpleFlightGains, KeepWorkingAfterTheyWereChanged) {
  HeldDrone drone("{}", *clock);
  drone.Climb(300);
  // For along, across and down: the push for a speed error, and the one that
  // grows as long as there is an error
  drone.SetVelocityControllerGains({0.2f, 0.2f, 4}, {0, 0, 4}, {0, 0, 0});
  const float at_first = drone.Climb(1);
  EXPECT_NEAR(at_first, 0.5f * (1 + 4 * 0.05f), 0.005f);
  EXPECT_GT(drone.Climb(300), at_first + 0.05f);
}

using SimpleFlightSettings = PathCompletion;

TEST_F(SimpleFlightSettings, TurnOnPreciseControl) {
  // It leans more and more as long as it does not get anywhere
  HeldDrone usual("{}", *clock);
  EXPECT_FLOAT_EQ(usual.FlyNorth(1), usual.FlyNorth(2));
  HeldDrone precise(kPrecise, *clock);
  const float at_first = precise.FlyNorth(1);
  EXPECT_GT(precise.FlyNorth(2), at_first + 0.05f);
}

TEST_F(SimpleFlightSettings, OverrideTheGainsOfPreciseControl) {
  constexpr const char* no_learning = R"({
      "precise-control": true, "parameters": {"MPC_XY_VEL_I": 0}})";
  HeldDrone drone(no_learning, *clock);
  EXPECT_FLOAT_EQ(drone.FlyNorth(1), drone.FlyNorth(2));
}

TEST_F(SimpleFlightSettings, SwitchOffHoldingThePosition) {
  constexpr const char* no_position_gain = R"({
      "precise-control": true, "parameters": {"MPC_XY_P": 0}})";
  FlownDrone drone(projectairsim::Scene::MakePathTestRobot(no_position_gain),
                   *clock, projectairsim::Vector3::Zero());
  EXPECT_TRUE(drone.MoveToPosition(
      20, 0, -20, 5, 20, projectairsim::DrivetrainType::MaxDegreeOfFreedom,
      true, 0, -1, 1, clock->now));
  drone.Wait(3);
  EXPECT_NEAR(drone.body.Position().x(), 20, 1);
}

// The heavier its propellers, the more power it takes to turn
TEST_F(SimpleFlightSettings, FitTheTurningToTheDrone) {
  const auto turning_effort = [this](const char* settings, float mass) {
    return HeldDrone(settings, *clock, mass).Turn();
  };
  EXPECT_FLOAT_EQ(turning_effort("{}", 0.055f), turning_effort("{}", 0.11f));
  // kg m^2: the body, and four propellers 0.358 m away from the middle
  const auto inertia = [](float mass) {
    return 0.00371f + 4 * mass * 2 * 0.253f * 0.253f;
  };
  EXPECT_NEAR(
      turning_effort(kPrecise, 0.11f) / turning_effort(kPrecise, 0.055f),
      inertia(0.11f) / inertia(0.055f), 0.01f);
}

// 2000 m up the rotors turn it 0.82 times as strongly
TEST_F(SimpleFlightSettings, FitTheTurningToThinAir) {
  const auto turning_effort = [this](float height) {
    return HeldDrone(projectairsim::Scene::MakePathTestRobot(
                         kPrecise, "quadrotor-x", 0.055f, 1, height),
                     *clock)
        .Turn();
  };
  EXPECT_NEAR(turning_effort(2000) / turning_effort(0), 1 / 0.82f, 0.01f);
}

// A clock that is moved on while the moves run on other threads
class SteppedClock : public projectairsim::ClockBase {
 public:
  TimeNano NowSimNanos() const override { return now; }
  std::atomic<TimeNano> now{0};
};

// Waits until it is so, but not forever
bool Becomes(const std::function<bool()>& so) {
  const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!so()) {
    if (std::chrono::steady_clock::now() > limit) return false;
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  return true;
}

// A drone as in the simulator: the test calls Step() as the simulation thread
// does, and every move runs on a thread of its own. The drone does at once what
// it is told.
class SteppedDrone : private RobotFrames,
                     public projectairsim::SimpleFlightApi {
 public:
  struct Command {
    int step;
    char type;  // velocity, height or position
    projectairsim::Vector3 goal;
    float yaw;

    bool operator==(const Command& other) const {
      return step == other.step && type == other.type && goal == other.goal &&
             yaw == other.yaw;
    }
    friend std::ostream& operator<<(std::ostream& out, const Command& c) {
      return out << c.step << c.type << " " << c.goal.transpose() << " "
                 << c.yaw;
    }
  };
  using Move = std::function<bool(SteppedDrone&)>;

  SteppedDrone(const projectairsim::Robot& robot, SteppedClock& clock)
      : RobotFrames(robot), SimpleFlightApi(robot, this), clock_(clock) {
    BeginUpdate();
    SetKinematics(&state);
    state.pose.position = {1, 2, -3};
  }
  ~SteppedDrone() {
    delay = 0;
    is_blocked = false;
    // Also gets moves out that would go on forever
    for (auto& move : moves_)
      while (move.wait_for(std::chrono::milliseconds(1)) !=
             std::future_status::ready) {
        CancelLastTask();
        clock_.now += 1'000'000'000;
      }
    EndUpdate();
  }

  // Starts a move as the request of a client does
  std::shared_future<bool> Start(Move move) {
    moves_.push_back(
        std::async(std::launch::async, [this, move] { return move(*this); }));
    return moves_.back();
  }

  // Starts a move and waits until it has given its first command
  std::shared_future<bool> Begin(Move move) {
    const auto before = Commands().size();
    auto result = Start(move);
    EXPECT_TRUE(Becomes([&] { return Commands().size() > before; }));
    return result;
  }

  void Step() {
    clock_.now += 3'000'000;
    ++step_;
    Update();
    std::lock_guard<std::mutex> lock(mutex_);
    if (commands_.empty()) return;
    const auto& command = commands_.back();
    auto& position = state.pose.position;
    auto& velocity = state.twist.linear;
    velocity = command.goal;
    if (command.type == 'p') velocity -= position;
    if (command.type == 'h') velocity.z() -= position.z();
    if (position.z() >= 0 && velocity.z() > 0) velocity.z() = 0;  // the ground
    position += velocity * 0.003f;
    state.twist.angular.z() =
        yaw_is_rate_ ? command.yaw
                     : std::clamp(command.yaw - heading_, -1.0f, 1.0f);
    heading_ += state.twist.angular.z() * 0.003f;
    state.pose.orientation =
        projectairsim::TransformUtils::ToQuaternion(0, 0, heading_);
  }

  // Makes steps until the move has ended
  bool Finish(std::shared_future<bool> move) {
    while (move.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
      Step();
    return move.get();
  }

  std::vector<Command> Commands() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return commands_;
  }
  std::vector<int> CommandedSteps() const {
    std::vector<int> steps;
    for (const auto& command : Commands()) steps.push_back(command.step);
    return steps;
  }

  projectairsim::Kinematics state{};
  std::atomic<int> delay{0};  // microseconds that a command takes at most
  std::atomic<bool> is_blocked{false};     // no command gets done
  std::atomic<bool> is_commanding{false};  // a command is being given
  std::function<void()> on_state;  // called when a move asks for the state

  projectairsim::Kinematics GetKinematicsEstimated() const override {
    if (on_state) on_state();
    return SimpleFlightApi::GetKinematicsEstimated();
  }

 protected:
  void CommandVelocity(float x, float y, float z, bool is_rate,
                       float yaw) override {
    Give('v', {x, y, z}, is_rate, yaw);
  }
  void CommandVelocityZ(float x, float y, float z, bool is_rate,
                        float yaw) override {
    Give('h', {x, y, z}, is_rate, yaw);
  }
  void CommandPosition(float x, float y, float z, bool is_rate,
                       float yaw) override {
    Give('p', {x, y, z}, is_rate, yaw);
  }

 private:
  void Give(char type, const projectairsim::Vector3& goal, bool is_rate,
            float yaw) {
    is_commanding = true;
    if (delay > 0) {
      thread_local std::mt19937 random{std::random_device{}()};
      std::this_thread::sleep_for(std::chrono::microseconds(random() % delay));
    }
    while (is_blocked) std::this_thread::yield();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      commands_.push_back({step_, type, goal, yaw});
      yaw_is_rate_ = is_rate;
    }
    is_commanding = false;
  }

  SteppedClock& clock_;
  std::atomic<int> step_{0};
  float heading_ = 1;
  mutable std::mutex mutex_;
  std::vector<Command> commands_;
  bool yaw_is_rate_ = true;
  std::vector<std::shared_future<bool>> moves_;
};

class MovesInStep : public ::testing::Test {
 protected:
  void SetUp() override { projectairsim::SimClock::Get(clock); }
  void TearDown() override {
    projectairsim::SimClock::Get(
        std::make_shared<projectairsim::RealTimeClock>());
  }

  static bool IsOver(const std::shared_future<bool>& move) {
    return Becomes([&] {
      return move.wait_for(std::chrono::seconds(0)) ==
             std::future_status::ready;
    });
  }
  // Flies north this fast from now on
  static SteppedDrone::Move North(float speed, float seconds = 1000) {
    const auto now = projectairsim::SimClock::Get()->NowSimNanos();
    return [=](SteppedDrone& drone) {
      return drone.MoveByVelocity(
          speed, 0, 0, seconds,
          projectairsim::DrivetrainType::MaxDegreeOfFreedom, true, 0, now);
    };
  }
  // Lets the blocked command go on in a moment
  std::future<void> UnblockSoon() {
    return std::async(std::launch::async, [this] {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      drone.is_blocked = false;
    });
  }

  std::shared_ptr<SteppedClock> clock = std::make_shared<SteppedClock>();
  projectairsim::Robot robot = projectairsim::Scene::MakePathTestRobot();
  SteppedDrone drone{robot, *clock};
};

TEST_F(MovesInStep, CommandsComeInTheSameStepsEvenWhenTheyTakeLong) {
  drone.delay = 3000;
  auto move = drone.Begin(North(1, 0.2f));
  for (int i = 0; i < 66; ++i) drone.Step();
  // One every 20 ms, a step is 3 ms long
  EXPECT_EQ(drone.CommandedSteps(),
            (std::vector<int>{0, 7, 14, 21, 28, 35, 42, 49, 56, 63}));
  EXPECT_NE(move.wait_for(std::chrono::milliseconds(20)),
            std::future_status::ready);
  drone.Step();  // the 0.2 s are over
  ASSERT_TRUE(IsOver(move));
  EXPECT_TRUE(move.get());
  EXPECT_EQ(drone.Commands().size(), 10u);
}

TEST_F(MovesInStep, ANewMoveTakesOverInAStoppedSimulation) {
  auto first = drone.Begin(North(1));
  auto second = drone.Begin(North(2));
  ASSERT_TRUE(IsOver(first));
  EXPECT_FALSE(first.get());
  for (int i = 0; i < 7; ++i) drone.Step();
  ASSERT_EQ(drone.CommandedSteps(), (std::vector<int>{0, 0, 7}));
  EXPECT_EQ(drone.Commands().back().goal.x(), 2);
}

TEST_F(MovesInStep, TheSimulationWaitsForAMoveThatTakesOver) {
  drone.is_blocked = true;
  drone.delay = 3000;
  auto first = drone.Start(North(1));
  ASSERT_TRUE(Becomes([&] { return drone.is_commanding.load(); }));
  // The other one comes while the simulation waits for the first
  auto takeover = std::async(std::launch::async, [this, second = North(2)] {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    drone.Start(second);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    drone.is_blocked = false;
  });
  for (int i = 0; i < 10; ++i) drone.Step();
  // Both gave a command in the first step
  EXPECT_EQ(drone.CommandedSteps(), (std::vector<int>{1, 1, 7}));
}

TEST_F(MovesInStep, TheLastOfManyMovesWins) {
  drone.is_blocked = true;
  auto first = drone.Start(North(1));
  ASSERT_TRUE(Becomes([&] { return drone.is_commanding.load(); }));
  std::vector<std::shared_future<bool>> waiting;
  for (int speed = 2; speed <= 5; ++speed) {
    waiting.push_back(drone.Start(North(speed)));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  drone.is_blocked = false;
  EXPECT_TRUE(IsOver(first));
  for (int i = 0; i < 3; ++i) EXPECT_TRUE(IsOver(waiting[i])) << i;
  EXPECT_TRUE(Becomes([&] { return drone.Commands().back().goal.x() == 5; }));
}

TEST_F(MovesInStep, ACancelEndsAMoveInAStoppedSimulation) {
  auto move = drone.Begin(North(1));
  drone.CancelLastTask();
  ASSERT_TRUE(IsOver(move));
  EXPECT_FALSE(move.get());
}

TEST_F(MovesInStep, ACancelDoesNotEndTheNextMove) {
  drone.CancelLastTask();
  EXPECT_TRUE(drone.Finish(drone.Begin(North(1, 0.1f))));
}

TEST_F(MovesInStep, ACancelledMoveEndsBeforeTheNextStep) {
  // A landing gives one more command after its first part
  drone.delay = 3000;
  for (int again = 0; again < 10; ++again) {
    auto landing =
        drone.Begin([](SteppedDrone& drone) { return drone.Land(1000, 0); });
    const int step = drone.CommandedSteps().back();
    drone.CancelLastTask();
    for (int i = 0; i < 10; ++i) drone.Step();
    ASSERT_TRUE(IsOver(landing));
    EXPECT_LE(drone.CommandedSteps().back(), step + 1);
  }
}

TEST_F(MovesInStep, ACancelAtTheBeginningIsNotLost) {
  // Takeoff() looks where the drone is before it starts another move
  drone.on_state = [this] {
    drone.on_state = nullptr;
    drone.CancelLastTask();
  };
  auto takeoff =
      drone.Start([](SteppedDrone& drone) { return drone.Takeoff(1000, 0); });
  ASSERT_TRUE(IsOver(takeoff));
  EXPECT_FALSE(takeoff.get());
}

TEST_F(MovesInStep, TheEndOfTheSceneWaitsForTheEndOfAMove) {
  drone.is_blocked = true;
  auto move = drone.Start(North(1));
  ASSERT_TRUE(Becomes([&] { return drone.is_commanding.load(); }));
  auto unblocked = UnblockSoon();
  const auto start = std::chrono::steady_clock::now();
  drone.EndUpdate();
  EXPECT_FALSE(drone.is_commanding);
  EXPECT_LT(std::chrono::steady_clock::now() - start,
            std::chrono::milliseconds(900));
  ASSERT_TRUE(IsOver(move));
  EXPECT_FALSE(move.get());
}

TEST_F(MovesInStep, NoMoveBeginsAfterTheEndOfTheScene) {
  drone.EndUpdate();
  auto move = drone.Start(North(1));
  ASSERT_TRUE(IsOver(move));
  EXPECT_FALSE(move.get());

  drone.BeginUpdate();
  drone.SetKinematics(&drone.state);
  EXPECT_TRUE(drone.Finish(drone.Begin(North(1, 0.1f))));
}

TEST_F(MovesInStep, ABlockedMoveHoldsTheSimulationUpOnlyOnce) {
  drone.Begin(North(1));
  drone.is_blocked = true;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 100; ++i) drone.Step();
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(2));

  // Once it gets on, it makes up for the time it has missed and is in step
  // again
  drone.is_blocked = false;
  EXPECT_TRUE(Becomes([&] { return drone.Commands().size() == 3; }));
  for (int i = 0; i < 14; ++i) drone.Step();
  EXPECT_EQ(drone.CommandedSteps(), (std::vector<int>{0, 100, 100, 107, 114}));
}

TEST_F(MovesInStep, TheMoveAfterABlockedOneIsInStep) {
  auto blocked = drone.Begin(North(1));
  drone.is_blocked = true;
  for (int i = 0; i < 20; ++i) drone.Step();
  drone.CancelLastTask();
  drone.is_blocked = false;
  ASSERT_TRUE(IsOver(blocked));

  drone.is_blocked = true;
  auto next = drone.Start(North(2));
  ASSERT_TRUE(Becomes([&] { return drone.is_commanding.load(); }));
  auto unblocked = UnblockSoon();
  for (int i = 0; i < 5; ++i) drone.Step();
  EXPECT_EQ(drone.CommandedSteps().back(), 21);
}

// As the moves of PX4 and of the rover, to which nobody gives a turn
TEST_F(MovesInStep, AMoveWithoutTurnsWaitsByItself) {
  projectairsim::CancelToken token;
  auto wait = std::async(std::launch::async, [&token] {
                token.Try_lock();
                projectairsim::vehicle_apis::FunctionCaller caller(0.02, 1000,
                                                                   token, 0);
                const bool result = caller.WaitForInterval();
                token.Unlock();
                return result;
              }).share();
  EXPECT_EQ(wait.wait_for(std::chrono::milliseconds(20)),
            std::future_status::timeout);
  clock->now = 20'000'000;
  EXPECT_TRUE(IsOver(wait));
  token.Cancel();
}

struct NamedMove {
  const char* name;
  SteppedDrone::Move move;
};

class EveryMoveInStep : public MovesInStep,
                        public ::testing::WithParamInterface<NamedMove> {};

TEST_P(EveryMoveInStep, RepeatsExactly) {
  EXPECT_TRUE(drone.Finish(drone.Begin(GetParam().move)));
  EXPECT_GT(drone.Commands().size(), 30u);
  for (int again = 0; again < 3; ++again) {
    auto other_clock = std::make_shared<SteppedClock>();
    projectairsim::SimClock::Get(other_clock);
    SteppedDrone other(projectairsim::Scene::MakePathTestRobot(), *other_clock);
    other.delay = 300;
    EXPECT_TRUE(other.Finish(other.Begin(GetParam().move)));
    EXPECT_EQ(other.Commands(), drone.Commands());
  }
}

INSTANTIATE_TEST_SUITE_P(
    Moves, EveryMoveInStep,
    ::testing::Values(
        NamedMove{"takeoff", [](SteppedDrone& d) { return d.Takeoff(60, 0); }},
        NamedMove{"land", [](SteppedDrone& d) { return d.Land(60, 0); }},
        NamedMove{"home", [](SteppedDrone& d) { return d.GoHome(60, 1, 0); }},
        NamedMove{"turn",
                  [](SteppedDrone& d) {
                    return d.RotateToYaw(-1, 60, 0.05f, 0.5f, 0);
                  }},
        NamedMove{"path",
                  [](SteppedDrone& d) {
                    return d.MoveOnPath(
                        {{3, 2, -3}, {3, 4, -5}, {0, 0, -2}}, 2, 60,
                        projectairsim::DrivetrainType::ForwardOnly, false, 0,
                        -1, 1, 0);
                  }}),
    [](const auto& move) { return move.param.name; });
}  // namespace

// ---------------------------------------------------------------------------
// Commands for the later stages of the controller: lean, turn rate, motors

// The parameter is whether precise control is on
class FlownByOtherControllers : public PathCompletion,
                                public ::testing::WithParamInterface<bool> {
 protected:
  void SetUp() override {
    PathCompletion::SetUp();
    drone = std::make_unique<FlownDrone>(
        projectairsim::Scene::MakePathTestRobot(GetParam() ? kPrecise : "{}"),
        *clock, projectairsim::Vector3::Zero());
  }

  void ExpectAngles(float roll, float pitch, float yaw) const {
    const projectairsim::Vector3 angles = projectairsim::TransformUtils::ToRPY(
        drone->body.state.pose.orientation);
    EXPECT_NEAR(angles[0], roll, 0.03f);
    EXPECT_NEAR(angles[1], pitch, 0.03f);
    // It takes a moment to turn as fast as asked
    EXPECT_NEAR(angles[2], yaw, GetParam() ? 0.12f : 0.3f);
  }

  float Height() const { return -drone->body.Position().z(); }

  // The throttle that holds it up
  static constexpr float kHover =
      QuadBody::kMass * QuadBody::kGravity / (4 * QuadBody::kMaxThrust);
  std::unique_ptr<FlownDrone> drone;
};

TEST_P(FlownByOtherControllers, LeanTurnAndKeepAHeight) {
  // To the right, nose down, facing right
  EXPECT_TRUE(
      drone->MoveByRollPitchYawZ(0.1f, -0.2f, 1.5708f, -21, 5, clock->now));
  ExpectAngles(0.1f, -0.2f, 1.5708f);
  EXPECT_GT(drone->body.Velocity().y(), 1) << "should fly forward, east";
  EXPECT_LT(drone->body.Velocity().x(), -0.5f) << "and to the right, south";
  if (GetParam()) EXPECT_NEAR(Height(), 21, 0.05f);
}

TEST_P(FlownByOtherControllers, LeanAndTurnAtARate) {
  EXPECT_TRUE(
      drone->MoveByRollPitchYawrateZ(0.1f, -0.2f, 0.5f, -20, 2, clock->now));
  ExpectAngles(0.1f, -0.2f, 1.0f);
  if (GetParam()) EXPECT_NEAR(Height(), 20, 0.05f);
}

TEST_P(FlownByOtherControllers, LeanWithAThrottle) {
  const float height = Height();
  EXPECT_TRUE(drone->MoveByRollPitchYawThrottle(0.1f, 0.05f, 0.2f,
                                                1.1f * kHover, 2, clock->now));
  ExpectAngles(0.1f, 0.05f, 0.2f);
  // A tenth of gravity for 2 s
  EXPECT_NEAR(Height() - height, 1.6f, 0.3f);
}

TEST_P(FlownByOtherControllers, LeanAndTurnAtARateWithAThrottle) {
  const float height = Height();
  EXPECT_TRUE(drone->MoveByRollPitchYawrateThrottle(
      0.1f, 0.05f, 0.5f, 1.1f * kHover, 2, clock->now));
  ExpectAngles(0.1f, 0.05f, 1.0f);
  EXPECT_NEAR(Height() - height, 1.6f, 0.3f);
}

TEST_P(FlownByOtherControllers, TurnAtRatesAndKeepAHeight) {
  EXPECT_TRUE(drone->MoveByAngleRatesZ(0.2f, -0.1f, 0, -20, 1, clock->now));
  ExpectAngles(0.2f, -0.1f, 0);
  if (GetParam()) EXPECT_NEAR(Height(), 20, 0.05f);
}

TEST_P(FlownByOtherControllers, TurnAtRatesWithAThrottle) {
  const float height = Height();
  EXPECT_TRUE(drone->MoveByAngleRatesThrottle(0.2f, -0.1f, 0, 1.1f * kHover, 1,
                                              clock->now));
  ExpectAngles(0.2f, -0.1f, 0);
  EXPECT_NEAR(Height() - height, 0.45f, 0.1f);
}

// Whoever asks for turn rates has a controller for the angles already
TEST_P(FlownByOtherControllers, DoNotTurnBackByThemselves) {
  drone->MoveByAngleRatesThrottle(0, 0, 0, kHover, 0.5f, clock->now);
  drone->body.state.twist.angular.z() = 3;  // a gust
  drone->MoveByAngleRatesThrottle(0, 0, 0, kHover, 2, clock->now);
  EXPECT_NEAR(drone->body.state.twist.angular.z(), 0, 0.2f);
  EXPECT_GT(drone->body.Heading(), 0.1f);
}

TEST_P(FlownByOtherControllers, SetTheMotors) {
  const float height = Height(), more = kHover + 0.005f;
  // Front right, rear left, front left, rear right
  drone->MoveByMotorPWMs(kHover, kHover, kHover, kHover, 1, clock->now);
  ExpectAngles(0, 0, 0);
  EXPECT_NEAR(Height(), height, 0.05f);
  drone->MoveByMotorPWMs(kHover, more, more, kHover, 0.3f, clock->now);
  const projectairsim::Vector3 spin = drone->body.state.twist.angular;
  EXPECT_GT(spin.x(), 0.05f) << "the left side should go up";
  EXPECT_NEAR(spin.y(), 0, 0.01f);
  drone->MoveByMotorPWMs(more, kHover, more, kHover, 0.3f, clock->now);
  EXPECT_GT(drone->body.state.twist.angular.y(), 0.05f)
      << "the nose should go up";
}

TEST_P(FlownByOtherControllers, CantGetMoreThanAllPower) {
  drone->MoveByMotorPWMs(1.5f, 0.5f, 0.5f, -0.5f, 0.1f, clock->now);
  EXPECT_EQ(drone->GetControlSignals(0).at(0), 1);
  EXPECT_EQ(drone->GetControlSignals(3).at(0), 0);
}

TEST_P(FlownByOtherControllers, LiftOffWhenTheMotorsAreStrongEnough) {
  drone->body.ground = drone->body.Position().z() + 0.1f;
  const auto set_all = [this](float power) {
    drone->MoveByMotorPWMs(power, power, power, power, 1, clock->now);
    return drone->GetLandedState();
  };
  EXPECT_EQ(set_all(0), projectairsim::LandedState::Landed);
  EXPECT_EQ(set_all(0.6f * kHover), projectairsim::LandedState::Landed);
  EXPECT_EQ(set_all(1.1f * kHover), projectairsim::LandedState::Flying);
}

TEST_F(PathCompletion, LeansAsFastAsAskedThoughItsRotorsHaveDrag) {
  FlownDrone drone(projectairsim::Scene::MakePathTestRobot(
                       kPrecise, "quadrotor-x", 0.055f, 1, 0, 0.08f),
                   *clock, projectairsim::Vector3::Zero());
  EXPECT_TRUE(drone.MoveByAngleRatesZ(0.5f, 0, 0, -20, 1, clock->now));
  // What it takes to turn to the side has nothing to do with leaning
  EXPECT_NEAR(projectairsim::TransformUtils::ToRPY(
                  drone.body.state.pose.orientation)[0],
              0.5f, 0.03f);
}

TEST_F(PathCompletion, OnlyFourMotorsCanBeSetOneByOne) {
  FlownDrone drone(
      projectairsim::Scene::MakePathTestRobot(kPrecise, "hexarotor-x"), *clock,
      projectairsim::Vector3::Zero());
  EXPECT_THROW(drone.MoveByMotorPWMs(0.5f, 0.5f, 0.5f, 0.5f, 1, clock->now),
               std::invalid_argument);
}

INSTANTIATE_TEST_SUITE_P(WithoutAndWithPreciseControl, FlownByOtherControllers,
                         ::testing::Bool());
