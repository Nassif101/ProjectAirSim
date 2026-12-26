// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for JSBSim physics.

#include <cmath>
#include <limits>
#include <map>
#include <random>
#include <string>

#include "core_sim/actor/robot.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/physics_common_utils.hpp"
#include "core_sim/service_manager.hpp"
#include "core_sim/transforms/transform_utils.hpp"
#include "jsbsim_physics.hpp"
// Windows headers define ERROR, which collides with JSBSim's LogLevel::ERROR.
#ifdef _WIN32
#pragma push_macro("ERROR")
#undef ERROR
#endif
#include "FGFDMExec.h"
#include "models/FGAccelerations.h"
#include "models/FGGroundReactions.h"
#include "models/FGLGear.h"
#include "models/FGPropagate.h"
#ifdef _WIN32
#pragma pop_macro("ERROR")
#endif
#include "fast_physics.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "movers.hpp"
#include "obstacles.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"
#include "vehicle_collision.hpp"

using json = nlohmann::json;

#ifndef PROJECTAIRSIM_SOURCE_DIR
#define PROJECTAIRSIM_SOURCE_DIR ""
#endif

namespace microsoft {
namespace projectairsim {

class Scene {
 public:
  static Robot MakeRobot(const std::string& id,
                         const std::string& working_simulation_path) {
    Transform origin = {{0, 0, 0}, {1, 0, 0, 0}};
    auto callback = [](const std::string& component, LogLevel level,
                       const std::string& message) {};
    Logger logger(callback);
    return Robot(id, origin, logger, TopicManager(logger), "",
                 ServiceManager(logger), StateManager(logger),
                 working_simulation_path);
  }

  static Robot MakeRobotAtHome(const std::string& id,
                               const std::string& working_simulation_path,
                               const GeoPoint& home) {
    Logger logger([](const std::string&, LogLevel, const std::string&) {});
    return Robot(id, {{0, 0, 0}, {1, 0, 0, 0}}, logger, TopicManager(logger),
                 "", ServiceManager(logger), StateManager(logger),
                 HomeGeoPoint(home), working_simulation_path);
  }

  static void LoadRobot(Robot& robot, ConfigJson config_json) {
    robot.Load(config_json);
  }
};

}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;

namespace {

std::string GetProjectAirSimPluginPath() {
  return std::string(PROJECTAIRSIM_SOURCE_DIR) +
         "/unreal/Blocks/Plugins/ProjectAirSim";
}

json MakeJSBSimRobotConfig(
    const std::string& jsbsim_model = "c310",
    const std::string& ground_mode = "constant") {
  auto config = R"({
      "physics-type": "jsbsim-physics",
      "jsbsim-model": "c310",
      "jsbsim-ground-mode": "constant",
      "jsbsim-dt": 0.01,
      "links": [
        {
          "name": "Frame",
          "inertial": {
            "mass": 1.0,
            "inertia": {
              "type": "geometry",
              "geometry": {
                "box": {
                  "size": "0.180 0.110 0.040"
                }
              }
            }
          },
          "collision": {
            "restitution": 0.1,
            "friction": 0.5
          }
        }
      ]
    })"_json;
  config["jsbsim-model"] = jsbsim_model;
  config["jsbsim-ground-mode"] = ground_mode;
  return config;
}

projectairsim::Robot MakeJSBSimRobot(
    const std::string& id,
    const std::string& jsbsim_model = "c310") {
  auto robot =
      projectairsim::Scene::MakeRobot(id, GetProjectAirSimPluginPath());
  auto config = MakeJSBSimRobotConfig(jsbsim_model);
  projectairsim::Scene::LoadRobot(robot, config);
  return robot;
}

projectairsim::Kinematics MakeKinematics(
    const projectairsim::Vector3& position,
    const projectairsim::Quaternion& orientation,
    const projectairsim::Vector3& linear_velocity) {
  projectairsim::Kinematics kinematics;
  kinematics.pose.position = position;
  kinematics.pose.orientation = orientation;
  kinematics.twist.linear = linear_velocity;
  kinematics.twist.angular = projectairsim::Vector3::Zero();
  kinematics.accels.linear = projectairsim::Vector3::Zero();
  kinematics.accels.angular = projectairsim::Vector3::Zero();
  return kinematics;
}

constexpr TimeNano kTinyStepNanos = 1;
constexpr TimeNano kThreeMsNanos = 3000000;
constexpr TimeNano kTwentyMsNanos = 20000000;

}  // namespace

TEST(JSBSimPhysicsBody, StoresConfiguredDt) {
  json json = R"({
      "physics-type": "jsbsim-physics",
      "jsbsim-model": "c310",
      "jsbsim-dt": 0.01,
      "links": [ { "name": "Frame" } ]
    })"_json;
  auto robot = projectairsim::Scene::MakeRobot("a",
                                               GetProjectAirSimPluginPath());
  projectairsim::Scene::LoadRobot(robot, json);

  projectairsim::JSBSimPhysicsBody body(robot);

  EXPECT_DOUBLE_EQ(body.GetJSBSimDtSec(), 0.01);
}

TEST(JSBSimPhysicsModel, AdvancesOnTickShorterThanConfiguredJSBSimDt) {
  auto robot = MakeJSBSimRobot("short_pas_tick");
  robot.SetStartLanded(false);
  robot.UpdateKinematics(
      MakeKinematics({0.0f, 0.0f, -10.0f},
                     projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f,
                                                                 0.0f),
                     {10.0f, 0.0f, 0.0f}));

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kThreeMsNanos, body);
  const double first_time = robot.GetJSBSimModel()->GetSimTime();
  const auto first_position = robot.GetKinematics().pose.position;
  model.StepPhysicsBody(kThreeMsNanos, body);
  const double second_time = robot.GetJSBSimModel()->GetSimTime();
  const auto second_position = robot.GetKinematics().pose.position;

  EXPECT_NEAR(first_time, 0.003, 1e-9);
  EXPECT_NEAR(second_time, 0.006, 1e-9);
  EXPECT_GT((second_position - first_position).norm(), 1e-5f);
}

TEST(JSBSimPhysicsModel, UsesConfiguredJSBSimDtAsMaximumSubstep) {
  auto robot = MakeJSBSimRobot("long_pas_tick");
  robot.SetStartLanded(false);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kTwentyMsNanos, body);

  EXPECT_NEAR(robot.GetJSBSimModel()->GetSimTime(), 0.02, 1e-9);
  EXPECT_DOUBLE_EQ(robot.GetJSBSimModel()->GetDeltaT(), 0.01);
}

TEST(JSBSimPhysicsModel, TickEqualToJSBSimDtRunsOneFrame) {
  // TimeSec is a float: a 3 ms tick converted through it is 0.0030000000261 s.
  // Splitting that against a 0.003 s JSBSim dt used to add a ~3e-11 s frame.
  auto config = MakeJSBSimRobotConfig();
  config["jsbsim-dt"] = 0.003;
  auto robot =
      projectairsim::Scene::MakeRobot("one_frame", GetProjectAirSimPluginPath());
  projectairsim::Scene::LoadRobot(robot, config);
  robot.SetStartLanded(false);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kThreeMsNanos, body);
  const auto first_frame = robot.GetJSBSimModel()->GetFrame();
  const double first_time = robot.GetJSBSimModel()->GetSimTime();
  model.StepPhysicsBody(kThreeMsNanos, body);

  EXPECT_EQ(robot.GetJSBSimModel()->GetFrame(), first_frame + 1);
  EXPECT_NEAR(robot.GetJSBSimModel()->GetSimTime() - first_time, 0.003,
              1e-15);
  EXPECT_DOUBLE_EQ(robot.GetJSBSimModel()->GetDeltaT(), 0.003);
}

TEST(JSBSimPhysicsModel, QuadrotorRestingOnContactsStaysLevel) {
  // quadrotor_x stands on four STRUCTURE contacts with high static friction.
  // A spurious sub-nanosecond frame per tick made the friction solver chatter
  // at its static limit and rock the vehicle by several degrees.
  auto config = MakeJSBSimRobotConfig("quadrotor_x");
  config["jsbsim-dt"] = 0.003;
  auto robot =
      projectairsim::Scene::MakeRobot("resting_quad", GetProjectAirSimPluginPath());
  projectairsim::Scene::LoadRobot(robot, config);
  const double ground_asl_m = static_cast<double>(
      robot.GetEnvironment().home_geo_point.geo_point.altitude);
  robot.SetCallbackTerrainElevationUpdated(
      [=](double, double) { return ground_asl_m; });
  // The contacts sit 0.3193 m below the reference point; start them just
  // touching the ground.
  robot.UpdateKinematics(MakeKinematics(
      {0.0f, 0.0f, -0.32f},
      projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f, 0.0f),
      projectairsim::Vector3::Zero()));
  robot.UpdateEnvironment();
  robot.SetStartLanded(true);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  for (int tick = 0; tick < 2000; ++tick) {  // 6 s of sim time
    model.StepPhysicsBody(kThreeMsNanos, body);
  }

  auto* fdm = robot.GetJSBSimModel().get();
  EXPECT_LT(std::abs(fdm->GetPropertyValue("attitude/phi-deg")), 0.05);
  EXPECT_LT(std::abs(fdm->GetPropertyValue("attitude/theta-deg")), 0.05);
  EXPECT_LT(std::abs(fdm->GetPropertyValue("forces/fby-gear-lbs")), 0.5);
  EXPECT_LT(std::abs(fdm->GetPropertyValue("forces/fbx-gear-lbs")), 0.5);
  EXPECT_LT(std::abs(fdm->GetPropertyValue("position/h-agl-ft")), 2.0);
}

namespace {

// Steps a c310 once, then corrupts its JSBSim altitude and steps again.
void ExpectDivergedStateIsFrozen(double corrupted_altitude_asl_ft) {
  auto robot = MakeJSBSimRobot("diverged");
  robot.SetStartLanded(false);
  robot.UpdateKinematics(
      MakeKinematics({1.0f, 2.0f, -50.0f},
                     projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f,
                                                                 0.0f),
                     {20.0f, 0.0f, 0.0f}));
  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kThreeMsNanos, body);
  robot.SetCollisionImpulse({{900.0f, 0.0f, 0.0f},
                             {0.0f, 0.0f, 0.0f},
                             {1.0f, 0.0f, 0.0f},
                             robot.GetKinematics().pose.position});
  model.StepPhysicsBody(kThreeMsNanos, body);
  ASSERT_FALSE(body->HasDivergedState());
  const auto last_valid = robot.GetKinematics();
  ASSERT_GT(last_valid.contact_accels.linear.x(), 1.0f);

  // Another vehicle hits it in the same step, too
  robot.GetJSBSimModel()->GetPropagate()->SetAltitudeASL(
      corrupted_altitude_asl_ft);
  robot.SetCollisionImpulse({{900.0f, 0.0f, 0.0f},
                             {0.0f, 0.0f, 0.0f},
                             {1.0f, 0.0f, 0.0f},
                             last_valid.pose.position});
  EXPECT_NO_THROW(model.StepPhysicsBody(kThreeMsNanos, body));
  EXPECT_TRUE(body->HasDivergedState());
  EXPECT_TRUE(robot.GetKinematics().twist.linear.isZero());

  const double frozen_jsbsim_time = robot.GetJSBSimModel()->GetSimTime();
  for (int tick = 0; tick < 10; ++tick) {
    EXPECT_NO_THROW(model.StepPhysicsBody(kThreeMsNanos, body));
  }
  EXPECT_FALSE(robot.GetCollisionImpulse().has_value());
  EXPECT_EQ(robot.GetCollisionBodyState().properties.mass_inv, 0.0f)
      << "Nobody can push it away";
  // JSBSim is no longer stepped and the robot stays at its last valid pose.
  EXPECT_DOUBLE_EQ(robot.GetJSBSimModel()->GetSimTime(), frozen_jsbsim_time);
  const auto kin = robot.GetKinematics();
  EXPECT_TRUE(kin.pose.position.isApprox(last_valid.pose.position));
  EXPECT_TRUE(kin.pose.orientation.isApprox(last_valid.pose.orientation));
  EXPECT_TRUE(kin.twist.linear.isZero());
  EXPECT_TRUE(kin.twist.angular.isZero());
  EXPECT_TRUE(kin.GetTotalAccels().linear.isZero());

  // A script can still put it somewhere else
  const auto moved = MakeKinematics(
      {7.0f, 2.0f, -50.0f}, last_valid.pose.orientation, {0.0f, 0.0f, 0.0f});
  robot.UpdateKinematics(moved);
  EXPECT_NO_THROW(model.StepPhysicsBody(kThreeMsNanos, body));
  EXPECT_TRUE(
      robot.GetKinematics().pose.position.isApprox(moved.pose.position));
}

}  // namespace

TEST(JSBSimPhysicsModel, StateBelowGroundFreezesRobotInsteadOfThrowing) {
  ExpectDivergedStateIsFrozen(-1.0e6);  // a flipped airframe sinking
}

TEST(JSBSimPhysicsModel, NonFiniteStateFreezesRobotInsteadOfThrowing) {
  ExpectDivergedStateIsFrozen(std::numeric_limits<double>::quiet_NaN());
}

TEST(JSBSimPhysicsModel, NormalFlightIsNotFlaggedAsDiverged) {
  auto robot = MakeJSBSimRobot("normal_flight");
  robot.SetStartLanded(false);
  robot.UpdateKinematics(
      MakeKinematics({0.0f, 0.0f, -300.0f},
                     projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f,
                                                                 0.0f),
                     {60.0f, 0.0f, 0.0f}));
  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  for (int tick = 0; tick < 1000; ++tick) {  // 3 s of free flight
    model.StepPhysicsBody(kThreeMsNanos, body);
  }

  EXPECT_FALSE(body->HasDivergedState());
  EXPECT_NEAR(robot.GetJSBSimModel()->GetSimTime(), 3.0, 1e-9);
}

TEST(JSBSimPhysicsModel, TickEqualToJSBSimDtIsASingleJSBSimStep) {
  // 0.004 s is not exact as a 32-bit float: the tick arrives 1.9e-10 s longer
  // than the configured JSBSim step and must not cause a second, tiny step.
  auto robot = projectairsim::Scene::MakeRobot("equal_pas_tick",
                                               GetProjectAirSimPluginPath());
  auto config = MakeJSBSimRobotConfig();
  config["jsbsim-dt"] = 0.004;
  projectairsim::Scene::LoadRobot(robot, config);
  robot.SetStartLanded(false);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;
  constexpr TimeNano kFourMsNanos = 4000000;

  model.StepPhysicsBody(kFourMsNanos, body);
  const auto frame_after_first_tick = robot.GetJSBSimModel()->GetFrame();
  model.StepPhysicsBody(kFourMsNanos, body);

  EXPECT_EQ(robot.GetJSBSimModel()->GetFrame() - frame_after_first_tick, 1u);
  EXPECT_NEAR(robot.GetJSBSimModel()->GetSimTime(), 0.008, 1e-8);
  EXPECT_DOUBLE_EQ(robot.GetJSBSimModel()->GetDeltaT(), 0.004);
}

TEST(JSBSimPhysicsModel, LongTickIsSplitIntoEqualSubsteps) {
  auto robot = MakeJSBSimRobot("uneven_pas_tick");   // jsbsim-dt 0.01
  robot.SetStartLanded(false);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;
  constexpr TimeNano kTwentyFiveMsNanos = 25000000;

  model.StepPhysicsBody(kTwentyFiveMsNanos, body);
  const auto frame_after_first_tick = robot.GetJSBSimModel()->GetFrame();
  model.StepPhysicsBody(kTwentyFiveMsNanos, body);

  EXPECT_EQ(robot.GetJSBSimModel()->GetFrame() - frame_after_first_tick, 3u);
  EXPECT_NEAR(robot.GetJSBSimModel()->GetSimTime(), 0.05, 1e-8);
}

TEST(JSBSimPhysicsModel, CalcNextKinematicsGrounded) {
  projectairsim::JSBSimPhysicsModel model;
  const projectairsim::Vector3 position = {1.0f, 2.0f, -3.0f};
  constexpr float kRoll = 0.3f;
  constexpr float kPitch = -0.2f;
  constexpr float kYaw = 1.1f;
  const auto orientation =
      projectairsim::TransformUtils::ToQuaternion(kRoll, kPitch, kYaw);

  const auto kin = model.CalcNextKinematicsGrounded(position, orientation);
  const auto rpy = projectairsim::TransformUtils::ToRPY(kin.pose.orientation);

  EXPECT_EQ(kin.accels.linear, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.accels.angular, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.twist.linear, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.twist.angular, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.pose.position, position);
  EXPECT_NEAR(rpy.x(), 0.0f, 1e-5f);
  EXPECT_NEAR(rpy.y(), 0.0f, 1e-5f);
  EXPECT_NEAR(rpy.z(), kYaw, 1e-5f);
}

TEST(JSBSimPhysicsModel, RobotConfigUsesConstantGroundMode) {
  auto robot = MakeJSBSimRobot("constant_ground_config");

  EXPECT_EQ(robot.GetJSBSimGroundSettings().mode,
            projectairsim::JSBSimGroundMode::kConstant);
}

TEST(JSBSimPhysicsModel, ConstantGroundModeUsesInitialTerrainSample) {
  auto robot = MakeJSBSimRobot("constant_ground_initial_sample");
  constexpr double kTerrainElevationASLM = 12.5;
  robot.SetCallbackTerrainElevationUpdated(
      [=](double, double) { return kTerrainElevationASLM; });
  robot.UpdateKinematics(
      MakeKinematics({10.0f, 20.0f, -6.0f},
                     projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f,
                                                                 0.0f),
                     projectairsim::Vector3::Zero()));

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kTinyStepNanos, body);

  const double terrain_elevation_asl_m =
      robot.GetJSBSimModel()->GetPropagate()->GetTerrainElevation() *
      projectairsim::MathUtils::feets_to_meters;
  EXPECT_NEAR(terrain_elevation_asl_m, kTerrainElevationASLM, 1e-4);
}

// Unreal tells the height of the terrain. With the mode "terrain" it stores the
// one below the airplane once per frame, so not at once when a script moves it.
TEST(JSBSimPhysicsModel, StandsWhereAScriptPutsItOnLowerTerrain) {
  const auto get_terrain = [](double x, double) {
    return x < 500.0 ? 0.0 : -20.0;
  };
  for (const char* ground_mode : {"constant", "terrain"}) {
    SCOPED_TRACE(ground_mode);
    auto robot = projectairsim::Scene::MakeRobot("moved_to_lower_terrain",
                                                 GetProjectAirSimPluginPath());
    const auto config = MakeJSBSimRobotConfig("c310", ground_mode);
    projectairsim::Scene::LoadRobot(robot, config);
    robot.SetStartLanded(false);
    robot.SetCallbackTerrainElevationUpdated(get_terrain);
    const auto put_to = [&robot](float x, float z) {
      robot.UpdateKinematics(
          MakeKinematics({x, 0.0f, z}, projectairsim::Quaternion::Identity(),
                         projectairsim::Vector3::Zero()));
    };
    put_to(0.0f, -1.2f);
    robot.UpdateEnvironment();
    if (robot.GetJSBSimGroundSettings().mode ==
        projectairsim::JSBSimGroundMode::kTerrain) {
      robot.SetCachedTerrainElevationASL(get_terrain(0.0, 0.0));
    }

    auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
    projectairsim::JSBSimPhysicsModel model;
    const auto expect_stands_at = [&](float z) {
      for (int tick = 0; tick < 1000; ++tick) {
        model.StepPhysicsBody(kThreeMsNanos, body);
        ASSERT_LT(robot.GetKinematics().twist.linear.norm(), 3.0f) << tick;
      }
      EXPECT_NEAR(robot.GetKinematics().pose.position.z(), z, 0.01f);
    };
    expect_stands_at(-1.012f);
    put_to(1000.0f, 20.0f - 1.2f);
    expect_stands_at(20.0f - 1.012f);
    put_to(0.0f, -1.2f);
    expect_stands_at(-1.012f);
  }
}

TEST(JSBSimPhysicsModel, StepPhysicsBodyStartLandedStillAdvancesJSBSim) {
  auto robot = MakeJSBSimRobot("start_landed");
  robot.SetStartLanded(true);

  const auto initial_kin = MakeKinematics(
      {2.0f, 3.0f, -4.0f},
      projectairsim::TransformUtils::ToQuaternion(0.2f, -0.1f, 0.6f),
      projectairsim::Vector3::Zero());
  robot.UpdateKinematics(initial_kin);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kThreeMsNanos, body);

  const auto kin = robot.GetKinematics();
  EXPECT_NEAR(robot.GetJSBSimModel()->GetSimTime(), 0.003, 1e-9);
  EXPECT_TRUE(kin.pose.position.allFinite());
  EXPECT_TRUE(kin.twist.linear.allFinite());
  EXPECT_TRUE(kin.accels.linear.allFinite());
}

TEST(JSBSimPhysicsModel, LinearAccelerationUsesBodyForcePlusGravity) {
  auto robot = MakeJSBSimRobot("body_force_acceleration", "c310");
  robot.UpdateKinematics(MakeKinematics(
      {0.0f, 0.0f, -4.0f},
      projectairsim::TransformUtils::ToQuaternion(0.2f, -0.15f, 0.7f),
      {12.0f, -3.0f, 0.5f}));

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;
  model.StepPhysicsBody(kThreeMsNanos, body);

  const auto kin = robot.GetKinematics();
  const auto accelerations = robot.GetJSBSimModel()->GetAccelerations();
  const projectairsim::Vector3 specific_force_body(
      accelerations->GetBodyAccel(1) *
          projectairsim::MathUtils::feets_to_meters,
      accelerations->GetBodyAccel(2) *
          projectairsim::MathUtils::feets_to_meters,
      accelerations->GetBodyAccel(3) *
          projectairsim::MathUtils::feets_to_meters);
  const auto expected_world =
      projectairsim::PhysicsUtils::TransformVectorToWorldFrame(
          specific_force_body, kin.pose.orientation) +
      robot.GetEnvironment().env_info.gravity;

  EXPECT_TRUE(kin.accels.linear.isApprox(expected_world, 1e-5f));
}

TEST(JSBSimPhysicsModel, StepPhysicsBodyTakeoffCommandReleasesGroundedState) {
  auto robot = MakeJSBSimRobot("takeoff_releases_grounded", "c310");
  robot.SetStartLanded(true);

  const auto initial_kin =
      MakeKinematics({0.0f, 0.0f, -4.0f},
                     projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f,
                                                                 0.0f),
                     projectairsim::Vector3::Zero());
  robot.UpdateKinematics(initial_kin);
  robot.GetJSBSimModel()->SetPropertyValue("projectairsim/takeoff", 1.0);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kTwentyMsNanos, body);

  const auto kin = robot.GetKinematics();
  EXPECT_FALSE(kin.twist.linear.isZero());
  EXPECT_FALSE(kin.accels.linear.isZero());
}

TEST(JSBSimPhysicsModel, StepPhysicsBodyGroundCollisionAdvancesJSBSimOnce) {
  auto robot = MakeJSBSimRobot("landing_collision");
  robot.SetStartLanded(false);

  const auto initial_kin = MakeKinematics(
      {0.0f, 0.0f, -4.0f},
      projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f, -0.4f),
      {0.0f, 0.0f, 1.0f});
  robot.UpdateKinematics(initial_kin);

  projectairsim::CollisionInfo collision(
      true, {0.0f, 0.0f, -1.0f}, {3.0f, 4.0f, -9.8f},
      {3.0f, 4.0f, -10.0f}, 0.25f, 0, "ground", 0);
  robot.UpdateCollisionInfo(collision);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kThreeMsNanos, body);

  const auto kin = robot.GetKinematics();
  EXPECT_NEAR(robot.GetJSBSimModel()->GetSimTime(), 0.003, 1e-9);
  EXPECT_TRUE(kin.pose.position.allFinite());
  EXPECT_TRUE(kin.twist.linear.allFinite());
  EXPECT_TRUE(kin.accels.linear.allFinite());
}

TEST(JSBSimPhysicsModel,
     StepPhysicsBodyPitchedGroundCollisionKeepsJSBSimAttitude) {
  auto robot = MakeJSBSimRobot("pitched_landing_collision");
  robot.SetStartLanded(false);

  const auto initial_kin = MakeKinematics(
      {0.0f, 0.0f, -4.0f},
      projectairsim::TransformUtils::ToQuaternion(0.0f, 0.25f, -0.4f),
      {0.0f, 0.0f, 1.0f});
  robot.UpdateKinematics(initial_kin);

  projectairsim::CollisionInfo collision(
      true, {0.0f, 0.0f, -1.0f}, {3.0f, 4.0f, -9.8f},
      {3.0f, 4.0f, -10.0f}, 0.25f, 0, "ground", 0);
  robot.UpdateCollisionInfo(collision);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kThreeMsNanos, body);

  const auto kin = robot.GetKinematics();
  const auto rpy = projectairsim::TransformUtils::ToRPY(kin.pose.orientation);
  EXPECT_NEAR(robot.GetJSBSimModel()->GetSimTime(), 0.003, 1e-9);
  EXPECT_NEAR(rpy.y(), 0.25f, 1e-4f);
}

TEST(JSBSimPhysicsModel, StepPhysicsBodyNonGroundCollisionUsesCollisionResponse) {
  auto robot = MakeJSBSimRobot("wall_collision");
  robot.SetStartLanded(false);

  const auto initial_kin =
      MakeKinematics({0.0f, 0.0f, -4.0f},
                     projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f,
                                                                 0.0f),
                     {1.0f, 0.0f, 0.0f});
  robot.UpdateKinematics(initial_kin);

  projectairsim::CollisionInfo collision(
      true, {-1.0f, 0.0f, 0.0f}, {10.0f, 0.0f, -4.0f},
      {10.0f, 0.0f, -4.0f}, 0.5f, 0, "wall", 0);
  robot.UpdateCollisionInfo(collision);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kTinyStepNanos, body);

  const auto kin = robot.GetKinematics();
  EXPECT_EQ(kin.accels.linear, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.accels.angular, projectairsim::Vector3::Zero());
  EXPECT_LT(kin.twist.linear.x(), 0.0f);
  EXPECT_NEAR(kin.twist.linear.y(), 0.0f, 1e-6f);
  EXPECT_NEAR(kin.twist.linear.z(), 0.0f, 1e-6f);
  EXPECT_NEAR(kin.pose.position.x(), 9.5f, 1e-5f);
  EXPECT_NEAR(kin.pose.position.y(), 0.0f, 1e-6f);
  EXPECT_NEAR(kin.pose.position.z(), -4.0f, 1e-6f);
}

TEST(JSBSimPhysicsModel, CollisionOverrideSyncsNextNoCollisionStep) {
  auto robot = MakeJSBSimRobot("collision_sync");
  robot.SetStartLanded(false);

  const auto initial_kin =
      MakeKinematics({0.0f, 0.0f, -4.0f},
                     projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f,
                                                                 0.0f),
                     {1.0f, 0.0f, 0.0f});
  robot.UpdateKinematics(initial_kin);

  projectairsim::CollisionInfo collision(
      true, {-1.0f, 0.0f, 0.0f}, {10.0f, 0.0f, -4.0f},
      {10.0f, 0.0f, -4.0f}, 0.5f, 0, "wall", 0);
  robot.UpdateCollisionInfo(collision);

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kTinyStepNanos, body);
  const auto collision_kin = robot.GetKinematics();

  robot.UpdateCollisionInfo(projectairsim::CollisionInfo());
  model.StepPhysicsBody(kTinyStepNanos, body);

  const auto no_collision_kin = robot.GetKinematics();
  EXPECT_GT(no_collision_kin.pose.position.x(),
            collision_kin.pose.position.x() - 0.05f);
  EXPECT_NEAR(no_collision_kin.pose.position.y(), collision_kin.pose.position.y(),
              0.05f);
  EXPECT_NEAR(no_collision_kin.pose.position.z(), collision_kin.pose.position.z(),
              0.05f);
}

// Airplanes that look for obstacles themselves. Their wheels belong to JSBSim.
class AirplaneAmongObstacles : public ::testing::Test {
 protected:
  using Vector3 = projectairsim::Vector3;
  using Vector3d = Eigen::Vector3d;

  class Clock : public projectairsim::SteppableClock {
   public:
    using SteppableClock::Step;
  };

  void TearDown() override {
    projectairsim::SimClock::Get(
        std::make_shared<projectairsim::SteppableClock>());
  }

  void AddBox(const std::string& name, const Vector3d& low,
              const Vector3d& high) {
    std::vector<Vector3d> corners;
    for (double x : {low.x(), high.x()})
      for (double y : {low.y(), high.y()})
        for (double z : {low.z(), high.z()}) corners.emplace_back(x, y, z);
    obstacles_.Add(name, corners);
  }

  void AddGround(double z) {
    AddBox("Ground", {-9000, -9000, z}, {9000, 9000, z + 10});
  }

  // Has to be called after the obstacles have been added
  void Load(const std::string& model, const std::string& ground_mode,
            const Vector3& position, const Vector3& velocity, float roll = 0.0f,
            bool has_body = true, float pitch = 0.0f) {
    LoadRobot("Plane", model, ground_mode, position, velocity, roll, pitch);
    body_ = std::make_shared<projectairsim::JSBSimPhysicsBody>(*robot_);
    if (has_body)
      body_->SetObstacles(&obstacles_, {});
    else
      body_->SetGround(&obstacles_);
    projectairsim::SimClock::Get(clock_ = std::make_shared<Clock>());
  }

  void LoadRobot(const std::string& name, const std::string& model,
                 const std::string& ground_mode, const Vector3& position,
                 const Vector3& velocity, float roll = 0.0f,
                 float pitch = 0.0f) {
    // Far from the equator, up and away from the centre of the earth are not
    // the same
    robot_ = std::make_unique<projectairsim::Robot>(
        projectairsim::Scene::MakeRobotAtHome(
            name, GetProjectAirSimPluginPath(),
            projectairsim::GeoPoint(47.641468, -122.140165, 122.0f)));
    auto config = MakeJSBSimRobotConfig(model, ground_mode);
    if (model == "Rascal110-JSBSim") {  // brings its own engine and systems
      config["jsbsim-aircraft-path"] = ".";
      config["jsbsim-engine-path"] = model + "/Engines";
      config["jsbsim-systems-path"] = model + "/Systems";
    }
    config["jsbsim-dt"] = jsbsim_dt_;
    if (!has_friction_) config["links"][0]["collision"].erase("friction");
    config["links"][0]["inertial"]["inertia"]["geometry"]["box"]["size"] =
        body_box_;
    projectairsim::Scene::LoadRobot(*robot_, config);
    robot_->SetStartLanded(false);
    robot_->UpdateKinematics(MakeKinematics(
        position,
        projectairsim::TransformUtils::ToQuaternion(roll, pitch, 0.0f),
        velocity));
    robot_->UpdateEnvironment();
  }

  void Step() {
    clock_->Step();
    model_.StepPhysicsBody(kThreeMsNanos, body_);
  }

  void Fly(double seconds) {
    for (int i = 0; i < std::lround(seconds / 0.003); ++i) Step();
  }

  Vector3 Position() const { return robot_->GetKinematics().pose.position; }
  Vector3 Velocity() const { return robot_->GetKinematics().twist.linear; }

  // The places with which JSBSim lets the airplane touch the ground: either its
  // wheels or the others
  std::vector<Vector3> GetContactPoints(bool are_wheels) const {
    const auto pose = robot_->GetKinematics().pose;
    const auto reactions = robot_->GetJSBSimModel()->GetGroundReactions();
    std::vector<Vector3> points;
    for (int i = 0; i < reactions->GetNumGearUnits(); ++i) {
      if (reactions->GetGearUnit(i)->IsBogey() != are_wheels) continue;
      const auto place = reactions->GetGearUnit(i)->GetBodyLocation();
      points.push_back(pose.position +
                       pose.orientation * Vector3(0.3048 * place(1),
                                                  0.3048 * place(2),
                                                  0.3048 * place(3)));
    }
    return points;
  }

  double jsbsim_dt_ = 0.01;   // s, longer than a step of the simulator
  bool has_friction_ = true;  // does the configuration tell it?
  std::string body_box_ = "0.180 0.110 0.040";
  projectairsim::Obstacles obstacles_;
  std::unique_ptr<projectairsim::Robot> robot_;
  std::shared_ptr<projectairsim::JSBSimPhysicsBody> body_;
  projectairsim::JSBSimPhysicsModel model_;
  std::shared_ptr<Clock> clock_;
};

TEST_F(AirplaneAmongObstacles, DoesNotFlyThroughAWall) {
  AddGround(0);
  AddBox("Wall", {100, -300, -300}, {110, 300, 10});
  Load("c310", "constant", {0, 0, -50}, {60, 0, 0});
  for (int i = 0; i < 8000; ++i) {
    Step();
    ASSERT_TRUE(Position().allFinite() && Velocity().allFinite()) << i;
    for (const Vector3& point : GetContactPoints(false)) {
      ASSERT_LT(point.x(), 100.0f) << i;
      ASSERT_LT(point.z(), 0.0f) << i;
    }
    for (const Vector3& point : GetContactPoints(true))
      ASSERT_LT(point.z(), 1.1f) << i << " Wheels have springs";
  }
  const auto events = robot_->DrainStepEvents();
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events[0]["object_name"], "Wall");
  EXPECT_LT(Velocity().norm(), 0.05f);
}

// Its wheels are not solid while it is upright. When it tips over at the wall,
// they become solid, and they may be in the wall then.
// Two of them fly into each other, and neither does JSBSim lose the push nor
// does anybody fly through the other one
TEST_F(AirplaneAmongObstacles, PushesAnotherOneThatItHits) {
  projectairsim::SimClock::Get(clock_ = std::make_shared<Clock>());
  projectairsim::Movers movers(&obstacles_);
  std::vector<std::unique_ptr<projectairsim::Robot>> planes;
  std::vector<std::shared_ptr<projectairsim::JSBSimPhysicsBody>> bodies;
  for (const std::string name : {"Plane1", "Plane2"}) {
    const bool is_first = planes.empty();
    LoadRobot(name, "Rascal110-JSBSim", "terrain",
              Vector3(is_first ? 0.0f : 2.5f, 0.0f, -100.0f),
              Vector3(is_first ? 8.0f : 0.0f, 0.0f, 0.0f));
    auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(*robot_);
    ASSERT_TRUE(body->SetObstacles(&obstacles_, {}));
    movers.AddRobot(*robot_, body, &body->GetContacts());
    bodies.push_back(std::move(body));
    planes.push_back(std::move(robot_));
  }
  const auto step = [&]() {
    clock_->Step();
    for (const auto& body : bodies) model_.PlanStep(kThreeMsNanos, body);
    movers.Meet(0.003f);
    for (const auto& body : bodies) {
      model_.FinishStep(kThreeMsNanos, body);
      movers.FinishStepOf(*body);
    }
  };
  const auto get_speed = [&](int i) {
    return planes[i]->GetKinematics().twist.linear.x();
  };
  const auto get_place = [&](int i) {
    return planes[i]->GetKinematics().pose.position.x();
  };

  float before = 0.0f, together = 0.0f;
  bool have_met = false;
  for (int i = 0; i < 200 && !have_met; ++i) {
    before = get_speed(1);
    together = get_speed(0) + get_speed(1);
    step();
    have_met = planes[1]->GetCollisionInfo().has_collided;
  }
  ASSERT_TRUE(have_met);
  EXPECT_TRUE(planes[0]->GetCollisionInfo().has_collided);
  EXPECT_GT(get_speed(1), before + 0.5f);
  EXPECT_NEAR(get_speed(0) + get_speed(1), together, 0.05f);
  for (int i = 0; i < 300; ++i) {
    step();
    ASSERT_LT(get_place(0), get_place(1));
  }
}

TEST_F(AirplaneAmongObstacles, StaysInFrontOfAWallWhenItTipsOver) {
  AddGround(0);
  AddBox("Wall", {20, -400, -80}, {22, 400, 0.5});
  std::mt19937 random(9000);
  const auto between = [&](float low, float high) {
    return low + (high - low) * static_cast<float>(random() / 4294967296.0);
  };
  int tipped = 0;
  for (int run = 0; run < 60; ++run) {
    SCOPED_TRACE(run);
    const float speed = between(8, 60), yaw = between(-1.2f, 1.2f);
    const float roll = between(-0.9f, 0.9f), pitch = between(-0.4f, 0.5f);
    const float height = 3 + 6 * std::abs(std::sin(roll)) + between(0, 8);
    const Vector3 place(20 - between(6, 15), 0, -height);  // over the ground
    Load("c310", "terrain", place, {0, 0, 0});
    robot_->UpdateKinematics(MakeKinematics(
        place, projectairsim::TransformUtils::ToQuaternion(roll, pitch, yaw),
        {speed * std::cos(yaw), speed * std::sin(yaw), 0}));
    Fly(9);
    EXPECT_LT(Position().x(), 20.0f);
    const Vector3 up =
        robot_->GetKinematics().pose.orientation * Vector3(0, 0, -1);
    tipped += up.z() > -0.5f;
  }
  EXPECT_GT(tipped, 3);
}

// The wall ends behind its wing. When the airplane gets up, no part of its tail
// may become solid that is in the wall by then.
TEST_F(AirplaneAmongObstacles, StaysInFrontOfAWallWhenItGetsUpAgain) {
  AddGround(0);
  AddBox("Wall", {-3, 0.4, -60}, {-0.5, 0.6, 0});
  Load("Rascal110-JSBSim", "terrain", {0, 0, -40}, {0, 2, 0}, 1.4f);
  auto start = robot_->GetKinematics();
  start.twist.angular = Vector3(-6, 0, 0);
  robot_->UpdateKinematics(start);
  for (int i = 0; i < 300; ++i) {
    Step();
    const auto pose = robot_->GetKinematics().pose;
    const Vector3 tail =
        pose.position + pose.orientation * Vector3(-0.82f, 0, 0);
    if (tail.x() < -0.5f) ASSERT_LT(tail.y(), 0.4f) << i;
  }
}

// Wherever the scene has its origin, and also without collisions
TEST_F(AirplaneAmongObstacles, RollsOnTheGround) {
  std::vector<Vector3> ends;
  for (const std::string mode : {"constant", "terrain"})
    for (float height : {0.0f, 1.0f, -7.0f})
      for (bool has_body : {true, false}) {
        SCOPED_TRACE(mode);
        SCOPED_TRACE(height);
        SCOPED_TRACE(has_body);
        obstacles_.Clear();
        AddGround(-height);
        Load("c310", mode, {0, 0, -height - 1.2f}, {25, 0, 0}, 0.0f, has_body);
        Fly(4);
        ends.push_back(Position() + Vector3(0, 0, height));
        EXPECT_LT((ends.back() - ends.front()).norm(), 0.01f);
        EXPECT_TRUE(robot_->DrainStepEvents().empty())
            << "Nothing but its wheels should touch the ground";
      }
  EXPECT_GT(ends.front().x(), 40.0f);
  EXPECT_LT(ends.front().z(), -0.5f) << "Should stand on its wheels";
  EXPECT_GT(ends.front().z(), -1.2f);
}

TEST_F(AirplaneAmongObstacles, StartsWhereItWasPut) {
  AddGround(0);
  for (bool has_body : {true, false}) {
    const Vector3 place(3000, -2000, -50);
    Load("c310", "constant", place, {40, 0, 0}, 0.0f, has_body);
    Step();
    EXPECT_LT((Position() - place - Vector3(0.12f, 0, 0)).norm(), 0.002f);
    EXPECT_LT((Velocity() - Vector3(40, 0, 0)).norm(), 0.1f);
  }
}

// The scene is loaded and still paused
TEST_F(AirplaneAmongObstacles, StandsWhereAScriptPutsItBeforeTheFirstStep) {
  AddGround(0);
  for (const std::string mode : {"constant", "terrain"})
    for (float loaded_at : {-1.2f, -40.0f})
      for (float put_to : {-1.2f, -3.0f}) {
        SCOPED_TRACE(mode);
        SCOPED_TRACE(loaded_at);
        SCOPED_TRACE(put_to);
        Load("c310", mode, {0, 0, loaded_at}, {0, 0, 0});
        robot_->UpdateKinematics(MakeKinematics(
            {0, 0, put_to}, projectairsim::Quaternion::Identity(), {0, 0, 0}));
        Fly(5);
        EXPECT_NEAR(Position().z(), -1.012f, 0.01f);
        EXPECT_LT(Velocity().norm(), 0.05f);
      }
}

TEST_F(AirplaneAmongObstacles, GoesOnFromWhereAScriptPutsIt) {
  AddGround(0);
  for (bool has_body : {true, false}) {
    SCOPED_TRACE(has_body);
    Load("c310", "constant", {0, 0, -100}, {50, 0, 0}, 0.0f, has_body);
    Fly(0.03f);

    // In the middle of a step
    const Vector3 place(500, 20, -200);
    body_->ReadRobotData();
    const auto next_kinematics = robot_->GetKinematics();
    robot_->UpdateKinematics(MakeKinematics(
        place, projectairsim::Quaternion::Identity(), {40, 0, 0}));
    EXPECT_FALSE(body_->WriteRobotData(next_kinematics));
    EXPECT_EQ(Position(), place);
    Step();
    EXPECT_LT((Position() - place - Vector3(0.12f, 0, 0)).norm(), 0.002f);
    EXPECT_LT((Velocity() - Vector3(40, 0, 0)).norm(), 0.1f);

    // It stays there but gets another speed
    auto kinematics = robot_->GetKinematics();
    kinematics.twist.linear = Vector3(60, 0, 0);
    robot_->UpdateKinematics(kinematics);
    Step();
    EXPECT_LT((Velocity() - Vector3(60, 0, 0)).norm(), 0.1f);
  }
}

// JSBSim gets the attitude that it was given, whatever its nose points to
TEST_F(AirplaneAmongObstacles, KeepsTheRollThatAScriptGivesIt) {
  AddGround(0);
  Load("c310", "constant", {0, 0, -500}, {0, 0, 0});
  Step();
  for (float pitch : {-1.5707963f, 0.5f, 1.5707963f})
    for (float yaw : {0.0f, 0.7f, 2.0f, -2.5f}) {
      const projectairsim::Quaternion attitude(
          projectairsim::AngleAxis(yaw, Vector3::UnitZ()) *
          projectairsim::AngleAxis(pitch, Vector3::UnitY()) *
          projectairsim::AngleAxis(0.3f, Vector3::UnitX()));
      robot_->UpdateKinematics(
          MakeKinematics({0, 0, -500}, attitude, {0, 0, 0}));
      Step();
      // Project AirSim itself keeps the pitch 0.1 degrees away from 90
      EXPECT_LT(
          robot_->GetKinematics().pose.orientation.angularDistance(attitude),
          0.002f)
          << pitch << " " << yaw;
    }
}

// The earth of JSBSim is round, but the world around the airplane is flat
TEST_F(AirplaneAmongObstacles, StandsOnTheGroundFarAway) {
  AddGround(0);
  for (const std::string mode : {"constant", "terrain"})
    for (bool has_body : {true, false}) {
      SCOPED_TRACE(mode);
      SCOPED_TRACE(has_body);
      Load("c310", mode, {0, 0, -1.2f}, {0, 0, 0}, 0.0f, has_body);
      Fly(3);
      const float height = Position().z();

      robot_->UpdateKinematics(MakeKinematics(
          {8000, 0, -1.2f}, projectairsim::Quaternion::Identity(), {0, 0, 0}));
      Fly(3);
      EXPECT_NEAR(Position().z(), height, 0.01f);
      EXPECT_NEAR(Position().x(), 8000.0f, 1.0f);
      EXPECT_LT(Velocity().norm(), 0.05f);
    }
}

TEST_F(AirplaneAmongObstacles, FliesOnAfterASteepTurnIntoAValley) {
  AddBox("Hill", {-20, -20, 0}, {20, 20, 300});
  AddBox("Valley", {20, -9000, 200}, {9000, 9000, 300});
  Load("c310", "constant", {0, 0, -30}, {60, 0, 12}, 1.4f);
  // On its side, the wheels do not hold it at the height of the hill. Below
  // that it levels out.
  float roll = 1.4f, hardest = 0.0f;
  bool is_low = false;
  for (int i = 0; i < 1500; ++i) {
    is_low = is_low || Position().z() > 5.0f;
    robot_->GetJSBSimModel()->SetPropertyValue(
        "fcs/aileron-cmd-norm",
        std::clamp(2.0f * ((is_low ? 0.0f : 1.4f) - roll), -1.0f, 1.0f));
    const Vector3 last = Velocity();
    Step();
    hardest = std::max(hardest, (Velocity() - last).norm());
    roll = projectairsim::TransformUtils::ToRPY(
               robot_->GetKinematics().pose.orientation)
               .x();
  }
  EXPECT_TRUE(is_low);
  EXPECT_LT(std::abs(roll), 0.5f);
  EXPECT_LT(hardest, 0.3f);  // 10 g
}

TEST_F(AirplaneAmongObstacles, LandsOnAGroundThatComesLater) {
  Load("c310", "terrain", {0, 0, 0}, {45, 0, 0});
  Step();
  AddGround(12);
  Fly(18);
  EXPECT_NEAR(Position().z(), 12.0f - 1.02f, 0.05f);
}

// Slides on its back, so all of it comes from the contacts
TEST_F(AirplaneAmongObstacles, MovesFarAwayAsItsSpeedTells) {
  AddBox("Ground", {-9e4, -9e4, 0}, {9e4, 9e4, 10});
  Load("c310", "constant", {0, 0, -2}, {0, 0, 0}, 3.1f);
  robot_->UpdateKinematics(MakeKinematics(
      {30000, 0, -2},
      projectairsim::TransformUtils::ToQuaternion(3.1f, 0.0f, 1.57f),
      {0, 15, 0}));
  Vector3d way(30000, 0, 0);
  for (int i = 0; i < 4000; ++i) {
    Step();
    way += 0.003 * Velocity().cast<double>();
  }
  EXPECT_NEAR(Position().x(), way.x(), 0.1);
  EXPECT_NEAR(Position().y(), way.y(), 0.1);
  EXPECT_GT(Position().y(), 10.0f);
}

TEST_F(AirplaneAmongObstacles, StandsWhereverAScriptPutsItLater) {
  AddBox("Start", {-300, -300, 0}, {300, 300, 300});
  AddBox("Valley", {1000, -300, 100}, {2000, 300, 300});
  AddBox("Hill", {3000, -300, -20}, {4000, 300, 300});
  for (const char* ground_mode : {"constant", "terrain"}) {
    Load("c310", ground_mode, {0, 0, -1.2f}, {0, 0, 0});
    Fly(3);
    for (const Vector3& place :
         {Vector3(1500, 0, 100), Vector3(3500, 0, -20), Vector3(0, 0, 0)}) {
      robot_->UpdateKinematics(
          MakeKinematics(place - Vector3(0, 0, 1.2f),
                         projectairsim::Quaternion::Identity(), {0, 0, 0}));
      Fly(3);
      EXPECT_NEAR(Position().z(), place.z() - 1.012f, 0.01f)
          << ground_mode << " " << place.x();
    }
  }
}

// For example before all tiles of a map are there, or beyond their end
TEST_F(AirplaneAmongObstacles, FliesOnWhereNothingIsBelow) {
  AddBox("Hill", {-300, -300, -20}, {300, 300, 0});
  for (const char* ground_mode : {"constant", "terrain"})
    for (float height : {-15.0f, 50.0f})  // above and below the scene's origin
      for (bool starts_there : {false, true}) {
        SCOPED_TRACE(ground_mode);
        SCOPED_TRACE(height);
        SCOPED_TRACE(starts_there);
        const Vector3 place(1000, 0, height), velocity(60, 0, 0);
        Load("c310", ground_mode, starts_there ? place : Vector3(0, 0, -21.2f),
             starts_there ? velocity : Vector3(0, 0, 0));
        Step();
        if (!starts_there) {
          robot_->UpdateKinematics(MakeKinematics(
              place, projectairsim::Quaternion::Identity(), velocity));
        }
        Fly(0.3);
        EXPECT_LT((Velocity() - velocity).norm(), 3.0f);
      }
}

TEST_F(AirplaneAmongObstacles, StandsOnARoof) {
  AddGround(0);
  AddBox("Roof", {-20, -20, -30}, {20, 20, -29});
  Load("c310", "terrain", {0, 0, -31.3f}, {0, 0, 0});
  Fly(4);
  EXPECT_GT(Position().z(), -31.2f);
  EXPECT_LT(Position().z(), -30.5f);
  EXPECT_LT(Velocity().norm(), 0.05f);
}

// All wheels are in the ground a little, even those above its centre of gravity
TEST_F(AirplaneAmongObstacles, LandsWithAllWheelsOnASteepSlope) {
  const float slope = 30.0f * static_cast<float>(M_PI) / 180.0f;
  const Vector3 up(-std::sin(slope), 0, -std::cos(slope));
  std::vector<Vector3d> corners;
  for (float x : {-900.0f, 900.0f})
    for (float y : {-900.0f, 900.0f})
      for (float depth : {0.0f, 10.0f})
        corners.push_back(
            (Vector3(x * std::cos(slope), y, -x * std::sin(slope)) - depth * up)
                .cast<double>());
  obstacles_.Add("Slope", corners);
  Load("c310", "terrain", 1.2f * up, {0, 0, 0}, 0, true, slope);
  for (int i = 0; i < 1000; ++i) {
    Step();
    for (const Vector3& point : GetContactPoints(true))
      ASSERT_GT(point.dot(up), -0.3f) << i;
  }
}

// Its tail wheel is higher than the others, but the bridge is higher than that
TEST_F(AirplaneAmongObstacles, FliesBelowABridge) {
  AddGround(0);
  AddBox("Bridge", {2, -300, -30.1}, {8, 300, -30});
  Load("J3Cub", "terrain", {0, 0, -29.1f}, {40, 0, 0});
  while (Position().x() < 10.0f) {
    Step();
    ASSERT_LT(std::abs(Velocity().z()), 3.0f) << Position().transpose();
  }
  EXPECT_TRUE(robot_->DrainStepEvents().empty());
}

// Whoever has switched off its collisions still wants it to stand
TEST_F(AirplaneAmongObstacles, StandsOnWhatAreNoWheels) {
  AddGround(0);
  Load("quadrotor_x", "terrain", {0, 0, -1}, {0, 0, 0}, 0.0f, false);
  Fly(3);
  EXPECT_NEAR(Position().z(), -0.32f, 0.05f);
}

// Of these, some places are higher than the centre of gravity, and on a slope
// they can get into the ground first
TEST_F(AirplaneAmongObstacles, StaysAboveASlopeWithoutItsOwnCollisions) {
  for (const auto& [model, slope] : std::map<std::string, float>{
           {"quadrotor_x", 0.2f}, {"J3Cub", 0.3f}, {"c172p", 1.0f}}) {
    SCOPED_TRACE(model);
    const Vector3 up = Vector3(0, -slope, -1).normalized();
    std::vector<Vector3d> corners;
    for (float x : {-900.0f, 900.0f})
      for (float y : {-900.0f, 900.0f})
        for (float depth : {0.0f, 10.0f})
          corners.push_back(
              (Vector3(x, y, -y * slope) - depth * up).cast<double>());
    obstacles_.Clear();
    obstacles_.Add("Slope", corners);
    Load(model, "terrain", {0, 0, -5}, {5, 0, 0}, 0.0f, false);
    for (int i = 0; i < 3000; ++i) {
      Step();
      ASSERT_GT(Position().dot(up), -1.0f) << i;
    }
  }
}

// It lies lower than the origin of the scene. There is nothing in the gaps
// between its slabs, and nothing beyond its end.
TEST_F(AirplaneAmongObstacles, RollsOverTheJointsOfALowRunway) {
  for (int i = 0; i < 12; ++i)
    AddBox("Slab", {5.0 * i - 10, -50, 5}, {5.0 * i - 5.05, 50, 6});
  for (bool has_body : {true, false}) {
    SCOPED_TRACE(has_body);
    Load("c310", "terrain", {0, 0, 3.98f}, {15, 0, 0}, 0.0f, has_body);
    float highest = 5.0f;
    while (Position().x() < 60.0f) {
      Step();
      highest = std::min(highest, Position().z());
      ASSERT_LT(Velocity().norm(), 20.0f) << Position().x();
    }
    EXPECT_GT(highest, 3.9f);
    EXPECT_GT(Position().z(), 4.5f) << "Should fall where the runway ends";
  }
}

// Its top is lower than the airplane, but far too high for a wheel
TEST_F(AirplaneAmongObstacles, DoesNotRollOntoAHighStep) {
  AddGround(0);
  AddBox("Step", {10, -50, -0.7}, {60, 50, 0});
  for (const std::string model : {"c310", "c172p", "737"}) {
    SCOPED_TRACE(model);
    Load(model, "terrain", {-10, 0, model == "c172p" ? -1.33f : -1.1f},
         {8, 0, 0});
    float highest = Position().z();
    for (int i = 0; i < 3000; ++i) {
      Step();
      highest = std::min(highest, Position().z());
    }
    EXPECT_LT(Position().x(), 10.0f);
    EXPECT_GT(highest, -1.6f);
  }
}

// The X8 has no places with which JSBSim lets it touch the ground
TEST_F(AirplaneAmongObstacles, LandsWithoutWheels) {
  AddGround(-1);
  Load("x8", "constant", {0, 0, -3}, {15, 0, 0}, 0.3f);
  Fly(10);
  EXPECT_NEAR(Position().z(), -1.021f, 0.002f) << "Its body is 4 cm high";
  const auto& kinematics = robot_->GetKinematics();
  EXPECT_TRUE(Velocity().isZero(0.0f));
  EXPECT_NEAR(
      projectairsim::TransformUtils::ToRPY(kinematics.pose.orientation).x(),
      0.0f, 0.01f)
      << "Should lie on its wing";
  EXPECT_GT(Position().x(), 5.0f);
}

// That moves its centre of gravity by 6 cm
TEST_F(AirplaneAmongObstacles, LandsOnItsBellyWithoutFuel) {
  AddGround(0);
  Load("c310", "terrain", {0, 0, -0.5f}, {0, 0, 0});
  Step();
  const auto airplane = robot_->GetJSBSimModel();
  for (int tank = 0; tank < 4; ++tank)
    airplane->SetPropertyValue(
        "propulsion/tank[" + std::to_string(tank) + "]/contents-lbs", 0.0);
  airplane->SetPropertyValue("gear/gear-cmd-norm", 0.0);
  airplane->SetPropertyValue("gear/gear-pos-norm", 0.0);
  Fly(20);
  float lowest = -9.0f;
  for (const auto& point : GetContactPoints(false))
    lowest = std::max(lowest, point.z());
  EXPECT_NEAR(lowest, 0.0f, 0.01f);
}

TEST_F(AirplaneAmongObstacles, ComesToRestOnItsBack) {
  AddGround(0);
  for (const std::string model : {"Rascal110-JSBSim", "c310"}) {
    SCOPED_TRACE(model);
    Load(model, "constant", {0, 0, model == "c310" ? -5.0f : -1.0f}, {2, 0, 0},
         3.1f, true, 0.2f);
    Fly(30);
    EXPECT_TRUE(Velocity().isZero(0.0f)) << Velocity().norm();
  }
}

TEST_F(AirplaneAmongObstacles, ComesToRestIfJSBSimTakesShorterSteps) {
  AddGround(0);
  jsbsim_dt_ = 0.001;
  Load("Rascal110-JSBSim", "constant", {0, 0, -1}, {2, 0, 0}, 3.1f, true, 0.2f);
  Fly(60);
  EXPECT_TRUE(Velocity().isZero(0.0f)) << Velocity().norm();
}

// Only the ground touches it, and that cannot make it hop
TEST_F(AirplaneAmongObstacles, SlidesSidewaysOnItsBackWithoutHopping) {
  AddGround(0);
  Load("c172p", "constant", {0, 0, -30}, {0, 0, 0});
  Step();
  auto kinematics = robot_->GetKinematics();
  kinematics.pose.orientation =
      projectairsim::TransformUtils::ToQuaternion(3.1416f, 0.0f, 1.5708f);
  robot_->UpdateKinematics(kinematics);
  float lowest = -30.0f;
  for (const auto& point : GetContactPoints(false))
    lowest = std::max(lowest, point.z());
  const float start = -30.0f - lowest - 0.05f;
  kinematics.pose.position = {0, 0, start};
  kinematics.twist.linear = {10, 0, 0};
  robot_->UpdateKinematics(kinematics);
  float highest = start;
  for (int i = 0; i < 3000; ++i) {
    Step();
    highest = std::min(highest, Position().z());
  }
  EXPECT_GT(highest, start - 0.01f);
}

// JSBSim holds its wheels, and its tail is as solid as the ground
TEST_F(AirplaneAmongObstacles, StandsStillOnItsWheelsAndItsTail) {
  AddGround(0);
  for (double jsbsim_dt : {0.01, 0.001}) {  // s
    SCOPED_TRACE(jsbsim_dt);
    jsbsim_dt_ = jsbsim_dt;
    Load("c310", "terrain", {0, 0, -1.12f}, {0, 0, 0}, 0.0f, true, 0.17f);
    Fly(20);
    const Vector3 place = Position();
    Fly(20);
    EXPECT_LT((Position() - place).norm(), 1e-4f);
  }
}

// Also when its wheels push at the same time, an accelerometer feels all that
// changes its speed
TEST_F(AirplaneAmongObstacles, TellsWhatSensorsFeel) {
  AddGround(0);
  Load("c310", "constant", {0, 0, -6}, {20, 0, 0}, 0.9f);
  int hits = 0;
  for (int i = 0; i < 1500; ++i) {
    const auto before = robot_->GetKinematics().twist;
    Step();
    const auto& after = robot_->GetKinematics();
    if (after.contact_accels.linear.isZero(0.0f)) continue;
    ++hits;
    const auto told = after.GetTotalAccels();
    const Vector3 change = after.twist.linear - before.linear;
    EXPECT_LT((told.linear * 0.003f - change).norm(), 1e-4f) << i;
    const Vector3 more_spin = after.twist.angular - before.angular;
    EXPECT_LT((told.angular * 0.003f - more_spin).norm(), 1e-4f) << i;
  }
  EXPECT_GT(hits, 20);
}

// Its wheels only give way while it stands on them
TEST_F(AirplaneAmongObstacles, HitsAWallWithItsWheels) {
  AddBox("Wall", {10, -300, -300}, {20, 300, 10});
  // Its nose points up, so they get there first
  Load("c310", "constant", {0, 0, -100}, {20, 0, 0}, 0.0f, true, 1.5f);
  for (int i = 0; i < 500; ++i) {
    Step();
    for (const Vector3& wheel : GetContactPoints(true))
      ASSERT_LT(wheel.x(), 10.01f) << i;
  }
  EXPECT_FALSE(robot_->DrainStepEvents().empty());
}

// What turns it is the push times its distance from the centre of gravity
TEST_F(AirplaneAmongObstacles, TurnsAsItsInertiaTells) {
  AddBox("Post", {20, 3, -300}, {20.02, 3.02, 10});
  Load("c310", "constant", {0, 0, -50}, {60, 0, 0});
  auto before = robot_->GetKinematics();
  while (Velocity().x() > 55.0f) {
    before = robot_->GetKinematics();
    Step();
    ASSERT_LT(Position().x(), 20.0f);
  }
  const auto& after = robot_->GetKinematics();
  const Vector3 push =
      (after.twist.linear - before.twist.linear) / body_->GetMassInv();
  const Vector3 arm = Vector3(20, 3.01f, 0) - before.pose.position;
  const auto turn = after.twist.angular - before.twist.angular;
  const auto momentum =
      robot_->GetJSBSimModel()->GetMassBalance()->GetJ() *
      JSBSim::FGColumnVector3(turn.x(), turn.y(), turn.z());  // slug ft^2/s
  const double expected = arm.x() * push.y() - arm.y() * push.x();
  EXPECT_GT(expected, 1000);
  EXPECT_NEAR(1.3558 * momentum(3), expected, 0.03 * expected);
}

// The other one reaches 5 cm into it when the hit is found, so it moves on by
// that much at once
TEST_F(AirplaneAmongObstacles, IsPushedByAnotherVehicleButNotIntoAWall) {
  body_box_ = "2.0 0.11 0.04";
  for (double wall : {30.0, 1.02}) {
    SCOPED_TRACE(wall);
    AddBox("Wall", {wall, -99, -99}, {wall + 0.01, 99, 0});
    Load("x8", "constant", {0, 0, -50}, {0, 0, 0});
    Step();
    const auto before = robot_->GetKinematics();
    const float mass_inv = robot_->GetCollisionBodyState().properties.mass_inv;
    ASSERT_GT(mass_inv, 0.0f);
    robot_->SetCollisionImpulse({{20.0f / mass_inv, 0, 0},
                                 {0, 0, 0},
                                 {1, 0, 0},
                                 before.pose.position + Vector3(0.05f, 0, 0)});

    Step();
    const auto after = robot_->GetKinematics();
    EXPECT_NEAR(after.GetTotalAccels().linear.x() * 0.003f,
                after.twist.linear.x() - before.twist.linear.x(), 1e-3f)
        << "Its sensors should feel it";
    if (wall < 2.0) {
      EXPECT_LT(Position().x(), 0.02f);
    } else {
      EXPECT_NEAR(Position().x(), 0.05f, 1e-3f);
      EXPECT_NEAR(Velocity().x(), 20.0f, 0.1f);
      Step();
      EXPECT_NEAR(Velocity().x(), 20.0f, 0.3f) << "JSBSim should know it";
    }
  }
}

// As when Unity leaves the play mode
TEST_F(AirplaneAmongObstacles, MayLiveLongerThanTheObstacles) {
  for (const char* ground_mode : {"constant", "terrain"}) {
    Load("c310", ground_mode, {0, 0, -50}, {60, 0, 0});
    auto obstacles = std::make_unique<projectairsim::Obstacles>();
    body_->SetObstacles(obstacles.get(), {});
    Step();
    body_.reset();
    obstacles.reset();
    robot_.reset();  // must not ask the obstacles any more
  }
}

TEST_F(AirplaneAmongObstacles, StopsIfNobodyHasSetAFriction) {
  has_friction_ = false;
  AddGround(-1);
  Load("x8", "constant", {0, 0, -1.1f}, {15, 0, 0});
  Fly(8);
  EXPECT_TRUE(Velocity().isZero(0.0f));
  EXPECT_FALSE(body_->SetObstacles(&obstacles_, {{0, 0, NAN}}));
}

// Neither its wheels nor anything else may throw it back up, whatever it falls
// on
TEST_F(AirplaneAmongObstacles, GainsNothingFromAFall) {
  body_box_ = "1.2 0.2 0.2";
  AddGround(0);
  AddBox("Wall", {4, -5, -15}, {14, 5, 0});
  for (const std::string model : {"Rascal110-JSBSim", "c310", "x8"})
    for (float pitch : {0.0f, 0.3f, -0.3f, 0.7f, -0.7f, 1.4f, -1.4f})
      for (float roll : {0.1f, 1.0f, 2.5f}) {
        SCOPED_TRACE(model);
        SCOPED_TRACE(pitch);
        SCOPED_TRACE(roll);
        Load(model, "constant", {0, 1, -19}, {0, 0, 0}, roll, true, pitch);
        const auto get_energy = [this] {  // J/kg
          const Vector3 spin = robot_->GetKinematics().twist.angular;
          return 0.5 * (Velocity().squaredNorm() +
                        body_->GetMassInv() *
                            spin.dot(body_->GetInertia() * spin)) -
                 9.81 * Position().z();
        };
        double most_won = 0.0;    // in a step
        float most_wrong = 0.0f;  // of what it says about the next step
        for (int i = 0; i < 6000; ++i) {
          const double energy = get_energy();
          const auto before = robot_->GetKinematics();
          Step();
          const auto& after = robot_->GetKinematics();
          most_won = std::max(most_won, get_energy() - energy);
          const bool is_free = after.contact_accels.linear.isZero() &&
                               !after.twist.linear.isZero(0.0f);
          if (!before.contact_accels.linear.isZero() && is_free) {
            const Vector3 accel =
                (after.twist.linear - before.twist.linear) / 0.003f;
            most_wrong =
                std::max(most_wrong, (accel - before.accels.linear).norm() /
                                         (1 + before.accels.linear.norm()));
          }
        }
        EXPECT_LT(most_won, 0.3);
        EXPECT_LT(most_wrong, 0.1f);
        EXPECT_LT(Velocity().norm(), 1e-3f);
      }
}

namespace {

// Wall facing -X, hit at the given offset from the vehicle's position.
projectairsim::CollisionInfo MakeWallCollision(
    const projectairsim::Vector3& position,
    const projectairsim::Vector3& contact_offset) {
  return projectairsim::CollisionInfo(true, {-1.0f, 0.0f, 0.0f},
                                      position + contact_offset, position,
                                      0.0f, 0, "wall", 0);
}

const projectairsim::Vector3 kAirbornePosition(0.0f, 0.0f, -100.0f);

}  // namespace

TEST(JSBSimPhysicsModel, PostCollisionVelocityIsKeptByNextJSBSimStep) {
  auto robot = MakeJSBSimRobot("post_collision_velocity");
  robot.SetStartLanded(false);
  // Yawed and rolled so a frame mix-up in the state sync is visible.
  const auto orientation =
      projectairsim::TransformUtils::ToQuaternion(0.2f, 0.1f, 0.7f);
  robot.UpdateKinematics(
      MakeKinematics(kAirbornePosition, orientation, {10.0f, 0.0f, 0.0f}));
  robot.UpdateEnvironment();  // JSBSim starts from this geo point
  robot.UpdateCollisionInfo(
      MakeWallCollision(kAirbornePosition, {1.0f, 0.0f, 0.0f}));

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  model.StepPhysicsBody(kThreeMsNanos, body);
  const auto bounced = robot.GetKinematics();
  ASSERT_LT(bounced.twist.linear.x(), 0.0f);

  robot.UpdateCollisionInfo(projectairsim::CollisionInfo());
  model.StepPhysicsBody(kThreeMsNanos, body);
  const auto next = robot.GetKinematics();

  // One 3 ms step of gravity and aerodynamics changes velocity by well under
  // 0.5 m/s; reverting to the pre-collision state would change it by > 10 m/s.
  EXPECT_LT((next.twist.linear - bounced.twist.linear).norm(), 0.5f);
  EXPECT_LT((next.twist.angular - bounced.twist.angular).norm(), 0.1f);
  EXPECT_LT(next.pose.position.x(), bounced.pose.position.x());
}

TEST(JSBSimPhysicsModel, WallCollisionRespondsAfterStartingLanded) {
  auto robot = MakeJSBSimRobot("wall_after_start_landed");
  robot.SetStartLanded(true);
  robot.UpdateKinematics(MakeKinematics(
      kAirbornePosition,
      projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f, 0.0f),
      {10.0f, 0.0f, 0.0f}));
  robot.UpdateEnvironment();  // JSBSim starts from this geo point
  robot.UpdateCollisionInfo(
      MakeWallCollision(kAirbornePosition, {1.0f, 0.0f, 0.0f}));

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;
  model.StepPhysicsBody(kThreeMsNanos, body);

  EXPECT_LT(robot.GetKinematics().twist.linear.x(), 0.0f);
}

TEST(JSBSimPhysicsModel, OffCenterCollisionUsesJSBSimMassProperties) {
  auto robot = MakeJSBSimRobot("off_center_collision");
  robot.SetStartLanded(false);
  // Facing +Y and sliding towards +X: the wall hits the nose from the side, so
  // the contact arm differs between world and body frames.
  constexpr float kHalfPi = 1.5707963f;
  robot.UpdateKinematics(MakeKinematics(
      kAirbornePosition,
      projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f, kHalfPi),
      {10.0f, 0.0f, 0.0f}));
  robot.UpdateEnvironment();  // JSBSim starts from this geo point
  robot.UpdateCollisionInfo(
      MakeWallCollision(kAirbornePosition, {0.0f, 5.0f, 0.0f}));

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;
  model.StepPhysicsBody(kThreeMsNanos, body);
  const auto kin = robot.GetKinematics();

  // Normal impulse on the nose towards -X: the nose swings from +Y to -X,
  // a positive yaw rate in NED. The contact point must bounce at
  // restitution * approach speed (0.1 * 10 m/s).
  EXPECT_GT(kin.twist.angular.z(), 0.1f);
  EXPECT_LT(kin.twist.angular.norm(), 5.0f);
  const auto contact_velocity =
      kin.twist.linear +
      projectairsim::PhysicsUtils::TransformVectorToWorldFrame(
          kin.twist.angular.cross(projectairsim::Vector3(5.0f, 0.0f, 0.0f)),
          kin.pose.orientation);
  EXPECT_NEAR(contact_velocity.x(), -1.0f, 0.05f);

  robot.UpdateCollisionInfo(projectairsim::CollisionInfo());
  for (int tick = 0; tick < 100; ++tick) {
    model.StepPhysicsBody(kThreeMsNanos, body);
  }
  EXPECT_FALSE(body->HasDivergedState());
}

TEST(JSBSimPhysicsModel, FrictionDoesNotScaleWithVehicleMass) {
  auto robot = MakeJSBSimRobot("collision_friction");
  robot.SetStartLanded(false);
  robot.UpdateKinematics(MakeKinematics(
      kAirbornePosition,
      projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f, 0.0f),
      {10.0f, 4.0f, 0.0f}));
  robot.UpdateEnvironment();  // JSBSim starts from this geo point
  // Contact at the CG: friction acts on linear velocity only.
  robot.UpdateCollisionInfo(
      MakeWallCollision(kAirbornePosition, {0.0f, 0.0f, 0.0f}));

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;
  model.StepPhysicsBody(kThreeMsNanos, body);

  const auto kin = robot.GetKinematics();
  EXPECT_NEAR(kin.twist.linear.x(), -1.0f, 1e-3f);  // restitution 0.1
  EXPECT_NEAR(kin.twist.linear.y(), 2.0f, 1e-3f);   // friction 0.5
}

TEST(JSBSimPhysicsModel, OnlySteepSurfacesNeedAResponseWhileOnTheGround) {
  // Standing on the ground, so JSBSim's contacts carry the vehicle.
  auto make_grounded_body = [](projectairsim::Robot& robot,
                               projectairsim::JSBSimPhysicsModel& model) {
    const double ground_asl_m = static_cast<double>(
        robot.GetEnvironment().home_geo_point.geo_point.altitude);
    robot.SetCallbackTerrainElevationUpdated(
        [=](double, double) { return ground_asl_m; });
    robot.UpdateKinematics(MakeKinematics(
        {0.0f, 0.0f, -0.32f},
        projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f, 0.0f),
        projectairsim::Vector3::Zero()));
    robot.UpdateEnvironment();
    robot.SetStartLanded(true);
    auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
    for (int tick = 0; tick < 500; ++tick) {
      model.StepPhysicsBody(kThreeMsNanos, body);
    }
    return body;
  };
  auto robot = MakeJSBSimRobot("grounded_slope", "quadrotor_x");
  projectairsim::JSBSimPhysicsModel model;
  auto body = make_grounded_body(robot, model);

  auto is_landing = [&](const projectairsim::Vector3& normal) {
    const auto position = robot.GetKinematics().pose.position;
    robot.UpdateCollisionInfo(projectairsim::CollisionInfo(
        true, normal, position, position, 0.0f, 0, "surface", 0));
    body->ReadRobotData();
    return body->IsLandingCollision();
  };
  EXPECT_TRUE(is_landing({0.0f, 0.0f, -1.0f}));
  EXPECT_TRUE(is_landing({-0.342f, 0.0f, -0.940f}));   // 20 deg slope
  EXPECT_FALSE(is_landing({-0.940f, 0.0f, -0.342f}));  // 70 deg slope
  EXPECT_FALSE(is_landing({-1.0f, 0.0f, 0.0f}));       // wall
}

TEST(JSBSimPhysicsModel, OffCenterCollisionDoesNotHoldVehicleInPlace) {
  auto robot = MakeJSBSimRobot("off_center_persistent_contact");
  robot.SetStartLanded(false);
  robot.UpdateKinematics(MakeKinematics(
      kAirbornePosition,
      projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f, 0.0f),
      {5.0f, 0.0f, 0.0f}));
  robot.UpdateEnvironment();

  auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
  projectairsim::JSBSimPhysicsModel model;

  // The wall hits a wing tip, and Unreal keeps reporting the contact. The mesh
  // is reported 0.2 m higher than the vehicle, as when clamped to the ground.
  const projectairsim::Vector3 mesh_position =
      kAirbornePosition + projectairsim::Vector3(0.0f, 0.0f, -0.2f);
  robot.UpdateCollisionInfo(
      MakeWallCollision(mesh_position, {0.5f, 4.0f, 0.0f}));
  model.StepPhysicsBody(kThreeMsNanos, body);
  const auto hit = robot.GetKinematics();
  EXPECT_NEAR(hit.pose.position.z(), kAirbornePosition.z(), 0.01f);
  ASSERT_GT(std::abs(hit.twist.angular.z()), 0.1f);
  // The CG still moves towards the wall: only the contact point bounced.
  ASSERT_GT(hit.twist.linear.x(), 0.0f);

  for (int tick = 0; tick < 100; ++tick) {
    model.StepPhysicsBody(kThreeMsNanos, body);
  }
  const auto later = robot.GetKinematics();
  const auto yaw_change =
      projectairsim::TransformUtils::ToRPY(later.pose.orientation).z() -
      projectairsim::TransformUtils::ToRPY(hit.pose.orientation).z();
  EXPECT_GT(yaw_change * hit.twist.angular.z(), 0.0f);
  EXPECT_GT(std::abs(yaw_change), 0.05f);
  // Free to fall
  EXPECT_GT(later.twist.linear.z(), 1.0f);
}

TEST(JSBSimPhysicsModel, FlatSurfaceIsLeftToJSBSimOnlyIfItIsItsGround) {
  // Hits a flat surface at the given height while sinking at 5 m/s. Returns
  // the resulting down velocity.
  auto hit_flat_surface = [](const std::string& jsbsim_model, float height) {
    auto robot = MakeJSBSimRobot("flat_surface_" + jsbsim_model, jsbsim_model);
    robot.SetStartLanded(false);
    const projectairsim::Vector3 position(0.0f, 0.0f, -height - 0.1f);
    robot.UpdateKinematics(MakeKinematics(
        position, projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f, 0.0f),
        {0.0f, 0.0f, 5.0f}));
    robot.UpdateEnvironment();
    robot.UpdateCollisionInfo(projectairsim::CollisionInfo(
        true, {0.0f, 0.0f, -1.0f}, {0.0f, 0.0f, -height}, position, 0.0f, 0,
        "surface", 0));
    auto body = std::make_shared<projectairsim::JSBSimPhysicsBody>(robot);
    projectairsim::JSBSimPhysicsModel model;
    model.StepPhysicsBody(kThreeMsNanos, body);
    return robot.GetKinematics().twist.linear.z();
  };
  // x8 has no contacts, quadrotor_x stands on them
  EXPECT_LT(hit_flat_surface("x8", 0.0f), 0.0f);
  EXPECT_LT(hit_flat_surface("quadrotor_x", 20.0f), 0.0f);  // a roof
  EXPECT_GT(hit_flat_surface("quadrotor_x", 0.0f), 0.0f);
}

namespace {

// Two vehicles in mid-air, stepped by their own physics
struct VehiclePair {
  VehiclePair(bool second_is_jsbsim, const projectairsim::Vector3& velocity_1,
              const projectairsim::Vector3& velocity_2)
      : first(MakeRobot("first", true, position_1, velocity_1)),
        second(MakeRobot("second", second_is_jsbsim, position_2, velocity_2)),
        jsbsim_1(std::make_shared<projectairsim::JSBSimPhysicsBody>(first)) {
    if (second_is_jsbsim) {
      jsbsim_2 = std::make_shared<projectairsim::JSBSimPhysicsBody>(second);
    } else {
      fast_2 = std::make_shared<projectairsim::FastPhysicsBody>(second);
    }
    Step();
  }

  static projectairsim::Robot MakeRobot(
      const std::string& id, bool is_jsbsim,
      const projectairsim::Vector3& position,
      const projectairsim::Vector3& velocity) {
    auto robot =
        projectairsim::Scene::MakeRobot(id, GetProjectAirSimPluginPath());
    auto config = MakeJSBSimRobotConfig("x8");
    if (!is_jsbsim) config["physics-type"] = "fast-physics";
    projectairsim::Scene::LoadRobot(robot, config);
    robot.SetStartLanded(false);
    robot.UpdateKinematics(MakeKinematics(
        position, projectairsim::TransformUtils::ToQuaternion(0.0f, 0.0f, 0.0f),
        velocity));
    robot.UpdateEnvironment();
    return robot;
  }

  void Step() {
    jsbsim_model.StepPhysicsBody(kThreeMsNanos, jsbsim_1);
    if (jsbsim_2) jsbsim_model.StepPhysicsBody(kThreeMsNanos, jsbsim_2);
    if (fast_2) fast_model.StepPhysicsBody(kThreeMsNanos, fast_2);
  }

  // The first vehicle runs into the back or front of the second one, off center
  void Hit() {
    projectairsim::ExchangeCollisionImpulse(
        first, second, {-1.0f, 0.0f, 0.0f}, {0.5f, 0.03f, -100.0f}, position_1,
        position_2);
  }

  projectairsim::Vector3 GetVelocity(const projectairsim::Robot& robot) const {
    return robot.GetKinematics().twist.linear;
  }

  projectairsim::Vector3 GetMomentum() const {
    projectairsim::Vector3 momentum = projectairsim::Vector3::Zero();
    for (const auto* robot : {&first, &second}) {
      const auto state = robot->GetCollisionBodyState();
      momentum += state.kinematics.twist.linear / state.properties.mass_inv;
    }
    return momentum;
  }

  const projectairsim::Vector3 position_1{0.0f, 0.0f, -100.0f};
  const projectairsim::Vector3 position_2{1.0f, 0.0f, -100.0f};
  projectairsim::Robot first;
  projectairsim::Robot second;
  std::shared_ptr<projectairsim::JSBSimPhysicsBody> jsbsim_1;
  std::shared_ptr<projectairsim::JSBSimPhysicsBody> jsbsim_2;
  std::shared_ptr<projectairsim::FastPhysicsBody> fast_2;
  projectairsim::JSBSimPhysicsModel jsbsim_model;
  projectairsim::FastPhysicsModel fast_model;
};

}  // namespace

TEST(VehicleCollision, HitPushesTheOtherVehicleAndKeepsMomentum) {
  for (const bool second_is_jsbsim : {true, false}) {
    SCOPED_TRACE(second_is_jsbsim ? "JSBSim" : "FastPhysics");
    // Rear-end: 20 m/s into 10 m/s
    VehiclePair pair(second_is_jsbsim, {20.0f, 0.0f, 0.0f},
                     {10.0f, 0.0f, 0.0f});
    ASSERT_TRUE(
        projectairsim::CanExchangeCollisionImpulse(pair.first, pair.second));
    const float momentum = pair.GetMomentum().x();
    pair.Hit();
    pair.Step();
    EXPECT_LT(pair.GetVelocity(pair.first).x(), 19.0f);
    EXPECT_GT(pair.GetVelocity(pair.second).x(), 11.0f);
    EXPECT_NEAR(pair.GetMomentum().x(), momentum, 0.01f * momentum);

    // JSBSim continues from the new velocity
    const float velocity = pair.GetVelocity(pair.first).x();
    pair.Step();
    EXPECT_NEAR(pair.GetVelocity(pair.first).x(), velocity, 0.3f);
  }
}

// A script resets both after a crash, before the next step
TEST(VehicleCollision, HitDoesNotPullAVehicleBackThatAScriptHasMoved) {
  for (const bool second_is_jsbsim : {true, false}) {
    SCOPED_TRACE(second_is_jsbsim ? "JSBSim" : "FastPhysics");
    VehiclePair pair(second_is_jsbsim, {20.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
    pair.Hit();
    ASSERT_TRUE(pair.second.GetCollisionImpulse().has_value());

    const projectairsim::Vector3 start(-100.0f, 0.0f, -100.0f);
    pair.second.UpdateKinematics(
        MakeKinematics(start, projectairsim::Quaternion::Identity(),
                       projectairsim::Vector3::Zero()));
    pair.Step();
    const auto kinematics = pair.second.GetKinematics();
    EXPECT_LT((kinematics.pose.position - start).norm(), 0.01f);
    EXPECT_LT(kinematics.twist.linear.norm(), 0.1f);
    EXPECT_LT(pair.GetVelocity(pair.first).x(), 19.0f)
        << "The other one was still hit";
  }
}

TEST(VehicleCollision, StationaryVehicleIsPushedAway) {
  VehiclePair pair(false, {15.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
  pair.Hit();
  pair.Step();
  EXPECT_GT(pair.GetVelocity(pair.second).x(), 5.0f);
}

TEST(VehicleCollision, HitAddsNoEnergy) {
  VehiclePair pair(false, {10.0f, 5.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
  projectairsim::Robot* const robots[] = {&pair.first, &pair.second};
  // The energy of both, after the hit if there was one
  const auto get_energy = [&robots]() {
    float energy = 0.0f;
    for (const auto* robot : robots) {
      const auto state = robot->GetCollisionBodyState();
      auto kinematics = state.kinematics;
      const auto impulse = robot->GetCollisionImpulse();
      if (impulse)
        projectairsim::ApplyCollisionImpulse(*impulse, state.properties,
                                             kinematics);
      const auto& spin = kinematics.twist.angular;
      const projectairsim::Vector3 momentum =
          state.properties.inertia_inv.inverse() * spin;
      energy += 0.5f * (kinematics.twist.linear.squaredNorm() /
                            state.properties.mass_inv +
                        spin.dot(momentum));
    }
    return energy;
  };

  for (float restitution : {0.1f, 0.9f, 1.0f}) {
    for (float friction : {0.0f, 0.5f, 1.0f}) {
      for (float y : {-0.5f, 0.0f, 0.5f}) {
        for (float z : {-0.2f, 0.0f, 0.2f}) {
          SCOPED_TRACE(::testing::Message() << restitution << " " << friction
                                            << " " << y << " " << z);
          for (auto* robot : robots) {
            auto properties = robot->GetCollisionBodyState().properties;
            properties.restitution = restitution;
            properties.friction = friction;
            robot->SetCollisionBodyProperties(properties);
            robot->ClearCollisionImpulse();
          }
          const float before = get_energy();
          projectairsim::ExchangeCollisionImpulse(
              pair.first, pair.second, {-1.0f, 0.0f, 0.0f},
              {0.5f, y, -100.0f + z}, pair.position_1, pair.position_2);
          const auto impulse = pair.first.GetCollisionImpulse();
          ASSERT_TRUE(impulse.has_value());
          EXPECT_LT(get_energy(), before * 1.0001f);
          if (friction == 0.0f)
            EXPECT_EQ(impulse->impulse.y(), 0.0f);
          else
            EXPECT_NE(impulse->impulse.y(), 0.0f);
        }
      }
    }
  }
}

TEST(VehicleCollision, RepeatedReportsApplyOneImpulse) {
  VehiclePair pair(true, {15.0f, 0.0f, 0.0f}, {-15.0f, 0.0f, 0.0f});
  pair.Hit();
  const auto impulse = pair.first.GetCollisionImpulse();
  ASSERT_TRUE(impulse.has_value());
  projectairsim::ExchangeCollisionImpulse(  // still pending
      pair.first, pair.second, {-1.0f, 0.0f, 0.0f}, {0.5f, -0.3f, -100.0f},
      pair.position_1, pair.position_2);
  EXPECT_EQ(pair.first.GetCollisionImpulse()->impulse, impulse->impulse);
  pair.Step();
  EXPECT_FALSE(pair.first.GetCollisionImpulse().has_value());
  EXPECT_FALSE(pair.second.GetCollisionImpulse().has_value());

  pair.Hit();  // already separating
  EXPECT_FALSE(pair.first.GetCollisionImpulse().has_value());
}

TEST(VehicleCollision, VehicleHitIsNotAlsoAHitWithAFixedObject) {
  VehiclePair pair(false, {15.0f, 0.0f, 0.0f}, {15.0f, 0.0f, 0.0f});
  for (auto* robot : {&pair.first, &pair.second}) {
    auto info = MakeWallCollision(robot->GetKinematics().pose.position,
                                  {0.5f, 0.0f, 0.0f});
    info.exchanges_momentum = true;
    robot->UpdateCollisionInfo(info);
  }
  pair.Step();
  EXPECT_GT(pair.GetVelocity(pair.first).x(), 14.0f) << "JSBSim";
  EXPECT_GT(pair.GetVelocity(pair.second).x(), 14.0f) << "FastPhysics";
}

TEST(VehicleCollision, SensorsFeelTheHit) {
  for (const bool second_is_jsbsim : {true, false}) {
    SCOPED_TRACE(second_is_jsbsim ? "JSBSim" : "FastPhysics");
    VehiclePair pair(second_is_jsbsim, {20.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
    const auto before = pair.second.GetKinematics().twist;
    pair.Hit();
    pair.Step();
    const auto after = pair.second.GetKinematics();
    const auto told = after.GetTotalAccels();
    const projectairsim::Vector3 speed = after.twist.linear - before.linear;
    const projectairsim::Vector3 spin = after.twist.angular - before.angular;
    EXPECT_GT(speed.norm(), 5.0f);
    EXPECT_GT(spin.norm(), 0.1f);
    EXPECT_LT((told.linear * 0.003f - speed).norm(), 0.02f * speed.norm());
    EXPECT_LT((told.angular * 0.003f - spin).norm(), 0.02f * spin.norm());
  }
}

TEST(VehicleCollision, HitMovesALandedVehicle) {
  auto robot = VehiclePair::MakeRobot("landed", false, {0.0f, 0.0f, 0.0f},
                                      {0.0f, 0.0f, 0.0f});
  robot.SetStartLanded(true);
  auto body = std::make_shared<projectairsim::FastPhysicsBody>(robot);
  projectairsim::FastPhysicsModel model;
  model.StepPhysicsBody(kThreeMsNanos, body);
  ASSERT_TRUE(robot.GetKinematics().twist.linear.isZero(0.0f));

  const float mass_inv = robot.GetCollisionBodyState().properties.mass_inv;
  robot.SetCollisionImpulse({{5.0f / mass_inv, 0.0f, 0.0f},
                             {0.0f, 0.0f, 0.0f},
                             {1.0f, 0.0f, 0.0f},
                             robot.GetKinematics().pose.position});
  for (int tick = 0; tick < 10; ++tick)
    model.StepPhysicsBody(kThreeMsNanos, body);
  EXPECT_NEAR(robot.GetKinematics().twist.linear.x(), 5.0f, 0.2f);
}

// Also where rubbing past each other turns both of them away from the contact
TEST(VehicleCollision, VehiclesNeverPullEachOther) {
  const projectairsim::Vector3 normal(-1.0f, 0.0f, 0.0f);
  for (float side : {-1.0f, -0.3f, 0.3f, 1.0f}) {
    SCOPED_TRACE(side);
    VehiclePair pair(false, {2.0f, 20.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
    projectairsim::ExchangeCollisionImpulse(pair.first, pair.second, normal,
                                            {0.5f, side, -100.0f},
                                            pair.position_1, pair.position_2);
    const auto impulse = pair.first.GetCollisionImpulse();
    ASSERT_TRUE(impulse.has_value());
    EXPECT_GT(impulse->impulse.dot(normal), 0.0f);
  }
}
