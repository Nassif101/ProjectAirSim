// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for JSBSim physics.

#include <random>
#include <string>

#include "FGFDMExec.h"
#include "core_sim/actor/robot.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/physics_common_utils.hpp"
#include "core_sim/service_manager.hpp"
#include "core_sim/transforms/transform_utils.hpp"
#include "gtest/gtest.h"
#include "jsbsim_physics.hpp"
#include "json.hpp"
#include "models/FGAccelerations.h"
#include "models/FGGroundReactions.h"
#include "models/FGLGear.h"
#include "obstacles.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"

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
  const auto* accelerations = robot.GetJSBSimModel()->GetAccelerations();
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
    // Far from the equator, up and away from the centre of the earth are not
    // the same
    robot_ = std::make_unique<projectairsim::Robot>(
        projectairsim::Scene::MakeRobotAtHome(
            "Plane", GetProjectAirSimPluginPath(),
            projectairsim::GeoPoint(47.641468, -122.140165, 122.0f)));
    auto config = MakeJSBSimRobotConfig(model, ground_mode);
    if (model == "Rascal110-JSBSim") {  // brings its own engine and systems
      config["jsbsim-aircraft-path"] = ".";
      config["jsbsim-engine-path"] = model + "/Engines";
      config["jsbsim-systems-path"] = model + "/Systems";
    }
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
    body_ = std::make_shared<projectairsim::JSBSimPhysicsBody>(*robot_);
    if (has_body)
      body_->SetObstacles(&obstacles_, {});
    else
      body_->SetGround(&obstacles_);
    projectairsim::SimClock::Get(clock_ = std::make_shared<Clock>());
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

TEST_F(AirplaneAmongObstacles, StandsOnARoof) {
  AddGround(0);
  AddBox("Roof", {-20, -20, -30}, {20, 20, -29});
  Load("c310", "terrain", {0, 0, -31.3f}, {0, 0, 0});
  Fly(4);
  EXPECT_GT(Position().z(), -31.2f);
  EXPECT_LT(Position().z(), -30.5f);
  EXPECT_LT(Velocity().norm(), 0.05f);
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
