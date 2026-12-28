// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for Env Actor class

#include <cmath>
#include <memory>

#include "core_sim/actor/env_actor.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/error.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/service_manager.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"

using json = nlohmann::json;

namespace microsoft {
namespace projectairsim {

class Scene {
 public:
  static EnvActor MakeEnvActor(const std::string& id) {
    Transform origin = {{1, 3, 4}, {1, 0, 0, 0}};
    auto callback = [](const std::string& component, LogLevel level,
                       const std::string& message) {};
    Logger logger(callback);
    return EnvActor(id, origin, logger, TopicManager(logger), "",
                    ServiceManager(logger), StateManager(logger));
  }

  static void LoadEnvActor(EnvActor& env_actor, ConfigJson config_json) {
    env_actor.Load(config_json);
  }

  static std::shared_ptr<Trajectory> GetTrajectoryPtr(EnvActor& env_actor) {
    return env_actor.GetTrajectoryPtr();
  }

  static json GetScript(std::string is_looping) {
    std::string script =
        R"({
        "script": {
            "loop":)" +
        is_looping + R"(,
            "trajectory": {
            "name": "test",
            "time_sec": [1, 3, 6, 9, 12],
            "pose_x": [3, 5, 8, 14, 20],
            "pose_y": [0, 7, 10, 15, 20],
            "pose_z": [-15, -14, -10, -7, -4],
            "pose_roll": [0, 0, 0, 0, 0],
            "pose_pitch": [0, 0, 0, 0, 0],
            "pose_yaw": [0, 0, 0, 0, 0],
            "velocity_linear_x": [1, 2, 3, 4, 5],
            "velocity_linear_y": [10, 11, 12, 13, 16],
            "velocity_linear_z": [3, 5, 6, 8, 9]
            }
            }
        })";

    json json;
    std::stringstream(script) >> json;

    return json;
  }
};

namespace projectairsim = microsoft::projectairsim;

TEST(EnvActor, Constructor) {
  // General description:
  // Verifies constructor for EnvActor.
  // Arrange: prepare context for `EXPECT_FALSE(projectairsim::Scene::MakeEnvActor("abc").IsLoaded());`.
  // Act: run `EXPECT_FALSE(projectairsim::Scene::MakeEnvActor("abc").IsLoaded());`.
  // Assert: check result from `EXPECT_FALSE(projectairsim::Scene::MakeEnvActor("abc").IsLoaded());`.
  EXPECT_FALSE(projectairsim::Scene::MakeEnvActor("abc").IsLoaded());
}

TEST(EnvActor, LoadEnvActor) {
  // General description:
  // Verifies load env actor for EnvActor.
  // Arrange: prepare context for `json json = "{ }"_json;`.
  json json = "{ }"_json;
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  // Act: run `projectairsim::Scene::LoadEnvActor(env_actor, json);`.
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  // Assert: check result from `EXPECT_EQ(projectairsim::Scene::GetTrajectoryPtr(env_actor), nullptr);`.
  EXPECT_EQ(projectairsim::Scene::GetTrajectoryPtr(env_actor), nullptr);
}

TEST(EnvActor, IsLoaded) {
  // General description:
  // Verifies is loaded for EnvActor.
  // Arrange: prepare context for `json json = "{ }"_json;`.
  json json = "{ }"_json;
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  // Act: run `projectairsim::Scene::LoadEnvActor(env_actor, json);`.
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  // Assert: check result from `EXPECT_TRUE(env_actor.IsLoaded());`.
  EXPECT_TRUE(env_actor.IsLoaded());
}

TEST(EnvActor, GetID) {
  // General description:
  // Verifies get id for EnvActor.
  // Arrange: prepare context for `json json = "{ }"_json;`.
  json json = "{ }"_json;
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  // Act: run `projectairsim::Scene::LoadEnvActor(env_actor, json);`.
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  // Assert: check result from `EXPECT_EQ(env_actor.GetID(), "a");`.
  EXPECT_EQ(env_actor.GetID(), "a");
}

TEST(EnvActor, GetType) {
  // General description:
  // Verifies get type for EnvActor.
  // Arrange: prepare context for `json json = "{ }"_json;`.
  json json = "{ }"_json;
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  // Act: run `projectairsim::Scene::LoadEnvActor(env_actor, json);`.
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  // Assert: check result from `EXPECT_EQ(env_actor.GetType(), projectairsim::ActorType::kEnvActor);`.
  EXPECT_EQ(env_actor.GetType(), projectairsim::ActorType::kEnvActor);
}

TEST(EnvActor, GetLinks) {
  // General description:
  // Verifies get links for EnvActor.
  // Arrange: prepare context for `json json =`.
  json json =
      R"({
            "links":[
            {
                "name":"link1",
                "visual":{
                "geometry":{
                    "type":"unreal_mesh",
                    "name":"Link1"
                }
                }
            },
            {
                "name":"link2",
                "visual":{
                "geometry":{
                    "type":"unreal_mesh",
                    "name":"Link2"
                }
                }
            }
            ]
            })"_json;

  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  // Act: run `projectairsim::Scene::LoadEnvActor(env_actor, json);`.
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  // Assert: check result from `EXPECT_EQ(env_actor.GetLinks().size(), 2);`.
  EXPECT_EQ(env_actor.GetLinks().size(), 2);
}

TEST(EnvActor, SetTrajectory) {
  // General description:
  // Verifies set trajectory for EnvActor.
  // Arrange: prepare context for `auto json = projectairsim::Scene::GetScript("true");`.
  auto json = projectairsim::Scene::GetScript("true");
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  // Act: run `projectairsim::Scene::LoadEnvActor(env_actor, json);`.
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  // Assert: check result from `EXPECT_NE(projectairsim::Scene::GetTrajectoryPtr(env_actor), nullptr);`.
  EXPECT_NE(projectairsim::Scene::GetTrajectoryPtr(env_actor), nullptr);
}

TEST(EnvActor, GetKinematics) {
  // General description:
  // Verifies get kinematics for EnvActor.
  // Arrange: prepare context for `auto json = projectairsim::Scene::GetScript("true");`.
  auto json = projectairsim::Scene::GetScript("true");
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  TimeSec curr_time = 3;
  // Act: run `env_actor.UpdateKinematics(curr_time);`.
  env_actor.UpdateKinematics(curr_time);
  // Assert: check result from `EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(5, 7, -14));`.
  EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(5, 7, -14));
  EXPECT_EQ(env_actor.GetKinematics().twist.linear, Vector3(2, 11, 5));
}

TEST(EnvActor, GetKinematicsBetweenWaypoints) {
  // General description:
  // Verifies get kinematics between waypoints for EnvActor.
  // Arrange: prepare context for `auto json = projectairsim::Scene::GetScript("true");`.
  auto json = projectairsim::Scene::GetScript("true");
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  TimeSec curr_time = 7;
  // Act: run `env_actor.UpdateKinematics(curr_time);`.
  env_actor.UpdateKinematics(curr_time);
  // Assert: check result from `EXPECT_EQ(env_actor.GetKinematics().pose.position,`.
  EXPECT_EQ(env_actor.GetKinematics().pose.position,
            Vector3(10, 11.666667, -9));
  EXPECT_EQ(env_actor.GetKinematics().twist.linear,
            Vector3(3.3333333, 12.333333, 6.6666665));
}

TEST(EnvActor, GetKinematicsBeforeStart) {
  // General description:
  // Verifies get kinematics before start for EnvActor.
  // Arrange: prepare context for `auto json = projectairsim::Scene::GetScript("true");`.
  auto json = projectairsim::Scene::GetScript("true");
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  TimeSec curr_time = 0.5;
  // Act: run `env_actor.UpdateKinematics(curr_time);`.
  env_actor.UpdateKinematics(curr_time);
  // Assert: check result from `EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(1, 3, 4));`.
  EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(1, 3, 4));
}

TEST(EnvActor, GetKinematicsAtFirstWayPoint) {
  // General description:
  // Verifies get kinematics at first way point for EnvActor.
  // Arrange: prepare context for `auto json = projectairsim::Scene::GetScript("true");`.
  auto json = projectairsim::Scene::GetScript("true");
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  TimeSec curr_time = 1;
  // Act: run `env_actor.UpdateKinematics(curr_time);`.
  env_actor.UpdateKinematics(curr_time);
  // Assert: check result from `EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(3, 0, -15));`.
  EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(3, 0, -15));
  EXPECT_EQ(env_actor.GetKinematics().twist.linear, Vector3(1, 10, 3));
}

TEST(EnvActor, GetKinematicsAtLastWayPoint) {
  // General description:
  // Verifies get kinematics at last way point for EnvActor.
  // Arrange: prepare context for `auto json = projectairsim::Scene::GetScript("true");`.
  auto json = projectairsim::Scene::GetScript("true");
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  TimeSec curr_time = 12;
  // Act: run `env_actor.UpdateKinematics(curr_time);`.
  env_actor.UpdateKinematics(curr_time);
  // Assert: check result from `EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(20, 20, -4));`.
  EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(20, 20, -4));
  EXPECT_EQ(env_actor.GetKinematics().twist.linear, Vector3(5, 16, 9));
}

TEST(EnvActor, GetKinematicsAfterLastWayPointWithLoop) {
  // General description:
  // Verifies get kinematics after last way point with loop for EnvActor.
  // Arrange: prepare context for `auto json = projectairsim::Scene::GetScript("true");`.
  auto json = projectairsim::Scene::GetScript("true");
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  TimeSec curr_time = 13;
  // Act: run `env_actor.UpdateKinematics(curr_time);`.
  env_actor.UpdateKinematics(curr_time);
  // Assert: check result from
  // `EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(4, 3.5,
  // -14.5));`.
  EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(4, 3.5, -14.5));
  EXPECT_EQ(env_actor.GetKinematics().twist.linear, Vector3(1.5, 10.5, 4));
  curr_time = 16;
  env_actor.UpdateKinematics(curr_time);
  EXPECT_EQ(env_actor.GetKinematics().pose.position,
            Vector3(7, 9, -11.3333333));
  EXPECT_EQ(env_actor.GetKinematics().twist.linear,
            Vector3(2.66666667, 11.66666667, 5.66666667));
}

TEST(EnvActor, GetKinematicsAfterLastWayPointWithoutLoop) {
  // General description:
  // Verifies get kinematics after last way point without loop for EnvActor.
  // Arrange: prepare context for `auto json = projectairsim::Scene::GetScript("false");`.
  auto json = projectairsim::Scene::GetScript("false");
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  TimeSec curr_time = 12;
  env_actor.UpdateKinematics(curr_time);
  curr_time = 17;
  // Act: run `env_actor.UpdateKinematics(curr_time);`.
  env_actor.UpdateKinematics(curr_time);
  // Assert: check result from `EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(20, 20, -4));`.
  EXPECT_EQ(env_actor.GetKinematics().pose.position, Vector3(20, 20, -4));
  EXPECT_EQ(env_actor.GetKinematics().twist.linear, Vector3(5, 16, 9));
}

TEST(Trajectory, GetKinematicsAtFirstWaypointWithOffset) {
  // General description:
  // Verifies get kinematics at first waypoint with offset for Trajectory.
  // Arrange: prepare context for `auto json = projectairsim::Scene::GetScript("true");`.
  auto json = projectairsim::Scene::GetScript("true");
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  auto traj_ptr = projectairsim::Scene::GetTrajectoryPtr(env_actor);
  TimeSec currtime = 3;
  env_actor.SetTrajectory(traj_ptr, true, 2, -1);
  // Act: run `env_actor.UpdateKinematics(currtime);`.
  env_actor.UpdateKinematics(currtime);
  // Assert: check result from `EXPECT_EQ(env_actor.GetKinematics().pose.position,`.
  EXPECT_EQ(env_actor.GetKinematics().pose.position,
            projectairsim::Vector3(2, 0, -15));
  EXPECT_EQ(env_actor.GetKinematics().twist.linear,
            projectairsim::Vector3(1, 10, 3));
}

TEST(Trajectory, GetKinematicsAfterLastWayPointWithLoopAndOffset) {
  // General description:
  // Verifies get kinematics after last way point with loop and offset for Trajectory.
  // Arrange: prepare context for `auto json = projectairsim::Scene::GetScript("true");`.
  auto json = projectairsim::Scene::GetScript("true");
  auto env_actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(env_actor, json);
  auto traj_ptr = projectairsim::Scene::GetTrajectoryPtr(env_actor);
  env_actor.SetTrajectory(traj_ptr, true, 1, 1, 1, 1);
  TimeSec curr_time = 16;
  // Act: run `env_actor.UpdateKinematics(curr_time);`.
  env_actor.UpdateKinematics(curr_time);
  // Assert: check result from `EXPECT_EQ(env_actor.GetKinematics().pose.position,`.
  EXPECT_EQ(env_actor.GetKinematics().pose.position,
            projectairsim::Vector3(7, 9, -11.66666667));
  EXPECT_EQ(env_actor.GetKinematics().twist.linear,
            projectairsim::Vector3(2.3333333, 11.3333333, 5.3333333));
}

namespace {

// Ten metres to the north and back again in four seconds
json GetWayAndBack(bool is_closed) {
  auto config = projectairsim::Scene::GetScript("true");
  auto& path = config["script"]["trajectory"];
  path["time_sec"] = {0, 2, 4};
  path["pose_x"] = {0, 10, is_closed ? 0 : 20};
  path["pose_y"] = {0, 0, 0};
  path["pose_z"] = {-1, -1, -1};
  for (const char* key :
       {"pose_roll", "pose_pitch", "pose_yaw", "velocity_linear_x",
        "velocity_linear_y", "velocity_linear_z"})
    path[key] = {0, 0, 0};
  return config;
}

}  // namespace

TEST(EnvActor, NeverStandsStillInALoop) {
  auto config = GetWayAndBack(true);
  auto actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(actor, config);
  actor.UpdateKinematics(0.0);
  for (int step = 1; step < 5000; ++step) {
    const double time = 0.003 * step;
    actor.UpdateKinematics(time);
    const double way = 5.0 * std::fmod(time, 4.0);
    ASSERT_NEAR(actor.GetKinematics().pose.position.x(),
                way < 10.0 ? way : 20.0 - way, 1e-4)
        << "at " << time << " s";
  }
}

TEST(EnvActor, IsAtTheRightPlaceAlsoAfterDays) {
  auto config = GetWayAndBack(true);
  auto actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(actor, config);
  actor.UpdateKinematics(4.0 * 100000 + 1.2345);
  EXPECT_NEAR(actor.GetKinematics().pose.position.x(), 6.1725, 1e-5);
}

TEST(EnvActor, TellsItsLastWay) {
  auto config = GetWayAndBack(true);
  auto actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(actor, config);
  const auto expect_way = [&](float start, float end) {
    const auto way = actor.GetLastWay();
    EXPECT_NEAR(way.start.position.x(), start, 1e-4);
    EXPECT_NEAR(way.end.position.x(), end, 1e-4);
  };
  expect_way(1.0f, 1.0f);  // its origin
  actor.UpdateKinematics(0.5);
  expect_way(2.5f, 2.5f);  // it was put onto its path
  actor.UpdateKinematics(0.6);
  expect_way(2.5f, 3.0f);
  EXPECT_NEAR(actor.GetLastWay().duration, 0.1, 1e-9);
  actor.UpdateKinematics(3.9);
  expect_way(3.0f, 0.5f);
  actor.UpdateKinematics(4.1);
  expect_way(0.5f, 0.5f);  // around the end of a path that is closed
  actor.UpdateKinematics(4.2);
  expect_way(0.5f, 1.0f);
}

TEST(EnvActor, StartsItsPathWhenItIsTold) {
  // A clock can count from when the computer was started
  auto config = GetWayAndBack(true);
  auto actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(actor, config);
  actor.StartPathAt(432000.123);
  actor.UpdateKinematics(432000.123 + 0.7);
  EXPECT_NEAR(actor.GetKinematics().pose.position.x(), 3.5, 1e-4);
}

TEST(EnvActor, AddsUpTheWayThatItGoes) {
  for (bool is_closed : {true, false}) {
    auto config = GetWayAndBack(is_closed);
    auto actor = projectairsim::Scene::MakeEnvActor("a");
    projectairsim::Scene::LoadEnvActor(actor, config);
    EXPECT_EQ(actor.GetState().way_length, 0.0);
    actor.UpdateKinematics(0.0);
    EXPECT_EQ(actor.GetState().way_length, 0.0);
    for (int step = 1; step <= 5000; ++step)
      actor.UpdateKinematics(0.003 * step);
    // It always goes at 5 m/s. The steps in which it jumps do not count.
    EXPECT_NEAR(actor.GetState().way_length, 75.0, 0.06);
  }
}

TEST(EnvActor, TellsWhereItIsAndWhen) {
  auto config = GetWayAndBack(true);
  auto actor = projectairsim::Scene::MakeEnvActor("a");
  actor.UpdateKinematics(0.5);  // its links may turn even if it has no path
  EXPECT_EQ(actor.GetState().time, 0.5);
  projectairsim::Scene::LoadEnvActor(actor, config);
  for (double time : {1.0, 1.25}) {
    actor.UpdateKinematics(time);
    const auto state = actor.GetState();
    EXPECT_EQ(state.time, time);
    EXPECT_EQ(state.pose.position, actor.GetKinematics().pose.position);
    EXPECT_NEAR(state.pose.position.x(), 5.0 * time, 1e-4);
  }
}

TEST(EnvActor, HasNoWayWhereItJumps) {
  auto config = GetWayAndBack(false);
  auto actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(actor, config);
  actor.UpdateKinematics(3.99);
  actor.UpdateKinematics(4.01);  // back at the start of the path
  EXPECT_NEAR(actor.GetLastWay().start.position.x(), 0.05, 1e-4);
  EXPECT_NEAR(actor.GetLastWay().end.position.x(), 0.05, 1e-4);

  const auto path = projectairsim::Scene::GetTrajectoryPtr(actor);
  actor.SetTrajectory(path, true, 0.0f, 0.1f);  // another path
  actor.UpdateKinematics(4.02);
  EXPECT_NEAR(actor.GetLastWay().start.position.x(), 0.2, 1e-4);
  EXPECT_NEAR(actor.GetLastWay().end.position.x(), 0.2, 1e-4);

  actor.SetTrajectory(path, true, 5.0f, 1.01f, 3.0f, 5.0f);  // it starts later
  actor.UpdateKinematics(4.99);
  EXPECT_EQ(actor.GetLastWay().end.position, Vector3(1, 3, 4));
  actor.UpdateKinematics(5.0);
  EXPECT_NEAR(actor.GetLastWay().start.position.x(), 1.01, 1e-4);
}

// A client can give it another path or place at any time, also in a pause
TEST(EnvActor, StaysWhereItIsUntilTheNextStep) {
  auto config = GetWayAndBack(true);
  auto actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(actor, config);
  actor.UpdateKinematics(0.5);
  actor.UpdateKinematics(0.7);
  const auto path = projectairsim::Scene::GetTrajectoryPtr(actor);
  for (float start : {0.0f, 9.0f}) {
    const auto pose = actor.GetKinematics().pose;
    actor.SetTrajectory(path, true, start, 20.0f);
    EXPECT_EQ(actor.GetKinematics().pose.position, pose.position);
    EXPECT_EQ(actor.GetState().pose.position, pose.position);
    actor.UpdateKinematics(0.8);
    EXPECT_NEAR(actor.GetState().pose.position.x(), start > 0.0f ? 1.0 : 24.0,
                1e-4);
    EXPECT_EQ(actor.GetLastWay().start.position,
              actor.GetLastWay().end.position)
        << "It was put there";
  }
}

// A mast with an arm that can be tilted. One rotor hangs on the arm and one on
// the mast, but the second is told to turn with the arm.
static json GetMast() {
  return R"({
    "links": [
      {"name": "RotorA", "axis": "0 0 1", "revolutions-per-sec": 0.5,
       "parent-link": "Arm"},
      {"name": "Mast", "visual": {
        "origin": {"xyz": "0 0 0.5", "rpy-deg": "0 0 0"},
        "geometry": {"type": "unreal_mesh", "name": "Mast"}}},
      {"name": "Arm", "axis": "0 1 0", "initial-angle": 0, "visual": {
        "origin": {"xyz": "1 0 0", "rpy-deg": "0 0 90"},
        "geometry": {"type": "unreal_mesh", "name": "Arm"}}},
      {"name": "RotorB", "axis": "0 0 1", "revolutions-per-sec": -1,
       "parent-link": "Arm"}
    ],
    "joints": [
      {"id": "a", "type": "fixed", "parent-link": "Arm", "axis": "0 0 1",
       "child-link": "RotorA", "origin": {"xyz": "0 0 -1", "rpy-deg": "0 0 0"}},
      {"id": "b", "type": "fixed", "parent-link": "Mast", "axis": "0 0 1",
       "child-link": "RotorB", "origin": {"xyz": "0 3 0", "rpy-deg": "0 0 0"}},
      {"id": "c", "type": "fixed", "parent-link": "Mast", "axis": "0 0 1",
       "child-link": "Arm", "origin": {"xyz": "0 0 -2", "rpy-deg": "0 0 0"}}
    ]})"_json;
}

static void ExpectPlace(const Pose& place, const Vector3& position,
                        const Quaternion& orientation) {
  EXPECT_LT((place.position - position).norm(), 1e-5)
      << place.position.transpose() << " instead of " << position.transpose();
  EXPECT_LT(place.orientation.angularDistance(orientation), 1e-3)
      << place.orientation.coeffs().transpose() << " instead of "
      << orientation.coeffs().transpose();
}

static Quaternion Turn(double degrees, const Vector3& axis) {
  return Quaternion(AngleAxis(MathUtils::deg2Rad(degrees), axis));
}

TEST(EnvActor, TellsWhereItsLinksAre) {
  const Vector3 east = Vector3::UnitY(), down = Vector3::UnitZ();
  auto actor = projectairsim::Scene::MakeEnvActor("a");
  auto config = GetMast();
  projectairsim::Scene::LoadEnvActor(actor, config);
  auto links = actor.GetState().links;
  ASSERT_EQ(links.size(), 4);
  ExpectPlace(links[1], {0, 0, 0.5}, Quaternion::Identity());
  // Hangs on the mast and is itself 1 m to the side. Its look is turned, but
  // not what hangs on it.
  ExpectPlace(links[2], {1, 0, -1.5}, Turn(90, down));
  ExpectPlace(links[0], {1, 0, -2.5}, Quaternion::Identity());
  ExpectPlace(links[3], {0, 3, 0.5}, Quaternion::Identity());

  // Rotors turn even without a path, from when the scene starts
  actor.StartPathAt(1000.3);
  for (double time : {1000.4, 1000.65, 1000.8}) actor.UpdateKinematics(time);
  links = actor.GetState().links;
  ExpectPlace(links[0], {1, 0, -2.5}, Turn(90, down));
  ExpectPlace(links[3], {0, 3, 0.5}, Turn(-180, down));

  // Everything on the arm goes with it
  EXPECT_TRUE(actor.SetLinkRotationAngle("Arm", 90));
  links = actor.GetState().links;
  ExpectPlace(links[1], {0, 0, 0.5}, Quaternion::Identity());
  ExpectPlace(links[2], {1, 0, -1.5}, Turn(90, east) * Turn(90, down));
  ExpectPlace(links[0], {0, 0, -1.5}, Turn(90, east) * Turn(90, down));
  ExpectPlace(links[3], {0, 3, 0.5}, Turn(90, east) * Turn(-180, down));

  // Rotors go on from where they are when they become faster or slower
  EXPECT_TRUE(actor.SetLinkRotationRate("RotorB", 45));
  actor.UpdateKinematics(1001.8);
  links = actor.GetState().links;
  ExpectPlace(links[3], {0, 3, 0.5}, Turn(90, east) * Turn(-135, down));
}

TEST(EnvActor, LeavesOutJointsThatMakeNoSense) {
  auto config = GetMast();
  auto& joints = config["joints"];
  joints[0]["parent-link"] = "RotorA";  // hangs on itself
  joints[1]["parent-link"] = "Nobody";
  auto actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(actor, config);
  const auto links = actor.GetState().links;
  ASSERT_EQ(links.size(), 4);
  ExpectPlace(links[0], {0, 0, 0}, Quaternion::Identity());
  ExpectPlace(links[2], {1, 0, -1.5}, Turn(90, Vector3::UnitZ()));
  ExpectPlace(links[3], {0, 0, 0}, Quaternion::Identity());

  // In a circle
  config = GetMast();
  config["joints"].push_back({{"id", "d"},
                              {"type", "fixed"},
                              {"axis", "0 0 1"},
                              {"parent-link", "RotorA"},
                              {"child-link", "Mast"}});
  actor = projectairsim::Scene::MakeEnvActor("a");
  projectairsim::Scene::LoadEnvActor(actor, config);
  EXPECT_EQ(actor.GetState().links.size(), 4);
}

}  // namespace projectairsim
}  // namespace microsoft
