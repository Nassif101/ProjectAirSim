// Copyright (C) Microsoft Corporation.
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "core_sim/actor/env_actor.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/environment.hpp"
#include "core_sim/error.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/message/distance_sensor_message.hpp"
#include "core_sim/message/lidar_message.hpp"
#include "core_sim/message/optical_flow_message.hpp"
#include "core_sim/message/request_message.hpp"
#include "core_sim/message/response_success_message.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/runtime_components.hpp"
#include "core_sim/scene.hpp"
#include "core_sim/sensors/camera.hpp"
#include "core_sim/sensors/distance_sensor.hpp"
#include "core_sim/sensors/optical_flow_sensor.hpp"
#include "core_sim/service_manager.hpp"
#include "core_sim/world/world_generator.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "nng/nng.h"
#include "nng/protocol/reqrep0/req.h"
#include "sensor_scene.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"

using json = nlohmann::json;

namespace projectairsim = microsoft::projectairsim;

TEST(Scene, Constructor) {
  // General description:
  // Verifies constructor for Scene.
  // Arrange: prepare context for
  // `EXPECT_FALSE(projectairsim::Simulator::MakeScene().IsLoaded());`. Act: run
  // `EXPECT_FALSE(projectairsim::Simulator::MakeScene().IsLoaded());`. Assert:
  // check result from
  // `EXPECT_FALSE(projectairsim::Simulator::MakeScene().IsLoaded());`.
  EXPECT_FALSE(projectairsim::Simulator::MakeScene().IsLoaded());
}

TEST(Scene, LoadScene) {
  // General description:
  // Verifies load scene for Scene.
  // Arrange: prepare context for `json json = "{ \"id\": \"a\"}"_json;`.
  json json = "{ \"id\": \"a\"}"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, json);

  json = "{ \"id\": \"1abc\" }"_json;
  // Act: run `scene = projectairsim::Simulator::MakeScene();`.
  scene = projectairsim::Simulator::MakeScene();
  // Assert: check result from
  // `EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, json),`.
  EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, json),
               projectairsim::Error);
}

TEST(Scene, IsLoaded) {
  // General description:
  // Verifies is loaded for Scene.
  // Arrange: prepare context for `json json = "{ \"id\": \"a\"}"_json;`.
  json json = "{ \"id\": \"a\"}"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  // Act: run `projectairsim::Simulator::LoadScene(scene, json);`.
  projectairsim::Simulator::LoadScene(scene, json);
  // Assert: check result from `EXPECT_TRUE(scene.IsLoaded());`.
  EXPECT_TRUE(scene.IsLoaded());

  json = "{ \"id\": \"1abc\" }"_json;
  scene = projectairsim::Simulator::MakeScene();
  EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, json),
               projectairsim::Error);
  EXPECT_FALSE(scene.IsLoaded());
}

TEST(Scene, GetID) {
  // General description:
  // Verifies get id for Scene.
  // Arrange: prepare context for `json json = "{ \"id\": \"a\"}"_json;`.
  json json = "{ \"id\": \"a\"}"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  // Act: run `projectairsim::Simulator::LoadScene(scene, json);`.
  projectairsim::Simulator::LoadScene(scene, json);
  // Assert: check result from `EXPECT_EQ(scene.GetID(), "a");`.
  EXPECT_EQ(scene.GetID(), "a");

  json = "{ \"id\": \"1abc\" }"_json;
  scene = projectairsim::Simulator::MakeScene();
  EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, json),
               projectairsim::Error);
  EXPECT_TRUE(scene.GetID().empty());
}

TEST(Scene, GetActors) {
  // General description:
  // Verifies get actors for Scene.
  // Arrange: prepare context for `json json = "{ \"id\": \"a\"}"_json;`.
  json json = "{ \"id\": \"a\"}"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  // Act: run `projectairsim::Simulator::LoadScene(scene, json);`.
  projectairsim::Simulator::LoadScene(scene, json);
  // Assert: check result from `EXPECT_EQ(scene.GetActors().size(), 0);`.
  EXPECT_EQ(scene.GetActors().size(), 0);

  json = R"({"id": "ProjectAirSim",
          "default-scene": "{\"id\": \"SceneBasicDrone\"}"})"_json;
  scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, json);
  EXPECT_EQ(scene.GetActors().size(), 0);

  json = "{ \"id\": \"a\", \"actors\": [ { \"name\": \"actor1\" } ] }"_json;
  scene = projectairsim::Simulator::MakeScene();
  EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, json),
               projectairsim::Error);
  EXPECT_EQ(scene.GetActors().size(), 0);

  json =
      "{ \"id\": \"a\", \"actors\": [ "
      "{ \"name\": \"actor1\", \"type\": \"robo\" } ] }"_json;
  scene = projectairsim::Simulator::MakeScene();
  EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, json),
               projectairsim::Error);
  EXPECT_EQ(scene.GetActors().size(), 0);
}

TEST(Scene, LoadExternalClock) {
  json json = R"({
    "id": "a",
    "clock": {
      "type": "external-clock",
      "step-ns": 3000000
    }
  })"_json;

  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, json);

  EXPECT_EQ(scene.GetClockSettings().type,
            projectairsim::ClockType::kExternalClock);
  EXPECT_EQ(scene.GetClockSettings().step, 3000000);
}

TEST(Scene, LoadSteppableClock) {
  json json = R"({
    "id": "a",
    "clock": {
      "type": "steppable",
      "step-ns": 2900000
    }
  })"_json;

  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, json);

  EXPECT_EQ(scene.GetClockSettings().type,
            projectairsim::ClockType::kSteppable);
  EXPECT_EQ(scene.GetClockSettings().step, 2900000);
}

TEST(Scene, LoadRealTimeClock) {
  json json = R"({
    "id": "a",
    "clock": {
      "type": "real-time",
      "step-ns": 2800000
    }
  })"_json;

  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, json);

  EXPECT_EQ(scene.GetClockSettings().type, projectairsim::ClockType::kRealTime);
  EXPECT_EQ(scene.GetClockSettings().step, 2800000);
}

TEST(Scene, LoadEngineDrivenClock) {
  json json = R"({
    "id": "a",
    "clock": {
      "type": "engine-driven",
      "step-ns": 2700000
    }
  })"_json;

  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, json);

  EXPECT_EQ(scene.GetClockSettings().type,
            projectairsim::ClockType::kEngineDriven);
  EXPECT_EQ(scene.GetClockSettings().step, 2700000);
}

TEST(Scene, UnrealEngineClockSettingsPreserveExistingBehaviorByDefault) {
  json config = R"({"id": "a"})"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);

  const auto& settings = scene.GetClockSettings();
  EXPECT_FALSE(settings.engine_substepping);
  EXPECT_FALSE(settings.engine_fixed_fps_enabled);
  EXPECT_FLOAT_EQ(settings.engine_fixed_fps, 30.0f);
}

TEST(Scene, LoadUnrealEngineClockSettings) {
  json config = R"({
    "id": "a",
    "clock": {
      "type": "engine-driven",
      "step-ns": 2500000,
      "engine-fixed-fps": 50.0,
      "engine-substepping": true
    }
  })"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);

  const auto& settings = scene.GetClockSettings();
  EXPECT_TRUE(settings.engine_substepping);
  EXPECT_TRUE(settings.engine_fixed_fps_enabled);
  EXPECT_FLOAT_EQ(settings.engine_fixed_fps, 50.0f);
  EXPECT_EQ(settings.step, 2500000);
}

TEST(Scene, RejectNonPositiveClockStepForEngineSubstepping) {
  json config = R"({
    "id": "a",
    "clock": {
      "type": "engine-driven",
      "step-ns": 0,
      "engine-substepping": true
    }
  })"_json;
  auto scene = projectairsim::Simulator::MakeScene();

  EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, config),
               projectairsim::Error);
}

TEST(Scene, LoadEngineFixedFps) {
  json config = R"({
    "id": "a",
    "clock": {
      "type": "engine-driven",
      "engine-fixed-fps": 50.0
    }
  })"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);

  const auto& settings = scene.GetClockSettings();
  EXPECT_TRUE(settings.engine_fixed_fps_enabled);
  EXPECT_FLOAT_EQ(settings.engine_fixed_fps, 50.0f);
}

TEST(Scene, RejectInvalidEngineFixedFps) {
  json config = R"({
    "id": "a",
    "clock": {
      "type": "engine-driven",
      "engine-fixed-fps": 0.0
    }
  })"_json;
  auto scene = projectairsim::Simulator::MakeScene();

  EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, config),
               projectairsim::Error);
}

TEST(Scene, TileServerDisabledByDefault) {
  json config = R"({"id": "a"})"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);

  const auto& settings = scene.GetTileServerSettings();
  EXPECT_FALSE(settings.enabled);
  EXPECT_EQ(settings.port, 8080);
}

TEST(Scene, LoadTileServerSettings) {
  json config = R"({
    "id": "a",
    "tile-server": {"enabled": true, "port": 18080}
  })"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);

  const auto& settings = scene.GetTileServerSettings();
  EXPECT_TRUE(settings.enabled);
  EXPECT_EQ(settings.port, 18080);
}

TEST(Scene, RejectInvalidTileServerPort) {
  for (const auto* port : {"0", "65536", "-1", "\"8080\"", "80.5"}) {
    json config = json::parse(std::string(R"({"id": "a", "tile-server": {"enabled": true, "port": )") +
                              port + "}}");
    auto scene = projectairsim::Simulator::MakeScene();
    EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, config),
                 projectairsim::Error)
        << "port " << port;
  }
}

TEST(Scene, RejectNonBooleanTileServerEnabled) {
  json config = R"({"id": "a", "tile-server": {"enabled": 1}})"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, config),
               projectairsim::Error);
}

// TODO Add tests for scene
TEST(Scene, LoadWind) {
  // General description:
  // Verifies the wind settings, and that a scene without them has calm air.
  using projectairsim::Environment;
  auto scene = projectairsim::Simulator::MakeScene();
  json windy = R"({"id": "a", "wind": {
      "velocity": "3 4 0", "height-exponent": 0.16, "reference-height": 6.0,
      "turbulence": "moderate", "turbulence-seed": 5}})"_json;
  projectairsim::Simulator::LoadScene(scene, windy);
  EXPECT_EQ(Environment::wind_velocity, projectairsim::Vector3(3, 4, 0));
  EXPECT_FLOAT_EQ(Environment::wind_settings.height_exponent, 0.16f);
  EXPECT_FLOAT_EQ(Environment::wind_settings.reference_height, 6.0f);
  EXPECT_NEAR(Environment::wind_settings.turbulence_wind_speed, 15.43f, 0.01f);
  EXPECT_EQ(Environment::wind_settings.turbulence_seed, 5u);

  for (json config :
       {R"({"id": "a", "wind": {"velocity": "3 4 0"}})"_json,
        R"({"id": "a", "wind": {"turbulence": "none"}})"_json,
        R"({"id": "a"})"_json}) {
    Environment::wind_settings.turbulence_wind_speed = 9.0f;
    Environment::wind_settings.height_exponent = 0.5f;
    scene = projectairsim::Simulator::MakeScene();
    projectairsim::Simulator::LoadScene(scene, config);
    EXPECT_EQ(Environment::wind_settings.turbulence_wind_speed, 0.0f);
    EXPECT_EQ(Environment::wind_settings.height_exponent, 0.0f);
  }
}

TEST(Scene, RejectInvalidWind) {
  // General description:
  // Verifies that wrong wind settings are reported instead of ignored.
  for (json config :
       {R"({"id": "a", "wind": {"turbulence": "strong"}})"_json,
        R"({"id": "a", "wind": {"height-exponent": -0.1}})"_json,
        R"({"id": "a", "wind": {"reference-height": 0}})"_json}) {
    auto scene = projectairsim::Simulator::MakeScene();
    EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, config),
                 projectairsim::Error)
        << config;
  }
}

TEST(Scene, MakesTheWorldThatItsConfigurationAsksFor) {
  auto scene = projectairsim::Simulator::MakeScene();
  json config = R"({"id": "a"})"_json;
  projectairsim::Simulator::LoadScene(scene, config);
  EXPECT_EQ(scene.GetWorld(), nullptr);

  const json settings = {{"type", "gap"}, {"seed", 3}};
  config["world"] = settings;
  projectairsim::Simulator::UnloadScene(scene);
  projectairsim::Simulator::LoadScene(scene, config);
  ASSERT_NE(scene.GetWorld(), nullptr);
  // Without robots, for a drone of 1 m
  EXPECT_EQ(scene.GetWorld()->Describe(),
            projectairsim::MakeWorld(settings, {}, 1.0).Describe());

  projectairsim::Simulator::UnloadScene(scene);
  EXPECT_EQ(scene.GetWorld(), nullptr);
}

TEST(Scene, MakesTheWorldForItsRobots) {
  // The propeller in front reaches 0.8 m far, so the drone needs a circle of
  // 1.6 m to turn
  json robot = {{"physics-type", "non-physics"},
                {"links", {{{"name", "Frame"}}}},
                {"actuators", json::array()}};
  for (double north : {0.6, -0.5}) {
    robot["actuators"].push_back(
        {{"name", north > 0.0 ? "Front" : "Back"},
         {"type", "rotor"},
         {"enabled", true},
         {"parent-link", "Frame"},
         {"child-link", "Frame"},
         {"origin",
          {{"xyz", std::to_string(north) + " 0 -0.1"}, {"rpy-deg", "0 0 0"}}},
         {"rotor-settings",
          {{"turning-direction", "clockwise"},
           {"normal-vector", "0 0 -1"},
           {"coeff-of-thrust", 0.1},
           {"coeff-of-torque", 0.04},
           {"max-rpm", 6000},
           {"propeller-diameter", 0.4},
           {"smoothing-tc", 0.005}}}});
  }
  json actors;
  for (const char* place : {"0 0 -1", "12 -7 -1", "25 6 -1"}) {
    actors.push_back({{"type", "robot"},
                      {"name", "Drone" + std::to_string(actors.size())},
                      {"origin", {{"xyz", place}, {"rpy-deg", "0 0 0"}}},
                      {"robot-config", robot}});
  }
  json config = {{"id", "a"},
                 {"actors", actors},
                 {"world", {{"type", "forest"}, {"seed", 3}}}};
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);
  ASSERT_NE(scene.GetWorld(), nullptr);
  EXPECT_NEAR(scene.GetWorld()->measures.drone_size, 1.6, 0.01);
  for (const auto& thing : scene.GetWorld()->things) {
    EXPECT_GT((thing.place - Eigen::Vector3d(12, -7, 0)).head<2>().norm(), 2.0);
    EXPECT_GT((thing.place - Eigen::Vector3d(25, 6, 0)).head<2>().norm(), 2.0);
  }
}

TEST(Scene, TellsWhichRobotCannotStartInItsWorld) {
  const auto get_error = [](const std::string& place, const json& world) {
    const json config = {{"id", "a"},
                         {"actors",
                          {{{"type", "robot"},
                            {"name", "Rover"},
                            {"origin", {{"xyz", place}, {"rpy-deg", "0 0 0"}}},
                            {"robot-config",
                             {{"physics-type", "non-physics"},
                              {"links", {{{"name", "Frame"}}}}}}}}},
                         {"world", world}};
    auto scene = projectairsim::Simulator::MakeScene();
    try {
      projectairsim::Simulator::LoadScene(scene, config);
    } catch (const projectairsim::Error& error) {
      return std::string(error.what());
    }
    return std::string();
  };
  const auto has = [](const std::string& text, const std::string& part) {
    return text.find(part) != std::string::npos;
  };
  json gap = {{"type", "gap"}, {"seed", 3}};
  EXPECT_EQ(get_error("0 0 -0.3", gap), "");
  EXPECT_EQ(get_error("5 3 -40", gap), "");
  // In the first wall, which is 24 m wide
  const std::string in_wall = get_error("12.1 11.5 -0.3", gap);
  EXPECT_TRUE(has(in_wall, "'Rover'")) << in_wall;
  EXPECT_TRUE(has(in_wall, "'Brickwall_1'")) << in_wall;
  EXPECT_TRUE(has(in_wall, "12.1 11.5 -0.3")) << in_wall;

  const std::string below = get_error("3 0 2.5", gap);
  EXPECT_TRUE(has(below, "'Rover'")) << below;
  EXPECT_TRUE(has(below, "2.5 m below the ground")) << below;

  const json rooms = {{"type", "rooms"}, {"seed", 3}};
  EXPECT_EQ(get_error("0 0 -0.3", rooms), "");
  const std::string on_roof = get_error("0 0 -4", rooms);
  EXPECT_TRUE(has(on_roof, "'Rover'")) << on_roof;
  EXPECT_TRUE(has(on_roof, "outside of the building")) << on_roof;
}

TEST(Scene, TellsThatWheelsNeedFlatGround) {
  const auto get_remarks = [](const char* world, const char* actuator) {
    json robot = {{"physics-type", "non-physics"},
                  {"links", {{{"name", "Frame"}}, {{"name", "Wheel"}}}},
                  {"actuators", json::array()}};
    if (std::string(actuator) == "wheel") {
      robot["actuators"].push_back(
          {{"name", "Wheel1"},
           {"type", "wheel"},
           {"parent-link", "Frame"},
           {"child-link", "Wheel"},
           {"origin", {{"xyz", "0 0 0.1"}, {"rpy-deg", "0 0 0"}}},
           {"wheel-settings",
            {{"normal-vector", "0.0 -1.0 0.0"},
             {"coeff-of-friction", 0.5},
             {"coeff-of-wheel-torque", 0.04},
             {"max-rpm", 6000.0},
             {"wheel-diameter", 0.2},
             {"smoothing-tc", 0.005}}}});
    }
    json config = {{"id", "a"}, {"world", {{"type", world}, {"seed", 3}}}};
    config["actors"] =
        json::array({{{"type", "robot"},
                      {"name", "Rover"},
                      {"origin", {{"xyz", "0 0 -0.3"}, {"rpy-deg", "0 0 0"}}},
                      {"robot-config", robot}}});
    auto scene = projectairsim::Simulator::MakeScene();
    projectairsim::Simulator::LoadScene(scene, config);
    return scene.GetWorld()->remarks;
  };
  const auto remarks = get_remarks("field", "wheel");
  ASSERT_EQ(remarks.size(), 1u);
  EXPECT_EQ(remarks[0],
            "The robot 'Rover' has wheels, which only roll on flat ground, but "
            "this world has hills.");
  EXPECT_TRUE(get_remarks("field", "none").empty());
  for (const char* flat : {"gap", "rooms", "warehouse"})
    EXPECT_TRUE(get_remarks(flat, "wheel").empty()) << flat;
}

TEST(Scene, MovesThoseWhoBelongToItsWorld) {
  json config = {
      {"id", "a"},
      {"world",
       {{"type", "gap"}, {"seed", 3}, {"people", 2}, {"other-drones", 1}}}};
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);
  const auto& movers = scene.GetWorld()->movers;
  ASSERT_EQ(movers.size(), 3u);
  const auto& actors = scene.GetEnvActors();
  ASSERT_EQ(actors.size(), 3u);
  for (size_t i = 0; i < movers.size(); ++i) {
    SCOPED_TRACE(movers[i].name);
    ASSERT_EQ(actors[i].get().GetType(), projectairsim::ActorType::kEnvActor);
    auto& actor = static_cast<projectairsim::EnvActor&>(actors[i].get());
    EXPECT_EQ(actor.GetID(), movers[i].name);
    // Where it goes straight on
    size_t place = 1;
    const auto& headings = movers[i].headings;
    while (std::abs(headings[place + 1] - headings[place - 1]) > 0.01) ++place;
    const double time = movers[i].times[place];
    // It goes around again and again
    for (double round : {0.0, 1.0, 7.0}) {
      actor.UpdateKinematics(time + round * movers[i].times.back());
      const auto& kinematics = actor.GetKinematics();
      EXPECT_LT(
          (kinematics.pose.position.cast<double>() - movers[i].places[place])
              .norm(),
          1e-3);
      const Eigen::Vector3d ahead =
          kinematics.pose.orientation.cast<double>() * Eigen::Vector3d::UnitX();
      EXPECT_NEAR(ahead.x(), std::cos(movers[i].headings[place]), 1e-3);
      EXPECT_NEAR(ahead.y(), std::sin(movers[i].headings[place]), 1e-3);
      const Eigen::Vector3d way =
          movers[i].places[place + 1] - movers[i].places[place];
      const double speed = way.norm() / (movers[i].times[place + 1] - time);
      EXPECT_LT(
          (kinematics.twist.linear.cast<double>() - speed * way.normalized())
              .norm(),
          0.03 * speed);
    }
  }

  // At its start, everybody comes from the end of the path
  for (size_t i = 0; i < movers.size(); ++i) {
    auto& actor = static_cast<projectairsim::EnvActor&>(actors[i].get());
    actor.UpdateKinematics(0.0);
    const auto speed = actor.GetKinematics().twist.linear.cast<double>();
    const Eigen::Vector3d way = movers[i].places[1] - movers[i].places[0];
    EXPECT_LT((speed - way / movers[i].times[1]).norm(), 0.3) << movers[i].name;
  }

  // They need their names for themselves
  config["environment-actors"] = json::array(
      {{{"type", "env_actor"},
        {"name", "Person2"},
        {"origin", {{"xyz", "0 0 0"}, {"rpy-deg", "0 0 0"}}},
        {"env-actor-config", {{"links", json::array({{{"name", "Body"}}})}}}}});
  auto other = projectairsim::Simulator::MakeScene();
  try {
    projectairsim::Simulator::LoadScene(other, config);
    FAIL() << "Two actors have the same name";
  } catch (const projectairsim::Error& error) {
    EXPECT_NE(std::string(error.what()).find("Person2"), std::string::npos)
        << error.what();
  }
}

TEST(Scene, StartsThePathsOfItsActorsWithItself) {
  // The clock of a computer counts from when that was started
  const json config = R"({
    "id": "a",
    "clock": {"type": "real-time", "real-time-update-rate": 3000000},
    "world": {"type": "gap", "seed": 3, "people": 1, "other-drones": 0}
  })"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);
  scene.SetCallbackPhysicsStep([](TimeNano) {});
  scene.SetCallbackPhysicsSetWrenches([]() {});
  const auto start = projectairsim::SimClock::Get()->NowSimNanos();
  EXPECT_GT(start, 1000000000);
  projectairsim::Simulator::StartScene(scene);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  projectairsim::Simulator::StopScene(scene);

  const double seconds =
      1e-9 * (projectairsim::SimClock::Get()->NowSimNanos() - start);
  const auto& actor = static_cast<const projectairsim::EnvActor&>(
      scene.GetEnvActors()[0].get());
  EXPECT_GT(actor.GetState().way_length, 0.0);
  EXPECT_LT((actor.GetKinematics().pose.position.cast<double>() -
             scene.GetWorld()->movers[0].places[0])
                .norm(),
            1.5 * seconds);
}

TEST(Scene, LetsVehiclesLeanLikeTheGround) {
  const json config = {{"id", "a"},
                       {"world",
                        {{"type", "field"},
                         {"seed", 3},
                         {"difficulty", 1},
                         {"trees", 0},
                         {"people", 0},
                         {"other-drones", 0}}}};
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);
  const auto world = scene.GetWorld();
  ASSERT_EQ(world->movers.size(), 3u);
  double most_pitch = 0.0;
  for (size_t i = 0; i < world->movers.size(); ++i) {
    const auto& mover = world->movers[i];
    SCOPED_TRACE(mover.name);
    auto& actor =
        static_cast<projectairsim::EnvActor&>(scene.GetEnvActors()[i].get());
    const auto expect_wheels_on_ground = [&] {
      const auto& pose = actor.GetKinematics().pose;
      for (double ahead : {-1.35, 1.35}) {
        for (double right : {-0.83, 0.83}) {
          const Eigen::Vector3d wheel = pose.position.cast<double>() +
                                        pose.orientation.cast<double>() *
                                            Eigen::Vector3d(ahead, right, 0.0);
          ASSERT_NEAR(wheel.z(), world->ground.GetDepth(wheel.x(), wheel.y()),
                      0.04);
        }
      }
    };
    expect_wheels_on_ground();
    for (size_t place = 1; place + 1 < mover.places.size(); ++place) {
      actor.UpdateKinematics(mover.times[place]);
      expect_wheels_on_ground();
      most_pitch = std::max(most_pitch, std::abs(mover.pitches[place]));
    }
  }
  EXPECT_GT(most_pitch, 0.08);
}

TEST(Scene, RejectInvalidWorld) {
  for (json config : {R"({"id": "a", "world": {"type": "jungle"}})"_json,
                      R"({"id": "a", "world": {"type": "gap", "x": 1}})"_json,
                      R"({"id": "a", "world": "forest"})"_json}) {
    auto scene = projectairsim::Simulator::MakeScene();
    EXPECT_THROW(projectairsim::Simulator::LoadScene(scene, config),
                 projectairsim::Error)
        << config;
  }
}

// TEST(Scene, SetCallbackPhysicsSetWrenches) {}
// TEST(Scene, SetCallbackPhysicsStep) {}
// TEST(Scene, GetClockSettings) {}

// TODO How can we test scene ticks during async external clock step requests?

namespace {
class ShutdownDependencyController : public projectairsim::IController {
 public:
  ShutdownDependencyController(std::promise<void>* notify,
                               std::shared_future<void> release)
      : notify_(notify), release_(release) {}
  void BeginUpdate() override {}
  void EndUpdate() override {
    if (release_.valid()) release_.wait();
  }
  bool CancelLastTask() override {
    if (notify_ != nullptr) {
      notify_->set_value();
      notify_ = nullptr;
    }
    return true;
  }
  void Reset() override {}
  void Update() override {}
  void SetKinematics(const projectairsim::Kinematics*) override {}
  int GetControlSignalIndex(const std::string&) override { return -1; }
  void GetControlSignalSnapshot(std::vector<float>& output) override {
    output.clear();
  }
  std::vector<float> GetControlSignals(int) override { return {}; }
  std::vector<float> GetControlSignals(const std::string&) override {
    return {};
  }
  const GimbalState& GetGimbalSignal(const std::string&) override {
    return gimbal_;
  }

 private:
  std::promise<void>* notify_;
  std::shared_future<void> release_;
  GimbalState gimbal_;
};

// Real controllers also hold their robot
class RobotHolder : public ShutdownDependencyController {
 public:
  RobotHolder(const projectairsim::Robot& robot, std::shared_ptr<int> alive)
      : ShutdownDependencyController(nullptr, {}),
        robot_(robot),
        alive_(std::move(alive)) {}

 private:
  projectairsim::Robot robot_;
  std::shared_ptr<int> alive_;
};

// Gives the scene a robot. The result ends together with its controller.
std::weak_ptr<int> LoadRobotWithController(projectairsim::Scene& scene) {
  json config = {{"id", "unload"},
                 {"actors",
                  {{{"type", "robot"},
                    {"name", "first"},
                    {"robot-config",
                     {{"physics-type", "non-physics"},
                      {"links", {{{"name", "Frame"}}}}}}}}}};
  projectairsim::Simulator::LoadScene(scene, config);
  auto& robot = static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
  auto alive = std::make_shared<int>();
  const std::weak_ptr<int> is_alive = alive;
  robot.SetController(std::make_unique<RobotHolder>(robot, std::move(alive)));
  return is_alive;
}
}  // namespace

TEST(Scene, CancelsAllControllersBeforeClosingPeerTransports) {
  auto scene = projectairsim::Simulator::MakeScene();
  json actors = json::array();
  for (const char* name : {"first", "second"}) {
    actors.push_back({{"type", "robot"},
                      {"name", name},
                      {"robot-config",
                       {{"physics-type", "non-physics"},
                        {"links", {{{"name", "Frame"}}}}}}});
  }
  json config = {{"id", "shutdown_peers"}, {"actors", actors}};
  projectairsim::Simulator::LoadScene(scene, config);
  auto& first = static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
  auto& second = static_cast<projectairsim::Robot&>(scene.GetActors()[1].get());
  std::promise<void> peer_cancelled;
  // Closing the first transport needs the second command callback to exit.
  first.SetController(std::make_unique<ShutdownDependencyController>(
      nullptr, peer_cancelled.get_future().share()));
  second.SetController(std::make_unique<ShutdownDependencyController>(
      &peer_cancelled, std::shared_future<void>()));
  auto stop = std::async(std::launch::async,
                         [&]() { projectairsim::Simulator::StopScene(scene); });
  const auto status = stop.wait_for(std::chrono::seconds(1));
  EXPECT_EQ(status, std::future_status::ready);
  // Release the dependency on failure so the test can finish and report it.
  if (status != std::future_status::ready) {
    static_cast<ShutdownDependencyController*>(second.GetController())
        ->CancelLastTask();
  }
  stop.get();
}

TEST(Scene, StopsPhysicsBeforeEndingRobotUpdates) {
  auto scene = projectairsim::Simulator::MakeScene();
  json config = {{"id", "shutdown_physics"},
                 {"actors",
                  {{{"type", "robot"},
                    {"name", "first"},
                    {"robot-config",
                     {{"physics-type", "non-physics"},
                      {"links", {{{"name", "Frame"}}}}}}}}}};
  projectairsim::Simulator::LoadScene(scene, config);
  auto& robot = static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
  std::promise<void> physics_stopped;
  std::atomic<bool> notified{false};
  const auto release = [&]() {
    if (!notified.exchange(true)) physics_stopped.set_value();
  };
  scene.SetCallbackPhysicsStop(release);
  robot.SetController(std::make_unique<ShutdownDependencyController>(
      nullptr, physics_stopped.get_future().share()));
  auto stop = std::async(std::launch::async,
                         [&]() { projectairsim::Simulator::StopScene(scene); });
  const auto status = stop.wait_for(std::chrono::seconds(1));
  EXPECT_EQ(status, std::future_status::ready);
  if (status != std::future_status::ready) release();
  stop.get();
}

TEST(Scene, DeletesItsRobotsAndTheirControllers) {
  auto scene = projectairsim::Simulator::MakeScene();
  const auto is_alive = LoadRobotWithController(scene);
  projectairsim::Simulator::StopScene(scene);
  EXPECT_FALSE(is_alive.expired());
  projectairsim::Simulator::UnloadScene(scene);
  EXPECT_TRUE(is_alive.expired());
}

// Such a request may wait up to 10 s for an answer of PX4, and then goes on in
// the controller
TEST(Scene, KeepsTheControllersWhileARequestGoesOn) {
  const int port = 18986;
  projectairsim::ServiceManager services(
      projectairsim::Simulator::MakeLogger());
  services.Load({{"ip", "127.0.0.1"}, {"port", port}});
  std::promise<void> begun, end;
  services.RegisterMethod(projectairsim::ServiceMethod("/Wait", {""}),
                          [&](const projectairsim::MethodParameters&) {
                            begun.set_value();
                            end.get_future().wait();
                            return json(true);
                          });
  services.Start();
  auto scene = projectairsim::Simulator::MakeScene(services);
  const auto is_alive = LoadRobotWithController(scene);

  nng_socket socket = NNG_SOCKET_INITIALIZER;
  ASSERT_EQ(nng_req0_open(&socket), 0);
  const auto url = "tcp://127.0.0.1:" + std::to_string(port);
  ASSERT_EQ(nng_dial(socket, url.c_str(), nullptr, 0), 0);
  std::string request =
      projectairsim::RequestMessage(1, "/Wait", json::object(), 1.0f)
          .Serialize();
  ASSERT_EQ(nng_send(socket, request.data(), request.size(), 0), 0);
  begun.get_future().wait();

  projectairsim::Simulator::StopScene(scene);
  projectairsim::Simulator::UnloadScene(scene);
  EXPECT_FALSE(is_alive.expired());
  end.set_value();
  nng_close(socket);
  services.Stop();
}

TEST(Scene, ReportsEachStepOnceEverythingHasMoved) {
  json config = R"({
    "id": "a",
    "clock": {"type": "steppable", "step-ns": 3000000}
  })"_json;
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);

  std::vector<std::string> order;
  std::vector<TimeNano> times;
  scene.SetCallbackPhysicsStep(
      [&](TimeNano) { order.push_back("moved"); });
  scene.SetCallbackPhysicsSetWrenches([]() {});
  scene.SetCallbackStepFinished([&](TimeNano sim_time) {
    order.push_back("finished");
    times.push_back(sim_time);
  });

  const auto start = projectairsim::SimClock::Get()->NowSimNanos();
  scene.ExternalTick();
  scene.ExternalTick();

  EXPECT_EQ(order, (std::vector<std::string>{"moved", "finished", "moved",
                                             "finished"}));
  EXPECT_EQ(times, (std::vector<TimeNano>{start + 3000000,
                                                         start + 6000000}));
}

// Asks a running simulator to call a method, like the Python client does.
json Call(nng_socket socket, const std::string& method, const json& params) {
  const auto request =
      projectairsim::RequestMessage(1, method, params, 1.0f).Serialize();
  void* reply = nullptr;
  size_t size = 0;
  EXPECT_EQ(
      nng_send(socket, const_cast<char*>(request.data()), request.size(), 0),
      0);
  EXPECT_EQ(nng_recv(socket, &reply, &size, NNG_FLAG_ALLOC), 0);
  if (reply == nullptr) return nullptr;
  projectairsim::ResponseSuccessMessage response;
  response.Deserialize(std::string(static_cast<char*>(reply), size));
  nng_free(reply, size);
  return response.GetResult();
}

TEST(Scene, RepliesOnlyOnceTheLastStepIsFinished) {
  // The clock already shows the new time while a step is still being worked
  // out. Whoever waits for that time must also get the state that belongs to
  // it.
  const int port = 18993;
  projectairsim::ServiceManager services(
      projectairsim::Simulator::MakeLogger());
  services.Load({{"ip", "127.0.0.1"}, {"port", port}});
  json config = R"({
    "id": "slow",
    "clock": {"type": "steppable", "step-ns": 3000000,
              "real-time-update-rate": 100000, "pause-on-start": true}
  })"_json;
  auto scene = projectairsim::Simulator::MakeScene(services);
  projectairsim::Simulator::LoadScene(scene, config);

  std::atomic<int> finished{0};
  scene.SetCallbackPhysicsStep([](TimeNano) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  });
  scene.SetCallbackPhysicsSetWrenches([]() {});
  scene.SetCallbackStepFinished([&](TimeNano) { ++finished; });
  projectairsim::Simulator::StartScene(scene);
  services.Start();

  nng_socket socket = NNG_SOCKET_INITIALIZER;
  ASSERT_EQ(nng_req0_open(&socket), 0);
  nng_socket_set_ms(socket, NNG_OPT_RECVTIMEO, 5000);
  const auto url = "tcp://127.0.0.1:" + std::to_string(port);
  ASSERT_EQ(nng_dial(socket, url.c_str(), nullptr, 0), 0);

  const auto start = projectairsim::SimClock::Get()->NowSimNanos();
  const std::string scene_path = "/slow/";
  Call(socket, scene_path + "Step", {{"dt_ns", 6000000}});
  EXPECT_EQ(finished, 2);
  Call(socket, scene_path + "ContinueForSimTime",
       {{"delta_time", 6000000}, {"wait_until_complete", true}});
  EXPECT_EQ(finished, 4);
  Call(socket, scene_path + "ContinueUntilSimTime",
       {{"target_time", start + 15000000}, {"wait_until_complete", true}});
  EXPECT_EQ(finished, 5);
  Call(socket, scene_path + "ContinueForNSteps",
       {{"n_steps", 2}, {"wait_until_complete", true}});
  EXPECT_EQ(finished, 7);
  Call(socket, scene_path + "ContinueForSingleStep",
       {{"wait_until_complete", true}});
  EXPECT_EQ(finished, 8);

  nng_close(socket);
  services.Stop();
  projectairsim::Simulator::StopScene(scene);
}

TEST(Scene, EndsTheRunningRequestsWhenItStops) {
  // What a request uses goes away together with the scene.
  const int port = 18988;
  projectairsim::ServiceManager services(
      projectairsim::Simulator::MakeLogger());
  services.Load({{"ip", "127.0.0.1"}, {"port", port}});
  json config = R"({
    "id": "long",
    "clock": {"type": "steppable", "step-ns": 3000000,
              "real-time-update-rate": 3000000, "pause-on-start": true}
  })"_json;
  auto scene = projectairsim::Simulator::MakeScene(services);
  projectairsim::Simulator::LoadScene(scene, config);
  projectairsim::Simulator::StartScene(scene);
  services.Start();

  nng_socket socket = NNG_SOCKET_INITIALIZER;
  ASSERT_EQ(nng_req0_open(&socket), 0);
  nng_socket_set_ms(socket, NNG_OPT_RECVTIMEO, 5000);
  const auto url = "tcp://127.0.0.1:" + std::to_string(port);
  ASSERT_EQ(nng_dial(socket, url.c_str(), nullptr, 0), 0);
  const json an_hour = {{"delta_time", 3600000000000},
                        {"wait_until_complete", true}};
  std::string request = projectairsim::RequestMessage(
                            1, "/long/ContinueForSimTime", an_hour, 1.0f)
                            .Serialize();
  ASSERT_EQ(nng_send(socket, request.data(), request.size(), 0), 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  projectairsim::Simulator::StopScene(scene);
  EXPECT_TRUE(services.WaitForRequests(std::chrono::milliseconds(0)));

  void* reply = nullptr;
  size_t size = 0;
  EXPECT_EQ(nng_recv(socket, &reply, &size, NNG_FLAG_ALLOC), 0);
  if (reply != nullptr) nng_free(reply, size);
  nng_close(socket);
  services.Stop();
}

TEST(Scene, LetsItsScannersLookAround) {
  auto scene = LoadSceneWithSensors(json::array({MakeScanner()}));
  auto* surroundings = scene.LetSensorsLookAround();
  ASSERT_NE(surroundings, nullptr);
  const auto scans = GetScans(&scene, 334, 10);  // a bit more than 1 s

  ASSERT_EQ(scans.size(), 10u);
  const auto& world = *scene.GetWorld();
  ASSERT_EQ(world.movers.size(), 1u);
  auto& person =
      static_cast<projectairsim::EnvActor&>(scene.GetEnvActors()[0].get());
  int of_person = 0, of_ground = 0;
  for (const auto& scan : scans) {
    const auto pose = scan.GetPose();
    EXPECT_NEAR(pose.position.z(), -2.0f, 1e-6f);
    const auto points = scan.GetPointCloud();
    const auto labels = scan.GetSegmentationCloud();
    const auto channels = scan.GetLaserIndexCloud();
    ASSERT_GT(labels.size(), 5000u);
    person.UpdateKinematics(1e-9 * scan.GetTimeStamp());
    const auto place = person.GetKinematics().pose.position;
    const int label_of_person = surroundings->GetThings().GetLabel(
        surroundings->GetThings().Add(world.movers[0].name));
    for (size_t i = 0; i < labels.size(); ++i) {
      const projectairsim::Vector3 point =
          pose.position +
          pose.orientation * projectairsim::Vector3(points[3 * i],
                                                    points[3 * i + 1],
                                                    points[3 * i + 2]);
      if (labels[i] == label_of_person) {
        ++of_person;
        // They walk on during the scan
        EXPECT_LT((point - place).head<2>().norm(),
                  world.movers[0].radius + 0.3);
      }
      if (channels[i] == 18) {  // straight down
        ++of_ground;
        EXPECT_NEAR(point.z(), world.GetFloor(point.x(), point.y()), 1e-4);
      }
    }
  }
  EXPECT_GT(of_person, 20);
  EXPECT_EQ(of_ground, 10000);
}

namespace {

int CountLabel(const projectairsim::LidarMessage& scan, int label) {
  const auto labels = scan.GetSegmentationCloud();
  return static_cast<int>(std::count(labels.begin(), labels.end(), label));
}

}  // namespace

TEST(Scene, CanOfferTheLensesOfItsCameras) {
  const auto eye = R"({ "id": "Eye", "type": "camera", "enabled": true,
      "parent-link": "Frame", "capture-interval": 0.1,
      "capture-settings": [ { "image-type": 0, "width": 200, "height": 100,
        "fov-degrees": 90, "capture-enabled": true } ],
      "lens-calibration": { "image-width": 400, "image-height": 200,
        "camera-matrix": [300, 0, 199.5, 0, 300, 99.5, 0, 0, 1],
        "distortion-model": "plumb_bob",
        "distortion-coefficients": [-0.2, 0, 0, 0] },
      "origin": { "xyz": "0 0 0", "rpy-deg": "0 0 0" } })"_json;
  auto scene = LoadSceneWithSensors(json::array({MakeScanner(), eye}));
  auto& robot = static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
  auto& camera =
      static_cast<projectairsim::Camera&>(robot.GetSensors()[1].get());
  const auto get_k1 = [&] {
    return camera.GetLens(projectairsim::ImageType::kScene).GetDistortion()[0];
  };
  EXPECT_EQ(get_k1(), 0.0);
  scene.OfferLenses();
  EXPECT_EQ(get_k1(), -0.2);
}

TEST(Scene, CanGiveEachObjectItsOwnId) {
  auto scene = LoadSceneWithSensors(json::array({MakeScanner()}), true, "gap",
                                    {{"unique-ids", true}});
  scene.OfferSegmentationIds();
  ASSERT_NE(scene.LetSensorsLookAround(), nullptr);
  const auto ids = scene.GetSegmentationIds();
  const auto& world = *scene.GetWorld();
  EXPECT_EQ(ids->Get("Ground"), 1);
  int id = 1;
  ASSERT_GT(world.things.size(), 3u);
  for (const auto& thing : world.things) EXPECT_EQ(ids->Get(thing.name), ++id);
  EXPECT_EQ(ids->Get(world.movers[0].name), ++id);
  EXPECT_EQ(ids->Get("Drone1"), ++id);
  EXPECT_EQ(ids->GetAll().size(), static_cast<size_t>(id));

  // Its laser scanner tells them, and notices when somebody sets another one
  int step = 0;
  const auto scans = GetScans(&scene, 101, 3, [&](TimeNano) {
    if (++step == 50) ids->Set("Ground", 5000, false);
  });
  ASSERT_EQ(scans.size(), 3u);
  EXPECT_GT(CountLabel(scans[0], 1), 5000);
  EXPECT_EQ(CountLabel(scans[0], 5000), 0);
  EXPECT_GT(CountLabel(scans[1], 1), 1000);
  EXPECT_GT(CountLabel(scans[1], 5000), 1000);
  EXPECT_EQ(CountLabel(scans[2], 1), 0);
  EXPECT_GT(CountLabel(scans[2], 5000), 5000);
  int others = 0;
  for (int i = 2; i <= id; ++i) others += CountLabel(scans[2], i);
  EXPECT_GT(others, 100);
  EXPECT_EQ(others + CountLabel(scans[2], 5000),
            static_cast<int>(scans[2].GetSegmentationCloud().size()));
}

TEST(Scene, HidesObjectsFromChosenSensors) {
  const auto load = [](json sensor, bool hides) {
    if (hides) sensor["hidden-objects"] = {"Gr*nd"};
    return LoadSceneWithSensors(json::array({sensor}));
  };
  for (const bool hides : {false, true}) {
    auto scene = load(MakeScanner(), hides);
    auto& things = scene.LetSensorsLookAround()->GetThings();
    const auto scans = GetScans(&scene, 34, 1);
    ASSERT_EQ(scans.size(), 1u);
    const int of_ground =
        CountLabel(scans[0], things.GetLabel(things.Add("Ground")));
    const int all = static_cast<int>(scans[0].GetSegmentationCloud().size());
    EXPECT_GT(all - of_ground, 100);
    if (hides)
      EXPECT_EQ(of_ground, 0);
    else
      EXPECT_GT(of_ground, 5000);

    auto low = load(MakeAltimeter(), hides);
    ASSERT_NE(low.LetSensorsLookAround(), nullptr);
    const auto distances = GetMessages<projectairsim::DistanceSensorMessage>(
        &low, "Altimeter/distance_sensor", 10, 1);
    ASSERT_FALSE(distances.empty());
    const float distance = distances[0].GetCurrentDistance();
    if (hides)
      EXPECT_EQ(distance, std::numeric_limits<float>::infinity());
    else
      EXPECT_NEAR(distance, 1.75, 1e-3);

    auto slow = load(MakeFlowSensor(), hides);
    ASSERT_NE(slow.LetSensorsLookAround(), nullptr);
    const auto flows = GetMessages<projectairsim::OpticalFlowMessage>(
        &slow, "Flow/optical_flow", 10, 1);
    ASSERT_FALSE(flows.empty());
    EXPECT_EQ(flows[0].GetQuality() > 0, !hides);
  }
}

TEST(Scene, CanLabelOnlyChosenObjects) {
  for (const json& nothing :
       {json::object(), json{{"initialize-ids", false}}}) {
    auto scene = LoadSceneWithSensors(json::array({MakeScanner()}), true, "gap",
                                      nothing);
    scene.OfferSegmentationIds();
    ASSERT_NE(scene.LetSensorsLookAround(), nullptr);
    const auto ids = scene.GetSegmentationIds();
    EXPECT_TRUE(ids->GetAll().empty());
    EXPECT_TRUE(ids->Set("ground", 7, true));
    const auto scans = GetScans(&scene, 34, 1);
    ASSERT_EQ(scans.size(), 1u);
    EXPECT_GT(CountLabel(scans[0], 7), 5000);
    EXPECT_GT(CountLabel(scans[0], -1), 100);
    EXPECT_EQ(CountLabel(scans[0], 7) + CountLabel(scans[0], -1),
              static_cast<int>(scans[0].GetSegmentationCloud().size()));
  }
}

namespace {

// Asks where a robot is before the rays are followed, as the physics world
// does, and checks that all of them start on its way
class AsksForTheWay : public projectairsim::RayTarget {
 public:
  explicit AsksForTheWay(const projectairsim::Robot& robot) : robot_(robot) {}

  void Prepare(const Eigen::AlignedBox3d&) override {
    way_ = robot_.GetLastWay();
    places_.push_back(way_.end.position.x());
  }
  void Find(const projectairsim::Ray& ray, const projectairsim::HiddenThings&,
            projectairsim::RayHit*) const override {
    const projectairsim::Vector3 place =
        way_.end.position + static_cast<float>(ray.still_to_come) *
                                (way_.start.position - way_.end.position);
    if ((ray.from.cast<float>() - place).norm() < 1e-5f) ++ray_count_;
  }

  // Where it was after each step in which it was asked for
  const std::vector<float>& GetPlaces() const { return places_; }
  int CountRaysFromThere() const { return ray_count_; }

 private:
  const projectairsim::Robot& robot_;
  projectairsim::Robot::Way way_;
  std::vector<float> places_;
  mutable std::atomic<int> ray_count_ = 0;
};

}  // namespace

// Hangs if a robot can't be asked where it is while it updates its sensors
TEST(Scene, LetsScannersAskWhereTheirOwnRobotIs) {
  auto scene = LoadSceneWithSensors(json::array({MakeScanner()}));
  auto* surroundings = scene.LetSensorsLookAround();
  ASSERT_NE(surroundings, nullptr);
  auto& robot = static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
  auto asker = std::make_shared<AsksForTheWay>(robot);
  surroundings->Add(asker);

  // It flies 3 cm to the north in each step, which are 10 m/s
  std::vector<float> places;
  uint64_t version = 0;
  const auto fly = [&](TimeNano) {
    auto kinematics = robot.GetKinematicsForStep(&version);
    kinematics.pose.position.x() += 0.03f;
    places.push_back(kinematics.pose.position.x());
    robot.UpdateKinematicsAfterStep(kinematics, 0, &version);
  };
  EXPECT_EQ(GetScans(&scene, 34, 1, fly).size(), 1u);
  EXPECT_EQ(places.size(), 34u);
  EXPECT_EQ(asker->GetPlaces(), places);
  EXPECT_EQ(asker->CountRaysFromThere(), 19380);  // 190,000 per second
}

TEST(Scene, LooksAroundOnlyWhileSomebodyListens) {
  auto scene = LoadSceneWithSensors(json::array({MakeScanner()}), false);
  auto* surroundings = scene.LetSensorsLookAround();
  ASSERT_NE(surroundings, nullptr);
  auto asker = std::make_shared<AsksForTheWay>(
      static_cast<projectairsim::Robot&>(scene.GetActors()[0].get()));
  surroundings->Add(asker);
  EXPECT_TRUE(GetScans(&scene, 34, 0).empty());
  EXPECT_TRUE(asker->GetPlaces().empty());
}

TEST(Scene, LeavesTheLookingToOthersUnlessItIsTold) {
  auto scene = LoadSceneWithSensors(json::array({MakeScanner()}));
  EXPECT_TRUE(GetScans(&scene, 100, 0).empty());
}

TEST(Scene, LetsItsDistanceSensorsMeasure) {
  using projectairsim::DistanceSensorMessage;
  auto scene = LoadSceneWithSensors(json::array({MakeAltimeter()}));
  ASSERT_NE(scene.LetSensorsLookAround(), nullptr);

  const auto measured = GetMessages<DistanceSensorMessage>(
      &scene, "Altimeter/distance_sensor", 34, 5);

  ASSERT_EQ(measured.size(), 5u);  // in 102 ms
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(measured[i].GetTimeStamp(), (i + 1) * 20000000);
    EXPECT_NEAR(measured[i].GetCurrentDistance(), 1.75, 0.01);
    EXPECT_NEAR(measured[i].GetPose().position.z(), -1.75, 1e-5);
  }
}

// Flight controllers ask for the latest measurement instead of listening.
TEST(Scene, MeasuresDistancesForFlightControllersToo) {
  using projectairsim::DistanceSensorMessage;
  auto scene = LoadSceneWithSensors(json::array({MakeAltimeter()}), false);
  scene.LetSensorsLookAround();
  auto& robot = static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
  auto sensor =
      static_cast<projectairsim::DistanceSensor&>(robot.GetSensors()[0].get());
  EXPECT_EQ(sensor.getOutput().GetTimeStamp(), 0);

  EXPECT_TRUE(GetMessages<DistanceSensorMessage>(
                  &scene, "Altimeter/distance_sensor", 34, 0)
                  .empty());

  EXPECT_EQ(sensor.getOutput().GetTimeStamp(), 100000000);
  EXPECT_NEAR(sensor.getOutput().GetCurrentDistance(), 1.75, 0.01);
}

namespace {

// Lets a robot fly a scene to the north at this speed in m/s
std::function<void(TimeNano)> FlyNorth(projectairsim::Robot* robot,
                                       float speed) {
  auto version = std::make_shared<uint64_t>(0);
  return [robot, speed, version](TimeNano) {
    auto kinematics = robot->GetKinematicsForStep(version.get());
    kinematics.pose.position.x() += speed * 0.003f;
    robot->UpdateKinematicsAfterStep(kinematics, 0, version.get());
  };
}

}  // namespace

TEST(Scene, LetsItsGpsHearSatellites) {
  auto gps = R"({"id": "GPS", "type": "gps", "enabled": true,
                 "parent-link": "Frame", "update-frequency": 10,
                 "eph-time-constant": 0.01})"_json;
  const auto get_fix = [&gps](const std::string& world) {
    auto scene = LoadSceneWithSensors(json::array({gps}), true, world);
    EXPECT_EQ(scene.LetSensorsLookAround() != nullptr,
              gps.contains("needs-open-sky"));
    const auto fixes =
        GetMessages<projectairsim::GpsMessage>(&scene, "GPS/gps", 68, 3);
    EXPECT_EQ(fixes.size(), 3u);  // the first one at once
    return fixes.back();
  };
  EXPECT_EQ(get_fix("rooms").GetFixType(), 3);
  gps["needs-open-sky"] = true;
  EXPECT_EQ(get_fix("rooms").GetFixType(), 0);
  const auto outside = get_fix("gap");
  EXPECT_EQ(outside.GetFixType(), 3);
  EXPECT_GT(outside.GetSatellitesUsed(), 8);
}

TEST(Scene, LetsItsFlowSensorsMeasure) {
  using projectairsim::OpticalFlowMessage;
  auto sensor = MakeFlowSensor();
  auto scene = LoadSceneWithSensors(json::array({sensor}));
  ASSERT_NE(scene.LetSensorsLookAround(), nullptr);
  auto& robot = static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());

  const auto measured = GetMessages<OpticalFlowMessage>(
      &scene, "Flow/optical_flow", 34, 5, FlyNorth(&robot, 7));

  ASSERT_EQ(measured.size(), 5u);  // in 102 ms
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(measured[i].GetTimeStamp(), (i + 1) * 20000000);
    EXPECT_FLOAT_EQ(measured[i].GetIntegrationTime(), 0.02f);
    // It flies 7 m/s, 1.75 m above the ground, and faces 20 degrees to the
    // right of north
    const double flow = 0.02 * 7 / 1.75, angle = 20 * M_PI / 180;
    EXPECT_NEAR(measured[i].GetFlowX(), flow * std::sin(angle), 1e-3);
    EXPECT_NEAR(measured[i].GetFlowY(), flow * std::cos(angle), 1e-3);
    EXPECT_EQ(measured[i].GetQuality(), 255);
  }

  // The other settings, and nobody listens
  sensor["report-frequency"] = 10;
  sensor["fov-degrees"] = 90;
  sensor["scale-factor"] = 2;
  const auto measure = [&]() {
    auto scene = LoadSceneWithSensors(json::array({sensor}), false);
    scene.LetSensorsLookAround();
    auto& robot =
        static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
    const auto& flow = static_cast<projectairsim::OpticalFlowSensor&>(
        robot.GetSensors()[0].get());
    EXPECT_EQ(flow.getOutput().GetTimeStamp(), 0);
    EXPECT_TRUE(GetMessages<OpticalFlowMessage>(&scene, "Flow/optical_flow", 34,
                                                0, FlyNorth(&robot, 7))
                    .empty());
    EXPECT_EQ(flow.GetOpticalFlowSettings().fov_deg, 90);
    EXPECT_EQ(flow.getOutput().GetTimeStamp(), 100000000);
    EXPECT_FLOAT_EQ(flow.getOutput().GetIntegrationTime(), 0.1f);
    return flow.getOutput();
  };
  EXPECT_NEAR(measure().GetFlowX(), 2 * 0.4 * std::sin(20 * M_PI / 180), 5e-3);
  sensor["flow-noise-sigma"] = 1;
  const float noisy = measure().GetFlowX();
  EXPECT_GT(std::abs(noisy - 2 * 0.4 * std::sin(20 * M_PI / 180)), 1e-3);
  EXPECT_EQ(measure().GetFlowX(), noisy);
  sensor["noise-seed"] = 5;
  EXPECT_NE(measure().GetFlowX(), noisy);
  sensor["max-flow-rate"] = 3.9;
  EXPECT_EQ(measure().GetQuality(), 0);
  sensor["max-flow-rate"] = 10;
  EXPECT_EQ(measure().GetQuality(), 255);
  sensor["min-distance"] = 1.8;
  EXPECT_EQ(measure().GetQuality(), 0);
}

TEST(Scene, TellsIfFlowSensorsCannotWork) {
  const auto count = []() {
    return projectairsim::Simulator::CountLogged("[Flow]");
  };
  auto sensor = MakeFlowSensor();
  {
    // Nobody lets it look around
    auto scene = LoadSceneWithSensors(json::array({sensor}));
    EXPECT_TRUE(GetMessages<projectairsim::OpticalFlowMessage>(
                    &scene, "Flow/optical_flow", 34, 0)
                    .empty());
    EXPECT_EQ(count(), 1);
  }
  for (const float angle : {0.0f, -5.0f, 130.0f}) {
    const int before = count();
    sensor["fov-degrees"] = angle;
    auto scene = LoadSceneWithSensors(json::array({sensor}));
    EXPECT_EQ(count(), before + 1);
    auto& robot =
        static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
    const auto& flow = static_cast<projectairsim::OpticalFlowSensor&>(
        robot.GetSensors()[0].get());
    EXPECT_EQ(flow.GetOpticalFlowSettings().fov_deg, 42);
  }
}

TEST(Scene, LooksAroundOnlyIfASensorNeedsIt) {
  auto scene = LoadSceneWithSensors(json::array());
  EXPECT_EQ(scene.LetSensorsLookAround(), nullptr);

  auto altimeter = MakeAltimeter();
  altimeter["enabled"] = false;
  auto other_scene = LoadSceneWithSensors(json::array({altimeter}));
  EXPECT_EQ(other_scene.LetSensorsLookAround(), nullptr);
}
