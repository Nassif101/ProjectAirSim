// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for IMU sensors

#include <string>
#include <vector>

#include "core_sim/config_json.hpp"
#include "core_sim/environment.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/sensors/airspeed.hpp"
#include "core_sim/sensors/sensor.hpp"
#include "core_sim/service_manager.hpp"
#include "gtest/gtest.h"
#include "state_manager.hpp"
#include "topic_manager.hpp"

namespace microsoft {
namespace projectairsim {

class Robot {
 public:
  static AirspeedSensor MakeAirspeed(const std::string& id, bool is_enabled,
                                     const std::string& parent_link) {
    auto logger_callback = [](const std::string& component, LogLevel level,
                              const std::string& message) {};
    Logger logger(logger_callback);
    const std::string& parent_topic_path = "/airspeed_test_topic";
    return AirspeedSensor(id, is_enabled, parent_link, logger,
                          TopicManager(logger), parent_topic_path,
                          ServiceManager(logger), StateManager(logger));
  }

  static void LoadAirspeed(AirspeedSensor& airspeedsensor,
                           ConfigJson config_json) {
    airspeedsensor.Load(config_json);
  }

  static void StartAirspeed(AirspeedSensor& airspeedsensor,
                            const Kinematics& kinematics,
                            const Environment& environment) {
    airspeedsensor.Initialize(kinematics, environment);
  }

  static json GetBasicAirspeedConfig() {
    json config = R"({
      "id": "Airspeed1",
      "type": "airspeed",
      "enabled": true,
      "parent-link": "ParentLink"
    })"_json;
    return config;
  }
};

}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;
using json = nlohmann::json;

TEST(Airspeed, SetsAirspeedID) {
  // General description:
  // Verifies sets airspeed id for Airspeed.
  // Arrange: prepare context for `const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();`.
  const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();
  const auto& id = airspeed_json["id"];
  const auto& is_enabled = airspeed_json["enabled"];
  const auto& parent_link = airspeed_json["parent-link"];
  // Act: run `auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);`.
  auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(airspeed.GetId(), std::string("Airspeed1"));`.
  EXPECT_EQ(airspeed.GetId(), std::string("Airspeed1"));
}

TEST(Airspeed, SetsSensorType) {
  // General description:
  // Verifies sets sensor type for Airspeed.
  // Arrange: prepare context for `const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();`.
  const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();
  const auto& id = airspeed_json["id"];
  const auto& is_enabled = airspeed_json["enabled"];
  const auto& parent_link = airspeed_json["parent-link"];
  // Act: run `auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);`.
  auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(airspeed.GetType(), projectairsim::SensorType::kAirspeed);`.
  EXPECT_EQ(airspeed.GetType(), projectairsim::SensorType::kAirspeed);
}

TEST(Airspeed, SetsIsEnabled) {
  // General description:
  // Verifies sets is enabled for Airspeed.
  // Arrange: prepare context for `const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();`.
  const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();
  const auto& id = airspeed_json["id"];
  auto is_enabled = airspeed_json["enabled"];
  const auto& parent_link = airspeed_json["parent-link"];
  // Act: run `auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);`.
  auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(airspeed.IsEnabled(), true);`.
  EXPECT_EQ(airspeed.IsEnabled(), true);
  is_enabled = false;
  airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);
  EXPECT_EQ(airspeed.IsEnabled(), false);
}

TEST(Airspeed, SetsParentLink) {
  // General description:
  // Verifies sets parent link for Airspeed.
  // Arrange: prepare context for `const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();`.
  const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();
  const auto& id = airspeed_json["id"];
  const auto& is_enabled = airspeed_json["enabled"];
  auto parent_link = airspeed_json["parent-link"];
  // Act: run `auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);`.
  auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(airspeed.GetParentLink(), std::string("ParentLink"));`.
  EXPECT_EQ(airspeed.GetParentLink(), std::string("ParentLink"));
  parent_link = std::string("NEW-PARENT-LINK-123");
  airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);
  EXPECT_EQ(airspeed.GetParentLink(), parent_link);
}

TEST(Airspeed, LoadsAirspeed) {
  // General description:
  // Verifies loads airspeed for Airspeed.
  // Arrange: prepare context for `const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();`.
  const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();
  const auto& id = airspeed_json["id"];
  const auto& is_enabled = airspeed_json["enabled"];
  const auto& parent_link = airspeed_json["parent-link"];
  auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);
  // Act: run `projectairsim::Robot::LoadAirspeed(airspeed, airspeed_json);`.
  projectairsim::Robot::LoadAirspeed(airspeed, airspeed_json);
  // Assert: check result from `EXPECT_EQ(airspeed.IsLoaded(), true);`.
  EXPECT_EQ(airspeed.IsLoaded(), true);
}

TEST(Airspeed, SetsIsLoaded) {
  // General description:
  // Verifies sets is loaded for Airspeed.
  // Arrange: prepare context for `const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();`.
  const auto airspeed_json = projectairsim::Robot::GetBasicAirspeedConfig();
  const auto& id = airspeed_json["id"];
  const auto& is_enabled = airspeed_json["enabled"];
  const auto& parent_link = airspeed_json["parent-link"];
  // Act: run `auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);`.
  auto airspeed = projectairsim::Robot::MakeAirspeed(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(airspeed.IsLoaded(), false);`.
  EXPECT_EQ(airspeed.IsLoaded(), false);
  projectairsim::Robot::LoadAirspeed(airspeed, airspeed_json);
  EXPECT_EQ(airspeed.IsLoaded(), true);
}

TEST(Airspeed, LoadsNoiseSettings) {
  // General description:
  // Verifies the noise settings are read under the names that the robot config
  // schema and the sample configs use.
  // Arrange: a config with noise settings that differ from the defaults.
  auto config = projectairsim::Robot::GetBasicAirspeedConfig();
  config["pressure-factor-sigma"] = 0.5;
  config["uncorrelated-noise-sigma"] = 7.0;
  auto airspeed =
      projectairsim::Robot::MakeAirspeed("Airspeed1", true, "ParentLink");
  // Act: load it.
  projectairsim::Robot::LoadAirspeed(airspeed, config);
  // Assert: the settings are used.
  const auto& settings = airspeed.GetAirspeedSettings();
  EXPECT_FLOAT_EQ(settings.pressure_factor_sigma, 0.5f);
  EXPECT_FLOAT_EQ(settings.uncorrelated_noise_sigma, 7.0f);
}

TEST(Airspeed, HasItsOwnRandomErrors) {
  // General description:
  // Verifies runs can be repeated, and that other seeds and other sensors get
  // other errors.
  auto errors = [](int seed, const std::string& id) {
    json config = projectairsim::Robot::GetBasicAirspeedConfig();
    config["noise-seed"] = seed;
    auto sensor = projectairsim::Robot::MakeAirspeed(id, true, "ParentLink");
    projectairsim::Robot::LoadAirspeed(sensor, config);
    const projectairsim::Kinematics kinematics;
    const projectairsim::Environment environment(
        projectairsim::Vector3::Zero(),
        projectairsim::HomeGeoPoint(
            projectairsim::GeoPoint(47.641468, -122.140165, 122.0)));
    projectairsim::Robot::StartAirspeed(sensor, kinematics, environment);
    std::vector<double> values;
    for (int i = 0; i < 10; ++i) {
      sensor.Update(i * 3000000, 3000000);
      values.push_back(sensor.getOutput().getData()["diff_pressure"]);
    }
    return values;
  };
  EXPECT_EQ(errors(1, "Airspeed1"), errors(1, "Airspeed1"));
  EXPECT_NE(errors(1, "Airspeed1"), errors(2, "Airspeed1"));
  EXPECT_NE(errors(1, "Airspeed1"), errors(1, "Airspeed2"));
}
