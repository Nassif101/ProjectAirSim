// Copyright (C) Microsoft Corporation.
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for airspeed sensors

#include <cmath>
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

namespace {

// A sensor without random errors that flies level to the north
class AirspeedFlight {
 public:
  explicit AirspeedFlight(const json& settings = json::object())
      : sensor_(projectairsim::Robot::MakeAirspeed("Airspeed1", true, "Link")),
        environment_(projectairsim::Vector3::Zero(),
                     projectairsim::HomeGeoPoint(
                         projectairsim::GeoPoint(0.0, 0.0, 0.0f))) {
    json config = projectairsim::Robot::GetBasicAirspeedConfig();
    config["pressure-factor-sigma"] = 0;
    config["uncorrelated-noise-sigma"] = 0;
    config.update(settings);
    projectairsim::Robot::LoadAirspeed(sensor_, config);
    projectairsim::Robot::StartAirspeed(sensor_, body_, environment_);
  }

  // What it tells after another step at this speed and height
  float Measure(float speed, float height = 0.0f) {
    body_.twist.linear.x() = speed;
    body_.pose.position.x() += speed * 0.003f;
    body_.pose.position.z() = -height;
    environment_.SetPosition(body_.pose.position);
    sensor_.Update(time_ += 3000000, 3000000);
    return sensor_.getOutput().getData()["diff_pressure"];
  }

  void SetFault(const std::string& fault,
                const std::vector<float>& drift = {}) {
    sensor_.SetFault(fault, 0, drift);
  }

  void JumpTo(float north) { body_.pose.position.x() = north; }

  float GetPressureAround() const { return environment_.env_info.air_pressure; }

 private:
  projectairsim::AirspeedSensor sensor_;
  projectairsim::Kinematics body_;
  projectairsim::Environment environment_;
  TimeNano time_ = 0;
};

// Of the air that an aircraft with this speed stops, at sea level
constexpr float kAt18 = 198.59f;  // Pa, at 18 m/s

}  // namespace

TEST(Airspeed, TellsThePressureOfTheAirThatItStops) {
  AirspeedFlight flight;
  EXPECT_FLOAT_EQ(flight.Measure(0), 0);
  EXPECT_NEAR(flight.Measure(18), kAt18, 0.05);
  EXPECT_NEAR(flight.Measure(9), kAt18 / 4, 0.1);
  // From behind, no air flows into the tube
  EXPECT_FLOAT_EQ(flight.Measure(-18), 0);
  // The air is thinner up there
  EXPECT_NEAR(flight.Measure(18, 2000), kAt18 * 0.8217, 0.5);

  projectairsim::Environment::wind_velocity = {-8, 0, 0};
  EXPECT_NEAR(flight.Measure(10), kAt18, 0.05);
  projectairsim::Environment::wind_velocity.setZero();
}

TEST(Airspeed, DoesNotDependOnThePlace) {
  AirspeedFlight flight;
  // Such a number of metres has only three digits behind the point
  flight.JumpTo(10000);
  for (int i = 0; i < 100; ++i) EXPECT_NEAR(flight.Measure(18), kAt18, 0.05);
  // A client may put it somewhere else
  flight.JumpTo(-500);
  EXPECT_NEAR(flight.Measure(18), kAt18, 0.05);
}

TEST(Airspeed, CanBeABitOff) {
  AirspeedFlight slow({{"scale-factor", 0.9}});
  EXPECT_NEAR(slow.Measure(20), kAt18, 0.1);
  AirspeedFlight shifted({{"pressure-offset", -12.5}});
  EXPECT_FLOAT_EQ(shifted.Measure(0), -12.5);
  EXPECT_NEAR(shifted.Measure(18), kAt18 - 12.5, 0.05);
  // The sensor itself is not where the tube is
  AirspeedFlight both({{"scale-factor", 0.9}, {"pressure-offset", 7}});
  EXPECT_NEAR(both.Measure(20), kAt18 + 7, 0.1);
}

TEST(Airspeed, ABlockedTubeKeepsItsPressure) {
  AirspeedFlight flight;
  flight.Measure(18, 100);
  const float before = flight.Measure(18, 100);
  const float around = flight.GetPressureAround();
  flight.SetFault("block");
  EXPECT_NEAR(flight.Measure(10, 100), before, 0.01);
  EXPECT_NEAR(flight.Measure(25, 100), before, 0.01);

  // It seems to get faster when it climbs, whatever its speed is
  const float higher = flight.Measure(10, 150);
  EXPECT_NEAR(higher, before + around - flight.GetPressureAround(), 0.01);
  EXPECT_NEAR(higher - before, 50 * 11.9, 5);
  EXPECT_NEAR(flight.Measure(10, 50) - before, -50 * 11.9, 5);

  flight.SetFault("none");
  EXPECT_NEAR(flight.Measure(18), kAt18, 0.05);
  // The next time it holds the air of that moment
  flight.SetFault("block");
  EXPECT_NEAR(flight.Measure(0), kAt18, 0.05);
}

TEST(Airspeed, OnlyABlockedTubeKeepsItsPressure) {
  AirspeedFlight flight;
  flight.Measure(18);
  flight.SetFault("drift", {10});
  float slow = 0;
  for (int i = 0; i < 1000; ++i) slow = flight.Measure(9);
  EXPECT_NEAR(slow, kAt18 / 4 + 30, 0.1);
  EXPECT_NEAR(flight.Measure(18), kAt18 + 30, 0.1);
}

TEST(Airspeed, CanBeBlockedFromTheStart) {
  AirspeedFlight flight;
  flight.SetFault("block");
  EXPECT_NEAR(flight.Measure(18), kAt18, 0.05);
  EXPECT_NEAR(flight.Measure(0), kAt18, 0.05);
}
