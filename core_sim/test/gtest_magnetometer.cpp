// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for Magnetometer sensors

#include <string>
#include <vector>

#include "core_sim/config_json.hpp"
#include "core_sim/environment.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/sensors/magnetometer.hpp"
#include "core_sim/sensors/sensor.hpp"
#include "core_sim/service_manager.hpp"
#include "gtest/gtest.h"
#include "state_manager.hpp"
#include "topic_manager.hpp"

namespace microsoft {
namespace projectairsim {

class Robot {
 public:
  static Magnetometer MakeMagnetometer(const std::string& id, bool is_enabled,
                                       const std::string& parent_link) {
    auto logger_callback = [](const std::string& component, LogLevel level,
                              const std::string& message) {};
    Logger logger(logger_callback);
    const std::string& parent_topic_path = "/magnetometer_test_topic";
    return Magnetometer(id, is_enabled, parent_link, logger,
                        TopicManager(logger), parent_topic_path,
                        ServiceManager(logger), StateManager(logger));
  }

  static void LoadMagnetometer(Magnetometer& magnetometer,
                               ConfigJson config_json) {
    magnetometer.Load(config_json);
  }

  static void StartMagnetometer(Magnetometer& magnetometer,
                                const Kinematics& kinematics,
                                const Environment& environment) {
    magnetometer.Initialize(kinematics, environment);
  }

  static nlohmann::json GetBasicMagnetometerConfig() {
    nlohmann::json config = R"({
      "id": "Magnetometer1",
      "type": "magnetometer",
      "enabled": true,
      "parent-link": "ParentLink"
    })"_json;
    return config;
  }
};

}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;

TEST(Magnetometer, SetsMagnetometerID) {
  // General description:
  // Verifies sets magnetometer id for Magnetometer.
  // Arrange: prepare context for `const auto magnetometer_json =`.
  const auto magnetometer_json =
      projectairsim::Robot::GetBasicMagnetometerConfig();
  const auto& id = magnetometer_json["id"];
  const auto& is_enabled = magnetometer_json["enabled"];
  const auto& parent_link = magnetometer_json["parent-link"];
      // Act: run `auto magnetometer =`.
  auto magnetometer =
      projectairsim::Robot::MakeMagnetometer(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(magnetometer.GetId(), std::string("Magnetometer1"));`.
  EXPECT_EQ(magnetometer.GetId(), std::string("Magnetometer1"));
}

TEST(Magnetometer, SetsSensorType) {
  // General description:
  // Verifies sets sensor type for Magnetometer.
  // Arrange: prepare context for `const auto magnetometer_json =`.
  const auto magnetometer_json =
      projectairsim::Robot::GetBasicMagnetometerConfig();
  const auto& id = magnetometer_json["id"];
  const auto& is_enabled = magnetometer_json["enabled"];
  const auto& parent_link = magnetometer_json["parent-link"];
      // Act: run `auto magnetometer =`.
  auto magnetometer =
      projectairsim::Robot::MakeMagnetometer(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(magnetometer.GetType(), projectairsim::SensorType::kMagnetometer);`.
  EXPECT_EQ(magnetometer.GetType(), projectairsim::SensorType::kMagnetometer);
}

TEST(Magnetometer, SetsIsEnabled) {
  // General description:
  // Verifies sets is enabled for Magnetometer.
  // Arrange: prepare context for `const auto magnetometer_json =`.
  const auto magnetometer_json =
      projectairsim::Robot::GetBasicMagnetometerConfig();
  const auto& id = magnetometer_json["id"];
  auto is_enabled = magnetometer_json["enabled"];
  const auto& parent_link = magnetometer_json["parent-link"];
      // Act: run `auto magnetometer =`.
  auto magnetometer =
      projectairsim::Robot::MakeMagnetometer(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(magnetometer.IsEnabled(), true);`.
  EXPECT_EQ(magnetometer.IsEnabled(), true);
  is_enabled = false;
  magnetometer =
      projectairsim::Robot::MakeMagnetometer(id, is_enabled, parent_link);
  EXPECT_EQ(magnetometer.IsEnabled(), false);
}

TEST(Magnetometer, SetsParentLink) {
  // General description:
  // Verifies sets parent link for Magnetometer.
  // Arrange: prepare context for `const auto magnetometer_json =`.
  const auto magnetometer_json =
      projectairsim::Robot::GetBasicMagnetometerConfig();
  const auto& id = magnetometer_json["id"];
  const auto& is_enabled = magnetometer_json["enabled"];
  auto parent_link = magnetometer_json["parent-link"];
      // Act: run `auto magnetometer =`.
  auto magnetometer =
      projectairsim::Robot::MakeMagnetometer(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(magnetometer.GetParentLink(), std::string("ParentLink"));`.
  EXPECT_EQ(magnetometer.GetParentLink(), std::string("ParentLink"));
  parent_link = std::string("NEW-PARENT-LINK-123");
  magnetometer =
      projectairsim::Robot::MakeMagnetometer(id, is_enabled, parent_link);
  EXPECT_EQ(magnetometer.GetParentLink(), parent_link);
}

TEST(Magnetometer, LoadsMagnetometer) {
  // General description:
  // Verifies loads magnetometer for Magnetometer.
  // Arrange: prepare context for `const auto magnetometer_json =`.
  const auto magnetometer_json =
      projectairsim::Robot::GetBasicMagnetometerConfig();
  const auto& id = magnetometer_json["id"];
  const auto& is_enabled = magnetometer_json["enabled"];
  const auto& parent_link = magnetometer_json["parent-link"];
  auto magnetometer =
      projectairsim::Robot::MakeMagnetometer(id, is_enabled, parent_link);
  // Act: run `projectairsim::Robot::LoadMagnetometer(magnetometer, magnetometer_json);`.
  projectairsim::Robot::LoadMagnetometer(magnetometer, magnetometer_json);
  // Assert: check result from `EXPECT_EQ(magnetometer.IsLoaded(), true);`.
  EXPECT_EQ(magnetometer.IsLoaded(), true);
}

TEST(Magnetometer, SetsIsLoaded) {
  // General description:
  // Verifies sets is loaded for Magnetometer.
  // Arrange: prepare context for `const auto magnetometer_json =`.
  const auto magnetometer_json =
      projectairsim::Robot::GetBasicMagnetometerConfig();
  const auto& id = magnetometer_json["id"];
  const auto& is_enabled = magnetometer_json["enabled"];
  const auto& parent_link = magnetometer_json["parent-link"];
      // Act: run `auto magnetometer =`.
  auto magnetometer =
      projectairsim::Robot::MakeMagnetometer(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(magnetometer.IsLoaded(), false);`.
  EXPECT_EQ(magnetometer.IsLoaded(), false);
  projectairsim::Robot::LoadMagnetometer(magnetometer, magnetometer_json);
  EXPECT_EQ(magnetometer.IsLoaded(), true);
}

namespace {
projectairsim::Magnetometer LoadWithRefSource(const char* ref_source) {
  auto json = projectairsim::Robot::GetBasicMagnetometerConfig();
  if (ref_source != nullptr) json["ref-source"] = ref_source;
  auto magnetometer = projectairsim::Robot::MakeMagnetometer(
      json["id"], json["enabled"], json["parent-link"]);
  projectairsim::Robot::LoadMagnetometer(magnetometer, json);
  return magnetometer;
}
}  // namespace

TEST(Magnetometer, DefaultsToWmmTableReference) {
  EXPECT_EQ(LoadWithRefSource(nullptr).GetMagnetometerSettings().ref_source,
            projectairsim::MagnetometerParams::ReferenceSource::
                kReferenceSourceWmmTable);
}

TEST(Magnetometer, LoadsRefSource) {
  using Source = projectairsim::MagnetometerParams::ReferenceSource;
  EXPECT_EQ(LoadWithRefSource("dipole").GetMagnetometerSettings().ref_source,
            Source::kReferenceSourceDipoleModel);
  EXPECT_EQ(LoadWithRefSource("constant").GetMagnetometerSettings().ref_source,
            Source::kReferenceSourceConstant);
  EXPECT_EQ(LoadWithRefSource("wmm-table").GetMagnetometerSettings().ref_source,
            Source::kReferenceSourceWmmTable);
}

TEST(Magnetometer, RejectsUnknownRefSource) {
  EXPECT_ANY_THROW(LoadWithRefSource("igrf"));
}

TEST(Magnetometer, HasItsOwnRandomErrors) {
  // General description:
  // Verifies runs can be repeated, and that other seeds and other sensors get
  // other errors.
  auto errors = [](int seed, const std::string& id) {
    nlohmann::json config = projectairsim::Robot::GetBasicMagnetometerConfig();
    config["noise-seed"] = seed;
    auto sensor =
        projectairsim::Robot::MakeMagnetometer(id, true, "ParentLink");
    projectairsim::Robot::LoadMagnetometer(sensor, config);
    const projectairsim::Kinematics kinematics;
    const projectairsim::Environment environment(
        projectairsim::Vector3::Zero(),
        projectairsim::HomeGeoPoint(
            projectairsim::GeoPoint(47.641468, -122.140165, 122.0)));
    projectairsim::Robot::StartMagnetometer(sensor, kinematics, environment);
    std::vector<double> values;
    for (int i = 0; i < 10; ++i) {
      sensor.Update(i * 3000000, 3000000);
      values.push_back(
          sensor.getOutput().getData()["magnetic_field_body"]["x"]);
    }
    return values;
  };
  EXPECT_EQ(errors(1, "Magnetometer1"), errors(1, "Magnetometer1"));
  EXPECT_NE(errors(1, "Magnetometer1"), errors(2, "Magnetometer1"));
  EXPECT_NE(errors(1, "Magnetometer1"), errors(1, "Magnetometer2"));
}

TEST(Magnetometer, KeepsItsBiasInsideTheRange) {
  // General description:
  // Verifies the constant error can be anywhere between -bias and +bias and
  // nowhere else.
  using projectairsim::Vector3;
  const Vector3 range(0.1f, 0.2f, 0.4f);
  const projectairsim::Kinematics kinematics;
  const projectairsim::Environment environment(
      Vector3::Zero(), projectairsim::HomeGeoPoint(projectairsim::GeoPoint(
                           47.641468, -122.140165, 122.0)));
  auto read = [&](const std::string& bias, int seed) {
    nlohmann::json config = projectairsim::Robot::GetBasicMagnetometerConfig();
    config["noise-sigma"] = "0 0 0";
    config["noise-bias"] = bias;
    config["noise-seed"] = seed;
    auto sensor = projectairsim::Robot::MakeMagnetometer("M", true, "Frame");
    projectairsim::Robot::LoadMagnetometer(sensor, config);
    projectairsim::Robot::StartMagnetometer(sensor, kinematics, environment);
    sensor.Update(0, 3000000);
    const nlohmann::json field =
        sensor.getOutput().getData()["magnetic_field_body"];
    return Vector3(field["x"], field["y"], field["z"]);
  };
  const Vector3 exact = read("0 0 0", 0);
  const int count = 2000;
  Vector3 sum = Vector3::Zero(), most = Vector3::Zero();
  for (int seed = 0; seed < count; ++seed) {
    const Vector3 share =
        (read("0.1 0.2 0.4", seed) - exact).cwiseQuotient(range);
    sum += share;
    most = most.cwiseMax(share.cwiseAbs());
  }
  EXPECT_LT((sum / count).cwiseAbs().maxCoeff(), 0.05f);
  EXPECT_LE(most.maxCoeff(), 1.001f);
  EXPECT_GT(most.minCoeff(), 0.99f);
}
