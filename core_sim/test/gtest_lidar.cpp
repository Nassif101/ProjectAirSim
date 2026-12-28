// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for Lidar sensors

#include "core_sim/config_json.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/sensors/lidar.hpp"
#include "core_sim/sensors/sensor.hpp"
#include "core_sim/service_manager.hpp"
#include "gtest/gtest.h"
#include "state_manager.hpp"
#include "topic_manager.hpp"

namespace microsoft {
namespace projectairsim {

class Robot {
 public:
  static Lidar MakeLidar(const std::string& id, bool is_enabled,
                         const std::string& parent_link) {
    auto logger_callback = [](const std::string& component, LogLevel level,
                              const std::string& message) {};
    Logger logger(logger_callback);
    const std::string& parent_topic_path = "/lidar_test_topic";
    return Lidar(id, is_enabled, parent_link, logger, TopicManager(logger),
                 parent_topic_path, ServiceManager(logger),
                 StateManager(logger));
  }

  static void LoadLidar(Lidar& lidar, ConfigJson config_json) {
    lidar.Load(config_json);
  }

  static json GetBasiclidarConfig() {
    json config = R"({
      "id": "ID123",
      "type": "lidar",
      "enabled": true,
      "parent-link": "ParentLink",
      "number-of-channels": 16,
      "range": 100,
      "points-per-second": 100000,
      "horizontal-rotation-frequency": 10,
      "horizontal-fov-start-deg": 0.0,
      "horizontal-fov-end-deg": 360.0,
      "vertical-fov-upper-deg": 0.0,
      "vertical-fov-lower-deg": -90.0,
      "draw-debug-points": false,
      "origin": {}
    })"_json;
    return config;
  }
};

}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;
using json = nlohmann::json;

// Test suit name should follow proper naming convention (no '_' strictly)

TEST(Lidar, SetslidarID) {
  // General description:
  // Verifies setslidar id for Lidar.
  // Arrange: prepare context for `auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();`.
  auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();
  auto id = lidar_json["id"];
  const auto& is_enabled = lidar_json["enabled"];
  const auto& parent_link = lidar_json["parent-link"];
  // Act: run `auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);`.
  auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(lidar.GetId(), std::string("ID123"));`.
  EXPECT_EQ(lidar.GetId(), std::string("ID123"));
  id = "lidar123";
  lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);
  EXPECT_EQ(lidar.GetId(), std::string("lidar123"));
}

TEST(Lidar, SetsSensorType) {
  // General description:
  // Verifies sets sensor type for Lidar.
  // Arrange: prepare context for `auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();`.
  auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();
  auto id = lidar_json["id"];
  const auto& is_enabled = lidar_json["enabled"];
  const auto& parent_link = lidar_json["parent-link"];
  // Act: run `auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);`.
  auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(lidar.GetType(), projectairsim::SensorType::kLidar);`.
  EXPECT_EQ(lidar.GetType(), projectairsim::SensorType::kLidar);
}

TEST(Lidar, SetsIsEnabled) {
  // General description:
  // Verifies sets is enabled for Lidar.
  // Arrange: prepare context for `auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();`.
  auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();
  auto id = lidar_json["id"];
  auto is_enabled = false;
  const auto& parent_link = lidar_json["parent-link"];
  // Act: run `auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);`.
  auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(lidar.IsEnabled(), false);`.
  EXPECT_EQ(lidar.IsEnabled(), false);
  is_enabled = true;
  lidar = projectairsim::Robot::MakeLidar("TestLidar", is_enabled, parent_link);
  EXPECT_EQ(lidar.IsEnabled(), true);
}

TEST(Lidar, SetsParentLink) {
  // General description:
  // Verifies sets parent link for Lidar.
  // Arrange: prepare context for `auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();`.
  auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();
  auto id = lidar_json["id"];
  const auto& is_enabled = false;
  auto parent_link = lidar_json["parent-link"];
  // Act: run `auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);`.
  auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(lidar.GetParentLink(), "ParentLink");`.
  EXPECT_EQ(lidar.GetParentLink(), "ParentLink");
  parent_link = "ParentLink123";
  lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);
  EXPECT_EQ(lidar.GetParentLink(), "ParentLink123");
}

TEST(Lidar, LoadsLidar) {
  // General description:
  // Verifies loads lidar for Lidar.
  // Arrange: prepare context for `auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();`.
  auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();
  auto id = lidar_json["id"];
  const auto& is_enabled = lidar_json["enabled"];
  const auto& parent_link = lidar_json["parent-link"];
  auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);
  // Act: run `projectairsim::Robot::LoadLidar(lidar, lidar_json);`.
  projectairsim::Robot::LoadLidar(lidar, lidar_json);
  // Assert: check result from `EXPECT_EQ(lidar.IsLoaded(), true);`.
  EXPECT_EQ(lidar.IsLoaded(), true);
}

TEST(Lidar, SetsIsLoaded) {
  // General description:
  // Verifies sets is loaded for Lidar.
  // Arrange: prepare context for `auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();`.
  auto lidar_json = projectairsim::Robot::GetBasiclidarConfig();
  auto id = lidar_json["id"];
  const auto& is_enabled = lidar_json["enabled"];
  const auto& parent_link = lidar_json["parent-link"];
  // Act: run `auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);`.
  auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(lidar.IsLoaded(), false);`.
  EXPECT_EQ(lidar.IsLoaded(), false);
  projectairsim::Robot::LoadLidar(lidar, lidar_json);
  EXPECT_EQ(lidar.IsLoaded(), true);
}

TEST(Lidar, LidarSetting) {
  // General description:
  // Verifies lidar setting for Lidar.
  // Arrange: prepare context for `json lidar_json = R"({`.
  json lidar_json = R"({
      "id": "ID123",
      "type": "lidar",
      "enabled": true,
      "parent-link": "ParentLink",
      "number-of-channels": 16,
      "range": 100,
      "points-per-second": 100000,
      "horizontal-rotation-frequency": 10,
      "horizontal-fov-start-deg": 0.0,
      "horizontal-fov-end-deg": 360.0,
      "vertical-fov-upper-deg": 0.0,
      "vertical-fov-lower-deg": -90.0,
      "draw-debug-points": false,
      "origin": {}
    })"_json;
  auto id = lidar_json["id"];
  const auto& is_enabled = lidar_json["enabled"];
  const auto& parent_link = lidar_json["parent-link"];
  // Act: run `auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);`.
  auto lidar = projectairsim::Robot::MakeLidar(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(lidar.IsLoaded(), false);`.
  EXPECT_EQ(lidar.IsLoaded(), false);
  projectairsim::Robot::LoadLidar(lidar, lidar_json);
  const auto& lidar_settings = lidar.GetLidarSettings();
  EXPECT_EQ(lidar_settings.number_of_channels, 16);
  EXPECT_FLOAT_EQ(lidar_settings.range, 100);
  EXPECT_EQ(lidar_settings.points_per_second, 100000);
  EXPECT_EQ(lidar_settings.horizontal_rotation_frequency, 10);
  EXPECT_FLOAT_EQ(lidar_settings.horizontal_fov_start_deg, 0);
  EXPECT_FLOAT_EQ(lidar_settings.horizontal_fov_end_deg, 360);
  EXPECT_FLOAT_EQ(lidar_settings.vertical_fov_upper_deg, 0);
  EXPECT_FLOAT_EQ(lidar_settings.vertical_fov_lower_deg, -90);
  EXPECT_EQ(lidar_settings.draw_debug_points, false);
}

namespace {

projectairsim::LidarSettings LoadSettings(const json& changes) {
  json config = projectairsim::Robot::GetBasiclidarConfig();
  config.update(changes);
  auto lidar = projectairsim::Robot::MakeLidar("Lidar1", true, "Frame");
  projectairsim::Robot::LoadLidar(lidar, config);
  return lidar.GetLidarSettings();
}

}  // namespace

TEST(Lidar, HasNoErrorsUnlessTheyAreSet) {
  const auto settings = LoadSettings({{"lidar-type", "generic_cylindrical"}});
  EXPECT_EQ(settings.range_at_10_percent, 0.0f);
  EXPECT_EQ(settings.min_range, 0.0f);
  EXPECT_EQ(settings.range_noise_sigma, 0.0f);
  EXPECT_EQ(settings.range_noise_sigma_max, 0.0f);
  EXPECT_EQ(settings.angle_noise_sigma_deg, 0.0f);
  EXPECT_EQ(settings.noise_seed, 0u);
  EXPECT_FALSE(settings.report_point_times);
}

TEST(Lidar, LoadsItsErrors) {
  const auto settings = LoadSettings({{"range", 70},
                                      {"range-at-10-percent", 40},
                                      {"min-range", 0.1},
                                      {"range-noise-sigma", 0.02},
                                      {"range-noise-sigma-max", 0.03},
                                      {"angle-noise-sigma-deg", 0.15},
                                      {"noise-seed", 7},
                                      {"report-point-times", true}});
  EXPECT_FLOAT_EQ(settings.range, 70.0f);
  EXPECT_FLOAT_EQ(settings.range_at_10_percent, 40.0f);
  EXPECT_FLOAT_EQ(settings.min_range, 0.1f);
  EXPECT_FLOAT_EQ(settings.range_noise_sigma, 0.02f);
  EXPECT_FLOAT_EQ(settings.range_noise_sigma_max, 0.03f);
  EXPECT_FLOAT_EQ(settings.angle_noise_sigma_deg, 0.15f);
  EXPECT_EQ(settings.noise_seed, 7u);
  EXPECT_TRUE(settings.report_point_times);
}

TEST(Lidar, HasTheSameNoiseForAllEchoesIfThereIsOnlyOneNumber) {
  const auto settings = LoadSettings({{"range-noise-sigma", 0.02}});
  EXPECT_FLOAT_EQ(settings.range_noise_sigma, 0.02f);
  EXPECT_FLOAT_EQ(settings.range_noise_sigma_max, 0.02f);
}

TEST(Lidar, SeesDarkSurfacesNoFartherThanBrightOnes) {
  const auto settings =
      LoadSettings({{"range", 70}, {"range-at-10-percent", 100}});
  EXPECT_FLOAT_EQ(settings.range, 70.0f);
  EXPECT_EQ(settings.range_at_10_percent, 0.0f);  // as if it wasn't there
}

TEST(Lidar, LoadsTheShapeOfARosette) {
  EXPECT_FLOAT_EQ(
      LoadSettings({{"lidar-type", "generic_rosette"}, {"radial-scaling", 0.5}})
          .radial_scaling,
      0.5f);
  const auto avia = LoadSettings({{"lidar-type", "livox_avia"}});
  EXPECT_FLOAT_EQ(avia.radial_scaling, 0.375f);
  EXPECT_FLOAT_EQ(avia.angle_between_lasers_pitch_max, 0.15f);
  EXPECT_FLOAT_EQ(avia.angle_between_lasers_pitch_min, 0.01f);
}
