// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for Camera sensors

#include <chrono>
#include <future>

#include "core_sim/config_json.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/message/camera_info_message.hpp"
#include "core_sim/message/request_message.hpp"
#include "core_sim/sensors/camera.hpp"
#include "core_sim/sensors/sensor.hpp"
#include "core_sim/service_manager.hpp"
#include "gtest/gtest.h"
#include "nng/nng.h"
#include "nng/protocol/reqrep0/req.h"
#include "state_manager.hpp"
#include "topic_manager.hpp"

namespace microsoft {
namespace projectairsim {

class Robot {  // : public ::testing::Test {
               // protected:
 public:
  static Camera MakeCamera(const std::string& id, bool is_enabled,
                           const std::string& parent_link) {
    auto logger_callback = [](const std::string& component, LogLevel level,
                              const std::string& message) {};
    Logger logger(logger_callback);
    return MakeCamera(id, is_enabled, parent_link, TopicManager(logger),
                      ServiceManager(logger));
  }

  static Camera MakeCamera(const std::string& id, bool is_enabled,
                           const std::string& parent_link,
                           const TopicManager& topic_manager,
                           const ServiceManager& service_manager) {
    Logger logger([](const std::string&, LogLevel, const std::string&) {});
    return Camera(id, is_enabled, parent_link, logger, topic_manager,
                  "/camera_test_topic", service_manager, StateManager(logger));
  }

  static void BeginUpdate(Camera& camera) { camera.BeginUpdate(); }

  static void EndUpdate(Camera& camera) { camera.EndUpdate(); }

  static void LoadCamera(Camera& camera, ConfigJson config_json) {
    camera.Load(config_json);
  }

  static json GetBasicCameraConfig() {
    json config = R"({
      "id": "ID123",
      "type": "camera",
      "enabled": true,
      "parent-link": "ParentLink",
      "capture-interval": 1.23,
      "capture-settings": [],
      "noise_settings": [],
      "gimbal": {},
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

TEST(Camera, SetsCameraID) {
  // General description:
  // Verifies sets camera id for Camera.
  // Arrange: prepare context for `auto camera_json = projectairsim::Robot::GetBasicCameraConfig();`.
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  auto id = camera_json["id"];
  const auto& is_enabled = camera_json["enabled"];
  const auto& parent_link = camera_json["parent-link"];
  // Act: run `auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);`.
  auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(camera.GetId(), std::string("ID123"));`.
  EXPECT_EQ(camera.GetId(), std::string("ID123"));
  id = "Camera123";
  camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);
  EXPECT_EQ(camera.GetId(), std::string("Camera123"));
}

TEST(Camera, SetsSensorType) {
  // General description:
  // Verifies sets sensor type for Camera.
  // Arrange: prepare context for `auto camera_json = projectairsim::Robot::GetBasicCameraConfig();`.
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  auto id = camera_json["id"];
  const auto& is_enabled = camera_json["enabled"];
  const auto& parent_link = camera_json["parent-link"];
  // Act: run `auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);`.
  auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(camera.GetType(), projectairsim::SensorType::kCamera);`.
  EXPECT_EQ(camera.GetType(), projectairsim::SensorType::kCamera);
}

TEST(Camera, SetsIsEnabled) {
  // General description:
  // Verifies sets is enabled for Camera.
  // Arrange: prepare context for `auto camera_json = projectairsim::Robot::GetBasicCameraConfig();`.
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  auto id = camera_json["id"];
  auto is_enabled = false;
  const auto& parent_link = camera_json["parent-link"];
  // Act: run `auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);`.
  auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(camera.IsEnabled(), false);`.
  EXPECT_EQ(camera.IsEnabled(), false);
  is_enabled = true;
  camera =
      projectairsim::Robot::MakeCamera("TestCamera", is_enabled, parent_link);
  EXPECT_EQ(camera.IsEnabled(), true);
}

TEST(Camera, SetsParentLink) {
  // General description:
  // Verifies sets parent link for Camera.
  // Arrange: prepare context for `auto camera_json = projectairsim::Robot::GetBasicCameraConfig();`.
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  auto id = camera_json["id"];
  const auto& is_enabled = false;
  auto parent_link = camera_json["parent-link"];
  // Act: run `auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);`.
  auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(camera.GetParentLink(), "ParentLink");`.
  EXPECT_EQ(camera.GetParentLink(), "ParentLink");
  parent_link = "ParentLink123";
  camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);
  EXPECT_EQ(camera.GetParentLink(), "ParentLink123");
}

TEST(Camera, LoadsCamera) {
  // General description:
  // Verifies loads camera for Camera.
  // Arrange: prepare context for `auto camera_json = projectairsim::Robot::GetBasicCameraConfig();`.
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  auto id = camera_json["id"];
  const auto& is_enabled = camera_json["enabled"];
  const auto& parent_link = camera_json["parent-link"];
  auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);
  // Act: run `projectairsim::Robot::LoadCamera(camera, camera_json);`.
  projectairsim::Robot::LoadCamera(camera, camera_json);
  // Assert: check result from `EXPECT_EQ(camera.IsLoaded(), true);`.
  EXPECT_EQ(camera.IsLoaded(), true);
}

TEST(Camera, SetsIsLoaded) {
  // General description:
  // Verifies sets is loaded for Camera.
  // Arrange: prepare context for `auto camera_json = projectairsim::Robot::GetBasicCameraConfig();`.
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  auto id = camera_json["id"];
  const auto& is_enabled = camera_json["enabled"];
  const auto& parent_link = camera_json["parent-link"];
  // Act: run `auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);`.
  auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(camera.IsLoaded(), false);`.
  EXPECT_EQ(camera.IsLoaded(), false);
  projectairsim::Robot::LoadCamera(camera, camera_json);
  EXPECT_EQ(camera.IsLoaded(), true);
}

TEST(Camera, SetsDesiredCaptureInterval) {
  // General description:
  // Verifies sets desired capture interval for Camera.
  // Arrange: prepare context for `auto camera_json = projectairsim::Robot::GetBasicCameraConfig();`.
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  auto id = camera_json["id"];
  const auto& is_enabled = camera_json["enabled"];
  const auto& parent_link = camera_json["parent-link"];
  auto camera = projectairsim::Robot::MakeCamera(id, is_enabled, parent_link);
  projectairsim::Robot::LoadCamera(camera, camera_json);
  // Act: run `const auto& camera_settings = camera.GetCameraSettings();`.
  const auto& camera_settings = camera.GetCameraSettings();
  // Assert: check result from `EXPECT_FLOAT_EQ(camera_settings.capture_interval, 1.23);`.
  EXPECT_FLOAT_EQ(camera_settings.capture_interval, 1.23);
}

TEST(Camera, OnnxBuildAvailability) {
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  camera_json["post-process-model-settings"] = {
      {"enabled", true}, {"model-filepath", "test-model.onnx"}};
  auto camera = projectairsim::Robot::MakeCamera("ID123", true, "ParentLink");
#if PROJECTAIRSIM_ENABLE_ONNX_RUNTIME
  EXPECT_NO_THROW(projectairsim::Robot::LoadCamera(camera, camera_json));
#else
  try {
    projectairsim::Robot::LoadCamera(camera, camera_json);
    FAIL() << "ONNX-enabled config must fail when support is compiled out";
  } catch (const std::exception& error) {
    EXPECT_NE(std::string(error.what()).find("PROJECTAIRSIM_ENABLE_ONNX_RUNTIME=TRUE"),
              std::string::npos);
  }
#endif
  camera_json["post-process-model-settings"]["enabled"] = false;
  EXPECT_NO_THROW(projectairsim::Robot::LoadCamera(camera, camera_json));
}

TEST(Camera, DescribesItsImagesAlsoAfterAChangeOfTheViewAngle) {
  // Arrange: a camera with one type of image, and somebody who reads what it
  // publishes.
  projectairsim::Logger logger([](const std::string&, projectairsim::LogLevel,
                                  const std::string&) {});
  projectairsim::TopicManager topic_manager(logger);
  std::promise<projectairsim::CameraInfoMessage> promises[2];
  int count = 0;
  topic_manager.SetCallbackTopicPublished(
      [&](const std::string& path, const projectairsim::MessageType&,
          const std::string& body) {
        projectairsim::CameraInfoMessage info;
        info.Deserialize(body);
        EXPECT_NE(path.find("/scene_camera_info"), std::string::npos) << path;
        if (count < 2) promises[count].set_value(info);
        ++count;
      });
  topic_manager.SetTopicPublishedCallbackEnabled(true);
  auto next = [&](int i) {
    auto future = promises[i].get_future();
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      ADD_FAILURE() << "No camera info " << i;
      return projectairsim::CameraInfoMessage();
    }
    return future.get();
  };

  projectairsim::ServiceManager service_manager(logger);
  service_manager.Load(json{{"ip", "127.0.0.1"}, {"port", 18993}});
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  camera_json["capture-settings"] = R"([
      { "image-type": 0, "width": 401, "height": 225, "fov-degrees": 90,
        "capture-enabled": true },
      { "image-type": 1, "capture-enabled": false } ])"_json;
  auto camera = projectairsim::Robot::MakeCamera(
      "Eye", true, "ParentLink", topic_manager, service_manager);
  projectairsim::Robot::LoadCamera(camera, camera_json);

  // Act and assert: it describes its images at the start,
  projectairsim::Robot::BeginUpdate(camera);
  auto info = next(0);
  EXPECT_EQ(info.GetWidth(), 401u);
  EXPECT_EQ(info.GetHeight(), 225u);
  EXPECT_EQ(info.GetDistortionModel(), "plumb_bob");
  EXPECT_EQ(info.GetDistortionParams(), (std::array<double, 5>{}));
  auto expect_near = [](const auto& actual, const std::vector<double>& wanted) {
    ASSERT_EQ(actual.size(), wanted.size());
    for (size_t i = 0; i < wanted.size(); ++i)
      EXPECT_NEAR(actual[i], wanted[i], 1e-3) << "element " << i;
  };
  // 200.5 pixels to each side in 45 degrees
  expect_near(info.GetIntrinsicCameraMatrix(),
              {200.5, 0, 200.5, 0, 200.5, 112.5, 0, 0, 1});
  expect_near(info.GetRectificationMatrix(), {1, 0, 0, 0, 1, 0, 0, 0, 1});
  expect_near(info.GetProjectionMatrix(),
              {200.5, 0, 200.5, 0, 0, 200.5, 112.5, 0, 0, 0, 1, 0});

  // and again when a client zooms in.
  service_manager.Start();
  nng_socket client = NNG_SOCKET_INITIALIZER;
  ASSERT_EQ(nng_req0_open(&client), 0);
  ASSERT_EQ(nng_socket_set_ms(client, NNG_OPT_RECVTIMEO, 5000), 0);
  ASSERT_EQ(nng_dial(client, "tcp://127.0.0.1:18993", nullptr, 0), 0);
  std::string request =
      projectairsim::RequestMessage(
          1, "/camera_test_topic/Eye/SetFieldOfView",
          json{{"image_type_id", 0}, {"field_of_view", 60}}, 1.0f)
          .Serialize();
  ASSERT_EQ(nng_send(client, request.data(), request.size(), 0), 0);
  info = next(1);
  // 200.5 / tan(30 degrees)
  EXPECT_NEAR(info.GetIntrinsicCameraMatrix()[0], 347.276, 1e-3);
  EXPECT_NEAR(info.GetProjectionMatrix()[5], 347.276, 1e-3);

  nng_close(client);
  service_manager.Stop();
  projectairsim::Robot::EndUpdate(camera);
  EXPECT_EQ(count, 2);
}
