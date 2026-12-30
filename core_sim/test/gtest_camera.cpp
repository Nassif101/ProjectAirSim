// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for Camera sensors

#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/error.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/message/camera_info_message.hpp"
#include "core_sim/message/image_message.hpp"
#include "core_sim/message/request_message.hpp"
#include "core_sim/message/response_success_message.hpp"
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

  static Camera MakeCamera(
      const std::string& id, bool is_enabled, const std::string& parent_link,
      const TopicManager& topic_manager, const ServiceManager& service_manager,
      const Logger& logger = Logger([](const std::string&, LogLevel,
                                       const std::string&) {})) {
    return Camera(id, is_enabled, parent_link, logger, topic_manager,
                  "/camera_test_topic", service_manager, StateManager(logger));
  }

  static void BeginUpdate(Camera& camera) { camera.BeginUpdate(); }
  static void Update(Camera& camera, TimeNano time) {
    camera.Update(time, 1000);
  }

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

namespace {
// The methods of a camera, which clients can call at a port that is free
class CameraServer {
 public:
  explicit CameraServer(const projectairsim::Logger& logger) {
    for (port_ = 19040;; ++port_) {
      services_ = std::make_unique<projectairsim::ServiceManager>(logger);
      services_->Load(json{{"ip", "127.0.0.1"}, {"port", port_}});
      try {
        services_->Start();
        return;
      } catch (const projectairsim::Error&) {  // another program uses it
        if (port_ > 19060) throw;
      }
    }
  }

  ~CameraServer() {
    nng_close(client_);
    services_->Stop();
  }

  void Connect() {
    ASSERT_EQ(nng_req0_open(&client_), 0);
    ASSERT_EQ(nng_socket_set_ms(client_, NNG_OPT_RECVTIMEO, 5000), 0);
    const auto address = "tcp://127.0.0.1:" + std::to_string(port_);
    ASSERT_EQ(nng_dial(client_, address.c_str(), nullptr, 0), 0);
  }

  void Send(const std::string& method, const json& params) {
    std::string request =
        projectairsim::RequestMessage(1, "/camera_test_topic/Eye/" + method,
                                      params, 1.0f)
            .Serialize();
    ASSERT_EQ(nng_send(client_, request.data(), request.size(), 0), 0);
  }

  json Receive() {
    projectairsim::ResponseSuccessMessage response;
    response.Deserialize(ReceiveText());
    return response.GetResult();
  }

  std::string ReceiveText() {
    char* data = nullptr;
    size_t size = 0;
    if (nng_recv(client_, &data, &size, NNG_FLAG_ALLOC) != 0) return "";
    const std::string text(data, size);
    nng_free(data, size);
    return text;
  }

  const projectairsim::ServiceManager& GetServices() const {
    return *services_;
  }

 private:
  int port_;
  std::unique_ptr<projectairsim::ServiceManager> services_;
  nng_socket client_ = NNG_SOCKET_INITIALIZER;
};
}  // namespace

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

namespace {
// Reads what a camera tells about its images
class InfoReader {
 public:
  explicit InfoReader(projectairsim::TopicManager& topic_manager) {
    topic_manager.SetCallbackTopicPublished(
        [this](const std::string& path, const projectairsim::MessageType&,
               const std::string& body) {
          projectairsim::CameraInfoMessage info;
          info.Deserialize(body);
          std::lock_guard<std::mutex> lock(mutex_);
          infos_[path.substr(path.rfind('/') + 1)].push_back(info);
          has_new_.notify_all();
        });
    topic_manager.SetTopicPublishedCallbackEnabled(true);
  }

  // The one with this number on this topic
  projectairsim::CameraInfoMessage Get(const std::string& topic, size_t i) {
    std::unique_lock<std::mutex> lock(mutex_);
    auto& infos = infos_[topic];
    if (has_new_.wait_for(lock, std::chrono::seconds(5),
                          [&] { return infos.size() > i; }))
      return infos[i];
    ADD_FAILURE() << "No " << topic << " " << i;
    return projectairsim::CameraInfoMessage();
  }

  size_t Count(const std::string& topic) {
    std::lock_guard<std::mutex> lock(mutex_);
    return infos_[topic].size();
  }

 private:
  std::mutex mutex_;
  std::condition_variable has_new_;
  std::map<std::string, std::vector<projectairsim::CameraInfoMessage>> infos_;
};

template <typename TNumbers>
void ExpectNear(const TNumbers& actual, const std::vector<double>& wanted) {
  ASSERT_EQ(actual.size(), wanted.size());
  for (size_t i = 0; i < wanted.size(); ++i)
    EXPECT_NEAR(actual[i], wanted[i], 1e-3) << "element " << i;
}
}  // namespace

TEST(Camera, DescribesItsImagesAlsoAfterAChangeOfTheViewAngle) {
  // Arrange: a camera with one type of image, and somebody who reads what it
  // publishes.
  projectairsim::Logger logger([](const std::string&, projectairsim::LogLevel,
                                  const std::string&) {});
  projectairsim::TopicManager topic_manager(logger);
  InfoReader reader(topic_manager);
  CameraServer server(logger);
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  camera_json["capture-settings"] = R"([
      { "image-type": 0, "width": 401, "height": 225, "fov-degrees": 90,
        "capture-enabled": true },
      { "image-type": 1, "capture-enabled": false } ])"_json;
  auto camera = projectairsim::Robot::MakeCamera(
      "Eye", true, "ParentLink", topic_manager, server.GetServices());
  projectairsim::Robot::LoadCamera(camera, camera_json);

  // Act and assert: it describes its images at the start,
  projectairsim::Robot::BeginUpdate(camera);
  auto info = reader.Get("scene_camera_info", 0);
  EXPECT_EQ(info.GetWidth(), 401u);
  EXPECT_EQ(info.GetHeight(), 225u);
  EXPECT_EQ(info.GetDistortionModel(), "plumb_bob");
  EXPECT_EQ(info.GetDistortionParams(), std::vector<double>(5, 0.0));
  // 200.5 pixels to each side in 45 degrees. The middle of the image is the
  // middle of the pixel with the number 200, 112.
  ExpectNear(info.GetIntrinsicCameraMatrix(),
             {200.5, 0, 200, 0, 200.5, 112, 0, 0, 1});
  ExpectNear(info.GetRectificationMatrix(), {1, 0, 0, 0, 1, 0, 0, 0, 1});
  ExpectNear(info.GetProjectionMatrix(),
             {200.5, 0, 200, 0, 0, 200.5, 112, 0, 0, 0, 1, 0});

  // and again when a client zooms in.
  server.Connect();
  server.Send("SetFieldOfView", {{"image_type_id", 0}, {"field_of_view", 60}});
  EXPECT_EQ(server.Receive(), true);
  info = reader.Get("scene_camera_info", 1);
  // 200.5 / tan(30 degrees)
  EXPECT_NEAR(info.GetIntrinsicCameraMatrix()[0], 347.276, 1e-3);
  EXPECT_NEAR(info.GetProjectionMatrix()[5], 347.276, 1e-3);

  projectairsim::Robot::EndUpdate(camera);
  EXPECT_EQ(reader.Count("scene_camera_info"), 2u);
  EXPECT_EQ(reader.Count("depth_planar_camera_info"), 0u);
}

namespace {
json MakeCameraWithLens() {
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  camera_json["capture-settings"] = R"([
      { "image-type": 0, "width": 752, "height": 480, "fov-degrees": 90,
        "capture-enabled": true },
      { "image-type": 1, "width": 376, "height": 240, "fov-degrees": 90,
        "capture-enabled": true },
      { "image-type": 2, "width": 100, "height": 100, "fov-degrees": 90,
        "capture-enabled": false } ])"_json;
  // Camera 0 of the drone that recorded the EuRoC data set
  camera_json["lens-calibration"] = R"({
      "image-width": 752, "image-height": 480,
      "camera-matrix": [458.654, 0, 367.215, 0, 457.296, 248.375, 0, 0, 1],
      "distortion-model": "plumb_bob",
      "distortion-coefficients":
          [-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05] })"_json;
  return camera_json;
}
}  // namespace

TEST(Camera, TakesItsTopicsAlongWhenItStops) {
  // Arrange: a camera that sends two types of images.
  projectairsim::Logger logger([](const std::string&, projectairsim::LogLevel,
                                  const std::string&) {});
  projectairsim::TopicManager topic_manager(logger);
  CameraServer server(logger);
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  camera_json["capture-settings"] = R"([
      { "image-type": 0, "capture-enabled": true },
      { "image-type": 3, "capture-enabled": true } ])"_json;
  auto camera = projectairsim::Robot::MakeCamera(
      "Eye", true, "ParentLink", topic_manager, server.GetServices());
  projectairsim::Robot::LoadCamera(camera, camera_json);
  const auto count_topics = [&] {
    int count = 0;
    for (const auto name : {"scene_camera", "scene_camera_info",
                            "segmentation_camera", "segmentation_camera_info"})
      count += topic_manager.ContainsTopic(
          std::string("/camera_test_topic/Eye/") + name);
    return count;
  };

  // Act and assert: a topic that stays would still call this camera when
  // somebody subscribes to that of the camera in the next scene.
  projectairsim::Robot::BeginUpdate(camera);
  EXPECT_EQ(count_topics(), 4);
  projectairsim::Robot::EndUpdate(camera);
  EXPECT_EQ(count_topics(), 0);
}

TEST(Camera, DecidesHowItsImagesAreTaken) {
  // Arrange
  constexpr TimeNano kSecond = 1000000000;
  auto camera = projectairsim::Robot::MakeCamera("Eye", true, "ParentLink");
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  camera_json["capture-settings"] = R"([
      { "image-type": 1, "exposure-time": 0.5 },
      { "image-type": 0, "exposure-time": 0.01, "auto-exposure-method": 1,
        "auto-exposure-speed": 1 } ])"_json;

  // Act and assert: before it knows its settings, all images are the same.
  EXPECT_EQ(camera.GetExposure(0, {0.045f}).time, 0.0f);
  EXPECT_EQ(camera.GetExposure(0, {0.045f}).gain, 1.0f);
  // Then it adapts to the light, from one image to the next.
  projectairsim::Robot::LoadCamera(camera, camera_json);
  EXPECT_NEAR(camera.GetExposure(0, {0.18f}).time, 0.01f, 1e-6f);
  EXPECT_NEAR(camera.GetExposure(kSecond, {1.8f}).time, 0.005f, 1e-6f);
  EXPECT_NEAR(camera.GetExposure(2 * kSecond, {1.8f}).time, 0.0025f, 1e-6f);
}

TEST(Camera, WarnsIfItsImagesDontShowWhatTheChipDoes) {
  const auto count_warnings = [](const json& settings, bool is_drawn) {
    int warnings = 0;
    projectairsim::Logger logger([&](const std::string&,
                                     projectairsim::LogLevel level,
                                     const std::string& text) {
      if (level == projectairsim::LogLevel::kWarning &&
          text.find("the chip of a camera") != std::string::npos)
        ++warnings;
    });
    logger.SetLogLevel(projectairsim::LogLevel::kWarning);
    projectairsim::TopicManager topic_manager(logger);
    CameraServer server(logger);
    auto camera = projectairsim::Robot::MakeCamera(
        "Eye", true, "ParentLink", topic_manager, server.GetServices(), logger);
    auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
    camera_json["capture-settings"] = {settings};
    camera_json["capture-settings"][0]["image-type"] = 0;
    projectairsim::Robot::LoadCamera(camera, camera_json);
    if (is_drawn) camera.OfferLens();
    projectairsim::Robot::BeginUpdate(camera);
    projectairsim::Robot::EndUpdate(camera);
    return warnings;
  };

  for (const auto* key : {"exposure-time", "readout-time", "full-well"}) {
    EXPECT_EQ(count_warnings({{key, 0.01}}, false), 1) << key;
    EXPECT_EQ(count_warnings({{key, 0.01}}, true), 0) << key;
  }
  EXPECT_EQ(count_warnings(json::object(), false), 0);
  // The Unreal version blurs in its own way.
  EXPECT_EQ(count_warnings({{"motion-blur-amount", 0.5}}, false), 0);
}

TEST(Camera, DescribesTheLensOfARealCamera) {
  int warnings = 0;
  projectairsim::Logger logger([&](const std::string&,
                                   projectairsim::LogLevel level,
                                   const std::string& text) {
    if (level == projectairsim::LogLevel::kWarning &&
        text.find("lens calibration") != std::string::npos)
      ++warnings;
  });
  logger.SetLogLevel(projectairsim::LogLevel::kWarning);
  for (const bool is_drawn : {true, false}) {
    projectairsim::TopicManager topic_manager(logger);
    InfoReader reader(topic_manager);
    CameraServer server(logger);
    auto camera = projectairsim::Robot::MakeCamera(
        "Eye", true, "ParentLink", topic_manager, server.GetServices(), logger);
    const auto camera_json = MakeCameraWithLens();
    projectairsim::Robot::LoadCamera(camera, camera_json);
    if (is_drawn) camera.OfferLens();
    projectairsim::Robot::BeginUpdate(camera);
    const auto scene = reader.Get("scene_camera_info", 0);
    const auto depth = reader.Get("depth_planar_camera_info", 0);
    EXPECT_EQ(scene.GetDistortionModel(), "plumb_bob");
    EXPECT_EQ(depth.GetWidth(), 376u);
    server.Connect();
    server.Send("SetFieldOfView",
                {{"image_type_id", 0}, {"field_of_view", 60}});
    if (is_drawn) {
      EXPECT_EQ(warnings, 0);
      ExpectNear(scene.GetIntrinsicCameraMatrix(),
                 {458.654, 0, 367.215, 0, 457.296, 248.375, 0, 0, 1});
      ExpectNear(scene.GetProjectionMatrix(),
                 {458.654, 0, 367.215, 0, 0, 457.296, 248.375, 0, 0, 0, 1, 0});
      // An image with half as many pixels in a row, but the same lens
      ExpectNear(depth.GetIntrinsicCameraMatrix(),
                 {229.327, 0, 183.3575, 0, 228.648, 123.9375, 0, 0, 1});
      for (const auto& info : {scene, depth}) {
        EXPECT_EQ(info.GetDistortionParams(),
                  (std::vector<double>{-0.28340811, 0.07395907, 0.00019359,
                                       1.76187114e-05, 0}));
      }
      EXPECT_EQ(server.Receive(), false);  // the lens can't zoom
      EXPECT_EQ(reader.Count("scene_camera_info"), 1u);
    } else {  // the images of this program have no distortion
      EXPECT_EQ(warnings, 1);
      ExpectNear(scene.GetIntrinsicCameraMatrix(),
                 {376, 0, 375.5, 0, 376, 239.5, 0, 0, 1});
      EXPECT_EQ(scene.GetDistortionParams(), std::vector<double>(5, 0.0));
      EXPECT_EQ(server.Receive(), true);
    }
    projectairsim::Robot::EndUpdate(camera);
  }
}

TEST(Camera, RefusesALensThatCantBeRight) {
  const auto load = [](const std::string& key, const json& value) {
    auto camera_json = MakeCameraWithLens();
    camera_json["lens-calibration"][key] = value;
    auto camera = projectairsim::Robot::MakeCamera("Eye", true, "ParentLink");
    projectairsim::Robot::LoadCamera(camera, camera_json);
    return camera.GetCameraSettings().lens_calibration->lens_fov_deg;
  };
  EXPECT_EQ(load("lens-fov-degrees", 170), 170.0);
  EXPECT_THROW(load("image-width", 640), projectairsim::Error);
  EXPECT_THROW(load("camera-matrix", {458, 0, 367}), projectairsim::Error);
  EXPECT_THROW(load("camera-matrix", "458 0 367"), projectairsim::Error);
  EXPECT_THROW(load("distortion-model", "thin_prism"), projectairsim::Error);
  EXPECT_THROW(load("distortion-coefficients", {1, 2}), projectairsim::Error);
  EXPECT_THROW(load("distortion-coefficients", {0, 0, "a", 0}),
               projectairsim::Error);
}

namespace {
// Shows how often somebody drew before it
projectairsim::ImageMessage DrawImage(TimeNano time, uint8_t shade) {
  return projectairsim::ImageMessage(time, 1, 1, "BGR", false, 1,
                                     std::vector<uint8_t>{shade, shade, shade},
                                     0, 0, 0, 1, 0, 0, 0);
}

void Publish(projectairsim::Camera& camera, TimeNano time, uint8_t shade,
             int64_t request_count) {
  std::map<projectairsim::ImageType, projectairsim::ImageMessage> images;
  images.emplace(projectairsim::ImageType::kScene, DrawImage(time, shade));
  camera.AddRequestToCaptureQueue(time);
  camera.PublishImages(std::move(images), request_count);
}

bool WaitForRequest(const projectairsim::Camera& camera, int64_t count) {
  for (int i = 0; i < 500 && camera.GetImageRequestCount() < count; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  return camera.GetImageRequestCount() == count;
}
}  // namespace

TEST(Camera, KnowsWhatAPixelLooksAt) {
  projectairsim::Logger logger(
      [](const std::string&, projectairsim::LogLevel, const std::string&) {});
  const auto load = [&](json camera_json, bool is_real) {
    auto camera = projectairsim::Robot::MakeCamera("Eye", true, "ParentLink");
    projectairsim::Robot::LoadCamera(camera, camera_json);
    if (is_real) camera.OfferLens();
    return camera;
  };
  using projectairsim::ImageType;
  using projectairsim::Vector2;
  using projectairsim::Vector3;
  // The camera is at 1, 2, -3 and looks to the east
  const auto publish = [](projectairsim::Camera& camera) {
    std::map<ImageType, projectairsim::ImageMessage> images;
    const float half = std::sqrt(0.5f);
    images.emplace(ImageType::kScene,
                   projectairsim::ImageMessage(
                       5, 1, 1, "BGR", false, 1, std::vector<uint8_t>(3), 1.0f,
                       2.0f, -3.0f, half, 0.0f, 0.0f, half));
    camera.AddRequestToCaptureQueue(5);
    camera.PublishImages(std::move(images), 0);
  };
  const auto expect_ray = [](projectairsim::Camera& camera, const Vector2& at,
                             const Vector3& wanted) {
    const auto ray = camera.GetRay(ImageType::kScene, at);
    EXPECT_EQ(ray.position, Vector3(1, 2, -3));
    const Vector3 direction = ray.orientation * Vector3::UnitX();
    EXPECT_LT((direction - wanted.normalized()).norm(), 1e-5f)
        << at.transpose() << " looks to " << direction.transpose();
    // No roll: its right side is level
    EXPECT_NEAR((ray.orientation * Vector3::UnitY()).z(), 0.0f, 1e-6f);
  };

  // A picture that is 4 wide and 3 high. With 90 degrees from left to right it
  // sees 4 m of a wall in 2 m distance.
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  camera_json["capture-settings"] = R"([
      { "image-type": 0, "width": 640, "height": 480, "fov-degrees": 90,
        "capture-enabled": true } ])"_json;
  auto camera = load(camera_json, true);
  EXPECT_TRUE(std::isnan(
      camera.GetRay(ImageType::kScene, Vector2(319.5f, 239.5f)).position.x()));
  publish(camera);
  expect_ray(camera, {319.5f, 239.5f}, {0, 1, 0});
  expect_ray(camera, {-0.5f, 239.5f}, {2, 2, 0});  // left is north
  expect_ray(camera, {639.5f, 239.5f}, {-2, 2, 0});
  expect_ray(camera, {319.5f, -0.5f}, {0, 2, -1.5});  // up
  expect_ray(camera, {-0.5f, 479.5f}, {2, 2, 1.5});

  // With a real lens it is what its calibration says
  auto real_camera = load(MakeCameraWithLens(), true);
  publish(real_camera);
  expect_ray(real_camera, {367.215f, 248.375f}, {0, 1, 0});
  expect_ray(real_camera, {499.905569f, 160.188745f}, {-0.3f, 1, -0.2f});

  // No light gets to the corners of this one
  camera_json = MakeCameraWithLens();
  camera_json["lens-calibration"]["lens-fov-degrees"] = 60;
  auto round_camera = load(camera_json, true);
  publish(round_camera);
  expect_ray(round_camera, {367.215f, 248.375f}, {0, 1, 0});
  const auto nothing = round_camera.GetRay(ImageType::kScene, Vector2(0, 0));
  EXPECT_TRUE(std::isnan(nothing.position.x()));
  EXPECT_TRUE(nothing.orientation.coeffs().allFinite());
}

// A client may have moved something since the last images, though the time of
// the simulation is still the same
TEST(Camera, AnswersEachRequestInAPauseWithNewImages) {
  projectairsim::Logger logger(
      [](const std::string&, projectairsim::LogLevel, const std::string&) {});
  CameraServer server(logger);
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  camera_json["capture-settings"] =
      R"([{ "image-type": 0, "capture-enabled": true }])"_json;
  auto camera = projectairsim::Robot::MakeCamera(
      "Eye", true, "ParentLink", projectairsim::TopicManager(logger),
      server.GetServices());
  projectairsim::Robot::LoadCamera(camera, camera_json);
  projectairsim::Robot::BeginUpdate(camera);
  server.Connect();

  const TimeNano now = projectairsim::SimClock::Get()->NowSimNanos();
  EXPECT_EQ(camera.GetImageRequestCount(), 0);
  Publish(camera, now, 10, 0);
  for (uint8_t i = 1; i <= 3; ++i) {
    server.Send("GetImages", {{"image_type_ids", {0}}});
    ASSERT_TRUE(WaitForRequest(camera, i));
    // These were captured before the request, but came after it
    Publish(camera, now, static_cast<uint8_t>(10 * i + 1), i - 1);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    Publish(camera, now, static_cast<uint8_t>(10 * i + 2), i);
    // Took longer to pack than the newer ones
    Publish(camera, now, static_cast<uint8_t>(10 * i + 3), i - 1);
    const json answer = server.Receive();
    ASSERT_TRUE(answer.contains("0")) << answer;
    EXPECT_EQ(answer["0"]["data"][0], 10 * i + 2);
  }

  // The clock may run on during a step. So images can be older than a request
  // though they were captured after it.
  server.Send("GetImages", {{"image_type_ids", {0}}});
  ASSERT_TRUE(WaitForRequest(camera, 4));
  Publish(camera, now - 1, 50, 4);
  const json older = server.Receive();
  ASSERT_TRUE(older.contains("0")) << older;
  EXPECT_EQ(older["0"]["data"][0], 50);

  // A program that does not count them answers with images of the right time
  server.Send("GetImages", {{"image_type_ids", {0}}});
  ASSERT_TRUE(WaitForRequest(camera, 5));
  Publish(camera, now - 1, 98, projectairsim::Camera::kAnyRequest);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  Publish(camera, now, 99, projectairsim::Camera::kAnyRequest);
  const json answer = server.Receive();
  ASSERT_TRUE(answer.contains("0")) << answer;
  EXPECT_EQ(answer["0"]["data"][0], 99);
  projectairsim::Robot::EndUpdate(camera);
}

TEST(Camera, StopsAndFreezesOnCommand) {
  using projectairsim::ImageType;
  using Images = std::map<ImageType, uint8_t>;  // the shade of each type
  projectairsim::Logger logger(
      [](const std::string&, projectairsim::LogLevel, const std::string&) {});
  projectairsim::TopicManager topic_manager(logger);
  std::mutex mutex;
  std::vector<std::string> told;  // topic, time and shade of each image
  topic_manager.SetCallbackTopicPublished([&](const std::string& path,
                                              const projectairsim::MessageType&,
                                              const std::string& body) {
    if (path.find("camera_info") != std::string::npos) return;
    projectairsim::ImageMessage image;
    image.Deserialize(body);
    std::lock_guard<std::mutex> lock(mutex);
    told.push_back(path.substr(path.rfind('/') + 1) + " " +
                   std::to_string(image.GetTimestamp()) + " " +
                   std::to_string(image.GetPixelVector().at(0)) + " " +
                   std::to_string(image.GetPositionData().at(0)));
  });
  topic_manager.SetTopicPublishedCallbackEnabled(true);
  CameraServer server(logger);
  auto camera_json = projectairsim::Robot::GetBasicCameraConfig();
  camera_json["capture-settings"] =
      R"([{ "image-type": 1, "capture-enabled": true },
          { "image-type": 3, "capture-enabled": true }])"_json;
  auto camera = projectairsim::Robot::MakeCamera(
      "Eye", true, "ParentLink", topic_manager, server.GetServices());
  projectairsim::Robot::LoadCamera(camera, camera_json);
  projectairsim::Robot::BeginUpdate(camera);
  server.Connect();

  auto publish = [&](TimeNano time, const Images& shades) {
    std::map<ImageType, projectairsim::ImageMessage> images;
    for (const auto& [type, shade] : shades) {
      images.emplace(type, projectairsim::ImageMessage(
                               time, 1, 1, "BGR", false, 1,
                               std::vector<uint8_t>{shade, shade, shade},
                               time * 1.0f, 0, 0, 1, 0, 0, 0));
    }
    camera.AddRequestToCaptureQueue(time);
    camera.PublishImages(std::move(images), camera.GetImageRequestCount());
  };
  auto expect_told = [&](const std::vector<std::string>& expected) {
    for (int i = 0; i < 100; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      std::lock_guard<std::mutex> lock(mutex);
      if (told.size() >= expected.size() && i > 5) break;
    }
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(told, expected);
    told.clear();
  };
  auto set_fault = [&](const std::string& fault) {
    server.Send("SetFault",
                {{"fault", fault}, {"seconds", 0}, {"drift", json::array()}});
    EXPECT_EQ(server.Receive(), true);
  };
  const auto depth = ImageType::kDepthPlanar;
  const auto labels = ImageType::kSegmentation;

  projectairsim::Robot::Update(camera, 1000);
  publish(1000, {{depth, 1}, {labels, 2}});
  expect_told({"depth_planar_camera 1000 1 1000.000000",
               "segmentation_camera 1000 2 1000.000000"});

  // It shows all its last images again, from where it took them
  set_fault("freeze");
  projectairsim::Robot::Update(camera, 2000);
  publish(1900, {{depth, 3}, {labels, 4}});  // taken before
  publish(2000, {{depth, 5}});
  expect_told({"depth_planar_camera 1900 3 1900.000000",
               "segmentation_camera 1900 4 1900.000000",
               "depth_planar_camera 2000 3 1900.000000",
               "segmentation_camera 2000 4 1900.000000"});
  server.Send("GetImages", {{"image_type_ids", {1, 3}}});
  ASSERT_TRUE(WaitForRequest(camera, 1));
  publish(2000, {{depth, 6}, {labels, 7}});
  const json answer = server.Receive();
  EXPECT_EQ(answer["1"]["data"][0], 3);
  EXPECT_EQ(answer["3"]["data"][0], 4);
  told.clear();

  set_fault("stop");
  projectairsim::Robot::Update(camera, 3000);
  EXPECT_TRUE(camera.HasStopped());
  publish(3000, {{depth, 8}, {labels, 9}});
  expect_told({});
  server.Send("GetImages", {{"image_type_ids", {1}}});
  EXPECT_NE(server.ReceiveText().find("because of a fault"), std::string::npos);

  set_fault("none");
  projectairsim::Robot::Update(camera, 4000);
  EXPECT_FALSE(camera.HasStopped());
  publish(3500, {{depth, 8}, {labels, 9}});  // taken before
  publish(4000, {{depth, 10}, {labels, 11}});
  expect_told({"depth_planar_camera 4000 10 4000.000000",
               "segmentation_camera 4000 11 4000.000000"});
  projectairsim::Robot::EndUpdate(camera);
}
