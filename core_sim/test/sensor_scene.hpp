// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef CORE_SIM_TEST_SENSOR_SCENE_HPP_
#define CORE_SIM_TEST_SENSOR_SCENE_HPP_

#include <chrono>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/message/lidar_message.hpp"
#include "core_sim/scene.hpp"
#include "core_sim/service_manager.hpp"
#include "json.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"

using json = nlohmann::json;

namespace microsoft {
namespace projectairsim {

class Simulator {
 public:
  static Scene MakeScene() { return MakeScene(ServiceManager(MakeLogger())); }

  static Logger MakeLogger() {
    return Logger([](const std::string& component, LogLevel level,
                     const std::string& message) {
      if (level == LogLevel::kVerbose) return;
      std::lock_guard<std::mutex> lock(GetLogMutex());
      GetLog().push_back(message);
    });
  }
  // How many messages with this text the scenes have logged so far
  static int CountLogged(const std::string& text) {
    std::lock_guard<std::mutex> lock(GetLogMutex());
    int count = 0;
    for (const auto& message : GetLog())
      count += message.find(text) != std::string::npos;
    return count;
  }

  static Scene MakeScene(const ServiceManager& service_manager) {
    Logger logger = MakeLogger();
    // Scene retains this path by reference for later robot loading.
    static const std::string working_simulation_path;
    return Scene(logger, TopicManager(logger), "", service_manager,
                 StateManager(logger), working_simulation_path);
  }

  static void StartScene(Scene& scene) { scene.Start(); }

  static void StopScene(Scene& scene) { scene.Stop(); }

  static void UnloadScene(Scene& scene) { scene.Unload(); }

  static void LoadScene(Scene& scene, ConfigJson config_json) {
    scene.LoadWithJSON(config_json);
  }

 private:
  static std::mutex& GetLogMutex() {
    static std::mutex mutex;
    return mutex;
  }
  static std::vector<std::string>& GetLog() {
    static std::vector<std::string> log;
    return log;
  }
};

}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;

// A scene with a robot that hangs in the air and has these sensors. Somebody
// listens to all of them, or nobody to any of them.
inline projectairsim::Scene LoadSceneWithSensors(
    const json& sensors, bool is_heard = true,
    const std::string& world_type = "gap",
    const json& segmentation = {{"initialize-ids", true}}) {
  json config = R"({
    "id": "a",
    "clock": {"type": "engine-driven", "step-ns": 3000000},
    "enable-sim-topic-callback": true,
    "world": {"type": "gap", "seed": 3, "people": 1, "other-drones": 0},
    "actors": [{
      "type": "robot",
      "name": "Drone1",
      "origin": {"xyz": "0 0 -2", "rpy-deg": "0 0 20"},
      "robot-config": {
        "physics-type": "non-physics",
        "links": [{"name": "Frame"}]
      }
    }]
  })"_json;
  config["actors"][0]["robot-config"]["sensors"] = sensors;
  config["enable-sim-topic-callback"] = is_heard;
  config["world"]["type"] = world_type;
  config["segmentation"] = segmentation;
  auto scene = projectairsim::Simulator::MakeScene();
  projectairsim::Simulator::LoadScene(scene, config);
  return scene;
}

// Sees everything below it, from the horizon to straight down
inline json MakeScanner() {
  return R"({
    "id": "Lidar1",
    "type": "lidar",
    "enabled": true,
    "parent-link": "Frame",
    "lidar-type": "generic_cylindrical",
    "number-of-channels": 19,
    "range": 50,
    "points-per-second": 190000,
    "report-frequency": 10,
    "horizontal-rotation-frequency": 10,
    "vertical-fov-upper-deg": 0,
    "vertical-fov-lower-deg": -90,
    "report-no-return-points": false,
    "origin": {"xyz": "0 0 0", "rpy-deg": "0 0 0"}
  })"_json;
}

// Lets a scene run for some steps and gathers what one of its sensors tells
template <typename TMessage>
std::vector<TMessage> GetMessages(
    projectairsim::Scene* scene, const std::string& sensor_topic, int steps,
    size_t expected,
    const std::function<void(TimeNano)>& physics_step = [](TimeNano) {}) {
  std::mutex mutex;
  std::vector<TMessage> messages;
  scene->SetCallbackTopicPublished([&](const std::string& topic,
                                       const projectairsim::MessageType&,
                                       const std::string& body) {
    if (topic.find("/sensors/" + sensor_topic) == std::string::npos) return;
    TMessage message;
    message.Deserialize(body);
    std::lock_guard<std::mutex> lock(mutex);
    messages.push_back(message);
  });
  scene->SetCallbackPhysicsStep(physics_step);
  scene->SetCallbackPhysicsSetWrenches([]() {});
  projectairsim::Simulator::StartScene(*scene);
  for (int i = 0; i < steps; ++i) scene->ExternalTick(3000000);
  // Messages are sent by another thread
  for (int i = 0; i < 100; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std::lock_guard<std::mutex> lock(mutex);
    if (messages.size() >= expected && i >= 5) break;
  }
  projectairsim::Simulator::StopScene(*scene);
  scene->SetCallbackTopicPublished(nullptr);
  return messages;
}

inline std::vector<projectairsim::LidarMessage> GetScans(
    projectairsim::Scene* scene, int steps, size_t expected,
    const std::function<void(TimeNano)>& physics_step = [](TimeNano) {}) {
  return GetMessages<projectairsim::LidarMessage>(scene, "Lidar1/lidar", steps,
                                                  expected, physics_step);
}

// Looks straight down
inline json MakeAltimeter() {
  return R"({
    "id": "Altimeter",
    "type": "distance-sensor",
    "enabled": true,
    "parent-link": "Frame",
    "report-frequency": 50,
    "min-distance": 0.5,
    "max-distance": 30,
    "beam-angle-deg": 5,
    "origin": {"xyz": "0 0 0.25", "rpy-deg": "0 -90 0"}
  })"_json;
}

// Looks straight down too, with what is ahead at the top of its picture
inline json MakeFlowSensor() {
  return R"({
    "id": "Flow",
    "type": "optical-flow",
    "enabled": true,
    "parent-link": "Frame",
    "report-frequency": 50,
    "origin": {"xyz": "0 0 0.25", "rpy-deg": "0 -90 0"}
  })"_json;
}

#endif  // CORE_SIM_TEST_SENSOR_SCENE_HPP_
