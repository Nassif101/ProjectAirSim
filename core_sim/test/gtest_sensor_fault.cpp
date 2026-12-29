// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <string>
#include <tuple>
#include <vector>

#include "core_sim/actor/robot.hpp"
#include "core_sim/earth_utils.hpp"
#include "core_sim/error.hpp"
#include "core_sim/message/battery_message.hpp"
#include "core_sim/message/distance_sensor_message.hpp"
#include "core_sim/message/radar_detection_message.hpp"
#include "core_sim/message/radar_track_message.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/scene.hpp"
#include "core_sim/sensors/battery.hpp"
#include "core_sim/sensors/radar.hpp"
#include "core_sim/sensors/sensor.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "sensor_scene.hpp"
#include "sensors/sensor_fault.hpp"

using projectairsim::SensorFault;
using Type = projectairsim::SensorFault::Type;

TEST(SensorFault, StartsWithTheNextStepAndEndsInTime) {
  SensorFault fault;
  fault.Update(1000);
  EXPECT_EQ(fault.GetType(1000), Type::kNone);

  fault.Set("freeze", 2e-6, {}, 0);
  EXPECT_EQ(fault.GetType(1500), Type::kNone);
  fault.Update(4000);
  EXPECT_EQ(fault.GetType(3999), Type::kNone);
  EXPECT_EQ(fault.GetType(4000), Type::kFreeze);
  fault.Update(5000);
  EXPECT_EQ(fault.GetType(5999), Type::kFreeze);
  EXPECT_EQ(fault.GetType(6000), Type::kNone);
}

TEST(SensorFault, StaysUntilTheNextOne) {
  SensorFault fault;
  fault.Set("stop", 0, {}, 0);
  fault.Update(1000);
  EXPECT_EQ(fault.GetType(1000), Type::kStop);
  EXPECT_EQ(fault.GetType(std::numeric_limits<TimeNano>::max()), Type::kStop);

  fault.Set("none", 0, {}, 0);
  EXPECT_EQ(fault.GetType(1500), Type::kStop);
  fault.Update(2000);
  EXPECT_EQ(fault.GetType(2000), Type::kNone);
  // Readings from before can still be on their way
  EXPECT_EQ(fault.GetType(1999), Type::kStop);
  EXPECT_EQ(fault.GetType(999), Type::kNone);
}

TEST(SensorFault, DriftsAwayFromItsStart) {
  SensorFault fault;
  fault.Set("drift", 3, {0.5f, -2.0f}, 3);
  fault.Update(1'000'000'000);
  EXPECT_EQ(fault.GetType(1'000'000'000), Type::kDrift);
  EXPECT_EQ(fault.GetDrift(0, 1'000'000'000), 0.0f);
  EXPECT_FLOAT_EQ(fault.GetDrift(0, 3'500'000'000), 1.25f);
  EXPECT_FLOAT_EQ(fault.GetDrift(1, 3'500'000'000), -5.0f);
  EXPECT_EQ(fault.GetDrift(2, 3'500'000'000), 0.0f);  // It got no number
  EXPECT_EQ(fault.GetDrift(0, 4'000'000'000), 0.0f);  // over

  // The next one starts from 0 again
  fault.Set("drift", 0, {0.5f}, 3);
  fault.Update(5'000'000'000);
  EXPECT_FLOAT_EQ(fault.GetDrift(0, 6'000'000'000), 0.5f);
  EXPECT_EQ(fault.GetDrift(1, 6'000'000'000), 0.0f);
  // A late reading still has the last one
  EXPECT_FLOAT_EQ(fault.GetDrift(1, 3'500'000'000), -5.0f);
}

TEST(SensorFault, RefusesWhatMakesNoSense) {
  const float infinite = std::numeric_limits<float>::infinity();
  SensorFault fault;
  fault.Set("freeze", 0, {}, 3);
  fault.Update(1000);
  EXPECT_THROW(fault.Set("explode", 0, {}, 3), projectairsim::Error);
  EXPECT_THROW(fault.Set("", 0, {}, 3), projectairsim::Error);
  EXPECT_THROW(fault.Set("stop", -1, {}, 3), projectairsim::Error);
  EXPECT_THROW(fault.Set("stop", std::nan(""), {}, 3), projectairsim::Error);
  EXPECT_THROW(fault.Set("stop", 1e10, {}, 3), projectairsim::Error);
  EXPECT_THROW(fault.Set("stop", 0, {1}, 3), projectairsim::Error);
  EXPECT_THROW(fault.Set("drift", 0, {}, 3), projectairsim::Error);
  EXPECT_THROW(fault.Set("drift", 0, {1, 2, 3, 4}, 3), projectairsim::Error);
  EXPECT_THROW(fault.Set("drift", 0, {1, infinite}, 3), projectairsim::Error);
  EXPECT_THROW(fault.Set("drift", 0, {1}, 0), projectairsim::Error);
  EXPECT_THROW(fault.Set("block", 0, {}, 1), projectairsim::Error);
  EXPECT_THROW(fault.Set("block", 0, {1}, 1, true), projectairsim::Error);
  // and keeps the old fault then
  EXPECT_EQ(fault.GetType(1000), Type::kFreeze);
}

TEST(SensorFault, BlocksATube) {
  SensorFault fault;
  fault.Set("block", 2, {}, 1, true);
  fault.Update(1000);
  EXPECT_EQ(fault.GetType(1000), Type::kBlock);
  EXPECT_EQ(fault.GetType(2'000'001'000), Type::kNone);
}

namespace {

constexpr TimeNano kStep = 3'000'000;
constexpr int kSteps = 334;        // a bit more than 1 s
constexpr int kFaultStep = 101;    // the first with a fault
constexpr double kDuration = 0.3;  // s
constexpr TimeNano kFaultStart = kFaultStep * kStep;
constexpr TimeNano kFaultEnd = kFaultStart + 300'000'000;

// One of each kind but the camera. All of them have errors, so they never tell
// the same twice.
json MakeSensors() {
  auto sensors = R"([
    {"type": "imu"},
    {"type": "gps", "update-frequency": 50, "horizontal-noise-sigma": 0.5,
     "vertical-noise-sigma": 1, "velocity-noise-sigma": 0.1},
    {"type": "barometer", "uncorrelated-noise-sigma": 2},
    {"type": "magnetometer", "noise-sigma": "0.01 0.01 0.01"},
    {"type": "airspeed", "uncorrelated-noise-sigma": 2},
    {"type": "battery", "battery-mode": "simple-discharge-mode",
     "battery-drain-rate-on-start": 1},
    {"type": "radar"}
  ])"_json;
  for (auto& sensor : sensors) {
    sensor["id"] = sensor["type"];
    sensor["enabled"] = true;
    sensor["parent-link"] = "Frame";
  }
  auto altimeter = MakeAltimeter();
  altimeter["range-noise-sigma"] = 0.05;
  sensors.push_back(altimeter);
  auto flow = MakeFlowSensor();
  flow["flow-noise-sigma"] = 0.05;
  sensors.push_back(flow);
  auto scanner = MakeScanner();
  scanner["range-noise-sigma"] = 0.05;
  scanner["points-per-second"] = 9500;
  sensors.push_back(scanner);
  return sensors;
}

using Sensors = std::vector<std::reference_wrapper<projectairsim::Sensor>>;
using Messages = std::map<std::string, std::vector<json>>;  // of each topic

// What the program that draws the scene does after a step
void PublishRadar(const Sensors& sensors, int step) {
  for (const auto& sensor : sensors) {
    if (sensor.get().GetType() != projectairsim::SensorType::kRadar) continue;
    auto& radar = static_cast<projectairsim::Radar&>(sensor.get());
    const float range = static_cast<float>(step);
    const projectairsim::Pose pose;
    radar.PublishRadarDetectionMsg(projectairsim::RadarDetectionMessage(
        step * kStep, {projectairsim::RadarDetection(range, 0, 0, 0, 1)},
        pose));
    projectairsim::RadarTrack track;
    track.range_est = range;
    radar.PublishRadarTrackMsg(
        projectairsim::RadarTrackMessage(step * kStep, {track}, pose));
  }
}

// What the sensors tell. `on_step` is called in each step before they measure.
Messages Record(const std::function<void(int, const Sensors&)>& on_step) {
  Messages messages;
  std::mutex mutex;
  auto scene = LoadSceneWithSensors(MakeSensors());
  scene.LetSensorsLookAround();
  auto& robot = static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
  const Sensors sensors = robot.GetSensors();
  scene.SetCallbackTopicPublished([&](const std::string& topic,
                                      const projectairsim::MessageType&,
                                      const std::string& body) {
    const std::string folder = "/sensors/";
    const size_t start = topic.find(folder);
    if (start == std::string::npos) return;
    std::lock_guard<std::mutex> lock(mutex);
    messages[topic.substr(start + folder.size())].push_back(
        json::from_msgpack(body));
  });
  int step = 0;
  scene.SetCallbackPhysicsStep([&](TimeNano) {
    if (step > 0) PublishRadar(sensors, step);
    on_step(++step, sensors);
  });
  scene.SetCallbackPhysicsSetWrenches([]() {});
  projectairsim::Simulator::StartScene(scene);
  for (int i = 0; i < kSteps; ++i) scene.ExternalTick(kStep);
  // Messages are sent by another thread
  for (size_t last = 1, count = 0; last != count;) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    std::lock_guard<std::mutex> lock(mutex);
    last = count;
    count = 0;
    for (const auto& [id, told] : messages) count += told.size();
  }
  projectairsim::Simulator::StopScene(scene);
  scene.SetCallbackTopicPublished(nullptr);
  return messages;
}

Messages RecordWithFault(const std::string& fault) {
  return Record([&](int step, const Sensors& sensors) {
    if (step == kFaultStep) {
      for (const auto& sensor : sensors)
        sensor.get().SetFault(fault, kDuration);
    }
    // It began in the last step and ends before this one
    const bool has_stopped =
        fault == "stop" && step > kFaultStep && (step - 1) * kStep < kFaultEnd;
    for (const auto& sensor : sensors)
      EXPECT_EQ(sensor.get().HasStopped(), has_stopped) << "step " << step;
  });
}

TimeNano GetTime(const json& message) { return message["time_stamp"]; }

bool IsInFault(const json& message) {
  return GetTime(message) >= kFaultStart && GetTime(message) < kFaultEnd;
}

const std::vector<std::string> kTopics = {
    "imu/imu_kinematics",        "gps/gps",           "barometer/barometer",
    "magnetometer/magnetometer", "airspeed/airspeed", "battery/battery",
    "Altimeter/distance_sensor", "Lidar1/lidar",      "radar/radar_detections",
    "radar/radar_tracks",        "Flow/optical_flow"};

}  // namespace

TEST(SensorFault, OnlyAirspeedSensorsHaveATube) {
  auto scene = LoadSceneWithSensors(MakeSensors());
  auto& robot = static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
  int blocked = 0;
  for (const auto& sensor : robot.GetSensors()) {
    if (sensor.get().GetType() == projectairsim::SensorType::kAirspeed) {
      EXPECT_NO_THROW(sensor.get().SetFault("block"));
      ++blocked;
    } else {
      EXPECT_THROW(sensor.get().SetFault("block"), projectairsim::Error)
          << sensor.get().GetId();
    }
  }
  EXPECT_EQ(blocked, 1);
}

TEST(SensorFault, LetsEverySensorStop) {
  auto usual = Record([](int, const Sensors&) {});
  auto stopped = RecordWithFault("stop");
  for (const auto& topic : kTopics) {
    // They go on as if nothing had happened
    std::vector<json> expected;
    for (const auto& message : usual[topic]) {
      if (!IsInFault(message)) expected.push_back(message);
    }
    EXPECT_GE(expected.size(), 7u) << topic;
    EXPECT_GE(usual[topic].size(), expected.size() + 3) << topic;
    EXPECT_TRUE(stopped[topic] == expected) << topic;
  }
}

TEST(SensorFault, LetsEverySensorFreeze) {
  auto usual = Record([](int, const Sensors&) {});
  auto frozen = RecordWithFault("freeze");
  for (const auto& topic : kTopics) {
    auto expected = usual[topic];
    ASSERT_GE(expected.size(), 10u) << topic;
    json last;
    int count = 0;
    for (auto& message : expected) {
      if (!IsInFault(message)) {
        last = message;
        continue;
      }
      EXPECT_FALSE(last.is_null()) << topic;
      last["time_stamp"] = message["time_stamp"];
      if (topic == "gps/gps")
        last["time_utc_millis"] = message["time_utc_millis"];
      EXPECT_FALSE(message == last) << topic;  // unlike in the usual run
      message = last;
      ++count;
    }
    EXPECT_GE(count, 3) << topic;
    EXPECT_TRUE(frozen[topic] == expected) << topic;
  }
}

TEST(SensorFault, FreezesAfterTheFirstReadingIfThereIsNoneYet) {
  const auto frozen = Record([](int step, const Sensors& sensors) {
    if (step == 1) {
      for (const auto& sensor : sensors) sensor.get().SetFault("freeze");
    }
  });
  auto usual = Record([](int, const Sensors&) {});
  for (const auto& topic : kTopics) {
    const auto& told = frozen.at(topic);
    ASSERT_EQ(told.size(), usual[topic].size()) << topic;
    EXPECT_TRUE(told.front() == usual[topic].front()) << topic;
    auto last = told.back();
    last["time_stamp"] = told.front()["time_stamp"];
    if (topic == "gps/gps")
      last["time_utc_millis"] = told.front()["time_utc_millis"];
    EXPECT_TRUE(last == told.front()) << topic;
  }
}

namespace {

std::vector<double> GetXyz(const json& vector) {
  return {vector["x"], vector["y"], vector["z"]};
}

// What can drift in a message, in the order of the numbers for it. `usual` is
// the message without a drift.
std::vector<double> GetValues(const std::string& topic, const json& message,
                              const json& usual) {
  if (topic == "imu/imu_kinematics") {
    auto values = GetXyz(message["angular_velocity"]);
    for (const double value : GetXyz(message["linear_acceleration"]))
      values.push_back(value);
    return values;
  }
  if (topic == "gps/gps") {
    // From degrees to m
    const double degree = M_PI / 180;
    const double to_north = projectairsim::EarthUtils::kEarthRadius * degree;
    const double to_east =
        to_north * std::cos(usual["latitude"].get<double>() * degree);
    return {message["latitude"].get<double>() * to_north,
            message["longitude"].get<double>() * to_east,
            -message["altitude"].get<double>()};
  }
  if (topic == "barometer/barometer") return {message["altitude"]};
  if (topic == "magnetometer/magnetometer")
    return GetXyz(message["magnetic_field_body"]);
  if (topic == "airspeed/airspeed") return {message["diff_pressure"]};
  if (topic == "Flow/optical_flow") {
    const double time = message["integration_time"];
    return {message["flow_x"].get<double>() / time,
            message["flow_y"].get<double>() / time};
  }
  return {message["current_distance"]};
}

}  // namespace

TEST(SensorFault, LetsReadingsRunAway) {
  const std::map<std::string, std::vector<float>> drifts = {
      {"imu/imu_kinematics", {0.1f, -0.2f, 0.3f, 1, -2, 3}},
      {"gps/gps", {3, -4, 5}},
      {"barometer/barometer", {-6}},
      {"magnetometer/magnetometer", {0.1f, 0.2f, -0.3f}},
      {"airspeed/airspeed", {20}},
      {"Altimeter/distance_sensor", {1.5f}},
      {"Flow/optical_flow", {0.3f, -0.4f}}};
  auto usual = Record([](int, const Sensors&) {});
  auto drifting = Record([&](int step, const Sensors& sensors) {
    if (step != kFaultStep) return;
    for (const auto& sensor : sensors) {
      const auto drift = drifts.lower_bound(sensor.get().GetId() + "/");
      const bool can_drift = drift != drifts.end() &&
                             drift->first.find(sensor.get().GetId() + "/") == 0;
      if (can_drift)
        sensor.get().SetFault("drift", 0, drift->second);
      else
        EXPECT_THROW(sensor.get().SetFault("drift", 0, {1}),
                     projectairsim::Error);
    }
  });
  for (const auto& [topic, drift] : drifts) {
    ASSERT_EQ(drifting[topic].size(), usual[topic].size()) << topic;
    // Positions on the earth in degrees are only that exact
    const double limit = topic == "gps/gps" ? 0.01 : 2e-3;
    int count = 0;
    for (size_t i = 0; i < usual[topic].size(); ++i) {
      const auto& reading = usual[topic][i];
      const auto expected = GetValues(topic, reading, reading);
      const auto told = GetValues(topic, drifting[topic][i], reading);
      ASSERT_EQ(told.size(), drift.size());
      const double time =
          std::max<TimeNano>(GetTime(reading) - kFaultStart, 0) * 1e-9;
      for (size_t value = 0; value < drift.size(); ++value) {
        ASSERT_NEAR(told[value] - expected[value], drift[value] * time, limit)
            << topic << ", value " << value << " after " << time << " s";
      }
      if (time > 0.6) ++count;
    }
    EXPECT_GE(count, 3) << topic;
  }

  // The pressure fits the altitude, and the velocity stays right
  const auto& last_pressure = drifting["barometer/barometer"].back();
  EXPECT_NEAR(
      projectairsim::EarthUtils::GetPressureAltitude(last_pressure["pressure"]),
      last_pressure["altitude"], 0.02);
  EXPECT_TRUE(drifting["gps/gps"].back()["velocity"] ==
              usual["gps/gps"].back()["velocity"]);
  // So does the rest of what the motion sensor tells
  EXPECT_TRUE(drifting["imu/imu_kinematics"].back()["orientation"] ==
              usual["imu/imu_kinematics"].back()["orientation"]);
}

TEST(SensorFault, KeepsADriftingDistanceInItsRange) {
  for (const float speed : {-10.0f, 100.0f}) {
    const auto messages = Record([&](int step, const Sensors& sensors) {
      for (const auto& sensor : sensors) {
        if (step == kFaultStep && sensor.get().GetId() == "Altimeter")
          sensor.get().SetFault("drift", 0, {speed});
      }
    });
    EXPECT_EQ(
        messages.at("Altimeter/distance_sensor").back()["current_distance"],
        speed < 0 ? 0.5f : 30.0f);
  }
}

// 0 means that something is too close, and infinite that nothing is there
TEST(SensorFault, LetsOnlyDistancesDrift) {
  const float infinite = std::numeric_limits<float>::infinity();
  for (const auto& [setting, value, expected] :
       std::vector<std::tuple<std::string, float, float>>{
           {"min-distance", 20.0f, 0.0f}, {"max-distance", 1.0f, infinite}}) {
    auto altimeter = MakeAltimeter();
    altimeter[setting] = value;
    auto scene = LoadSceneWithSensors(json::array({altimeter}));
    scene.LetSensorsLookAround();
    auto& robot =
        static_cast<projectairsim::Robot&>(scene.GetActors()[0].get());
    robot.GetSensors()[0].get().SetFault("drift", 0, {-5});
    const auto messages = GetMessages<projectairsim::DistanceSensorMessage>(
        &scene, "Altimeter/distance_sensor", 100, 5);
    ASSERT_GE(messages.size(), 5u);
    for (const auto& message : messages)
      EXPECT_EQ(message.GetCurrentDistance(), expected) << setting;
  }
}

// Somebody can also ask it, instead of waiting for its messages
TEST(SensorFault, LetsTheBatteryAnswerWithItsLastReading) {
  for (const std::string fault : {"stop", "freeze"}) {
    std::vector<std::string> answers;
    const auto messages = Record([&](int step, const Sensors& sensors) {
      for (const auto& sensor : sensors) {
        if (sensor.get().GetType() != projectairsim::SensorType::kBattery)
          continue;
        const auto& battery =
            static_cast<const projectairsim::Battery&>(sensor.get());
        if (step == kFaultStep) sensor.get().SetFault(fault, kDuration);
        answers.push_back(
            battery.GetState().getData()["battery_pct_remaining"].dump());
      }
    });
    const auto& told = messages.at("battery/battery");
    // Each answer is from before the step in which it was given
    const size_t last = kFaultStep - 1;
    EXPECT_EQ(answers[last], told[last - 1]["battery_pct_remaining"].dump());
    EXPECT_NE(answers[last], answers[last - 1]);
    for (size_t i = last + 1; i <= last + 100; ++i)
      ASSERT_EQ(answers[i], answers[last]) << fault << i;
    EXPECT_NE(answers[last + 101], answers[last]);
  }
}
