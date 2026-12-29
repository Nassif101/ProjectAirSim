// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "MavLinkConnection.hpp"
#include "MavLinkMessages.hpp"
#include "Semaphore.hpp"
#include "flat_ground.hpp"
#include "flown_drone.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "mavlink_api.hpp"

using mavlink_utils::Semaphore;
using mavlinkcom::MavLinkConnection;

TEST(MavLinkSemaphore, StopsWaitingWhenTheTimeIsUp) {
  Semaphore never_posted;
  auto waiting = std::async(std::launch::async,
                            [&] { return never_posted.timed_wait(50); });
  EXPECT_EQ(waiting.wait_for(std::chrono::seconds(5)),
            std::future_status::ready);
  never_posted.post();  // lets go of it if it waits for too long
  EXPECT_FALSE(waiting.get());
}

// PX4 can be stopped at any time. We only notice when we send something, and
// this must not end the whole simulator, as writing to a broken pipe does.
TEST(MavLinkConnection, ReportsThatTheOtherSideIsGone) {
  constexpr int kPort = 14596;
  auto px4 = std::async(std::launch::async, [] {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    return MavLinkConnection::connectTcp("px4", "127.0.0.1", "127.0.0.1",
                                         kPort);
  });
  const auto us = std::make_shared<MavLinkConnection>();
  us->acceptTcp("us", "127.0.0.1", kPort);
  px4.get()->close();

  bool noticed = false;
  for (int i = 0; i < 1000 && !noticed; ++i) {
    try {
      us->sendMessage(mavlinkcom::MavLinkHeartbeat());
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } catch (const std::exception&) {
      noticed = true;
    }
  }
  EXPECT_TRUE(noticed);
  us->close();
}

// PX4 in the simulator: we listen on a port, PX4 speaks first, and our commands
// have to find their way back to it.
TEST(MavLinkConnection, AnswersWhoeverSpokeFirst) {
  constexpr int kPort = 14599;
  constexpr int kPatience = 5000;  // ms
  Semaphore we_heard, px4_heard;

  const auto us = MavLinkConnection::connectLocalUdp("us", "127.0.0.1", kPort);
  us->subscribe([&](std::shared_ptr<MavLinkConnection>,
                    const mavlinkcom::MavLinkMessage&) { we_heard.post(); });
  const auto px4 = MavLinkConnection::connectRemoteUdp("px4", "127.0.0.1",
                                                       "127.0.0.1", kPort);
  px4->subscribe([&](std::shared_ptr<MavLinkConnection>,
                     const mavlinkcom::MavLinkMessage&) { px4_heard.post(); });

  px4->sendMessage(mavlinkcom::MavLinkHeartbeat());
  EXPECT_TRUE(we_heard.timed_wait(kPatience));
  EXPECT_NO_THROW(us->sendMessage(mavlinkcom::MavLinkHeartbeat()));
  EXPECT_TRUE(px4_heard.timed_wait(kPatience));

  px4->close();
  us->close();
}

// The newest fields stand at the end of a message. Only MAVLink 2 has them.
TEST(MavLinkConnection, SendsTheNewestFieldsToThoseWhoKnowThem) {
  for (const int version : {1, 2}) {
    mavlinkcom::MavLinkDistanceSensor sent, got;
    int got_length = 0;
    Semaphore heard;
    const auto px4 =
        MavLinkConnection::connectLocalUdp("px4", "127.0.0.1", 14599);
    px4->subscribe([&](std::shared_ptr<MavLinkConnection>,
                       const mavlinkcom::MavLinkMessage& message) {
      got.decode(message);
      got_length = message.len;
      heard.post();
    });
    const auto us = MavLinkConnection::connectRemoteUdp("us", "127.0.0.1",
                                                        "127.0.0.1", 14599);
    sent.protocol_version = version;
    sent.max_distance = 4000;
    sent.quaternion[1] = 0.25f;

    EXPECT_NO_THROW(us->sendMessage(sent)) << "MAVLink " << version;

    EXPECT_TRUE(heard.timed_wait(5000)) << "MAVLink " << version;
    EXPECT_EQ(got.max_distance, 4000) << "MAVLink " << version;
    EXPECT_EQ(got.quaternion[1], version == 2 ? 0.25f : 0.0f);

    // The same for programs that make their messages ready by themselves
    mavlinkcom::MavLinkMessage message;
    sent.encode(message);
    EXPECT_NO_THROW(message.update_checksum()) << "MAVLink " << version;
    EXPECT_EQ(message.len, got_length) << "MAVLink " << version;
    us->close();
    px4->close();
  }
}

TEST(MavLinkConnection, CanBeClosedWhileOthersSend) {
  const auto listener =
      MavLinkConnection::connectLocalUdp("listener", "127.0.0.1", 14593);
  for (int i = 0; i < 200; ++i) {
    const auto sender = MavLinkConnection::connectRemoteUdp(
        "sender", "127.0.0.1", "127.0.0.1", 14593);
    std::atomic<int> sent{0};
    std::atomic<bool> is_over{false};
    auto sending = std::async(std::launch::async, [&] {
      while (!is_over) {
        sender->sendMessage(mavlinkcom::MavLinkHeartbeat());
        ++sent;
      }
    });
    while (sent < 5) std::this_thread::yield();
    sender->close();
    is_over = true;
    EXPECT_NO_THROW(sending.get());
  }
  listener->close();
}

// Connects to the simulator as PX4 does: over TCP for the sensors and over UDP
// for everything else
class FakePx4 {
 public:
  static constexpr const char* kSettings = R"({"use-serial": false,
      "use-tcp": true, "tcp-port": 14598, "control-port-local": 14597})";

  FakePx4() {
    control_ = MavLinkConnection::connectRemoteUdp("px4", "127.0.0.1",
                                                   "127.0.0.1", 14597);
    control_->subscribe([this](std::shared_ptr<MavLinkConnection>,
                               const mavlinkcom::MavLinkMessage& message) {
      using mavlinkcom::MavLinkSetPositionTargetLocalNed;
      if (message.msgid != MavLinkSetPositionTargetLocalNed::kMessageId) return;
      MavLinkSetPositionTargetLocalNed target;
      target.decode(message);
      // Other messages only keep the drone where it is.
      if (target.vx == 0.0f && target.vy == 0.0f) return;
      asked = target;
      got_command_.post();
    });
    // The simulator may not listen yet.
    for (int i = 0; i < 100 && !sensors_; ++i) {
      try {
        sensors_ = MavLinkConnection::connectTcp("px4", "127.0.0.1",
                                                 "127.0.0.1", 14598);
      } catch (const std::exception&) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    }
    if (!sensors_) throw std::runtime_error("The simulator does not listen.");
    sensors_->subscribe([this](std::shared_ptr<MavLinkConnection>,
                               const mavlinkcom::MavLinkMessage& message) {
      if (message.msgid == mavlinkcom::MavLinkDistanceSensor::kMessageId) {
        std::lock_guard<std::mutex> lock(distances_lock_);
        distances_.emplace_back().decode(message);
      }
      if (message.msgid == mavlinkcom::MavLinkHilOpticalFlow::kMessageId) {
        std::lock_guard<std::mutex> lock(distances_lock_);
        flows_.emplace_back().decode(message);
      }
      if (message.msgid == mavlinkcom::MavLinkHilGps::kMessageId) {
        std::lock_guard<std::mutex> lock(distances_lock_);
        fix_.decode(message);
        ++fixes;
      }
      if (message.msgid != mavlinkcom::MavLinkHilSensor::kMessageId) return;
      reading.decode(message);
      got_reading_.post();
    });
  }
  ~FakePx4() { Stop(); }

  void Stop() {
    sensors_->close();
    control_->close();
  }

  void SendHeartbeat() {
    mavlinkcom::MavLinkMessage heartbeat;
    mavlinkcom::MavLinkHeartbeat().encode(heartbeat);
    heartbeat.protocol_version = 2;
    sensors_->sendMessage(heartbeat);
    control_->sendMessage(heartbeat);
  }

  bool WaitForReading(int milliseconds) {
    return got_reading_.timed_wait(milliseconds);
  }

  bool WaitForCommand(int milliseconds) {
    return got_command_.timed_wait(milliseconds);
  }

  // What the distance sensors have told since the last call
  std::vector<mavlinkcom::MavLinkDistanceSensor> TakeDistances() {
    std::lock_guard<std::mutex> lock(distances_lock_);
    return std::exchange(distances_, {});
  }

  // The same for the optical flow
  std::vector<mavlinkcom::MavLinkHilOpticalFlow> TakeFlows() {
    std::lock_guard<std::mutex> lock(distances_lock_);
    return std::exchange(flows_, {});
  }

  // The last one from the GPS
  mavlinkcom::MavLinkHilGps GetFix() {
    std::lock_guard<std::mutex> lock(distances_lock_);
    return fix_;
  }

  mavlinkcom::MavLinkHilSensor reading;
  mavlinkcom::MavLinkSetPositionTargetLocalNed asked;
  std::atomic<int> fixes = 0;  // from the GPS

 private:
  std::shared_ptr<MavLinkConnection> sensors_;
  std::shared_ptr<MavLinkConnection> control_;
  Semaphore got_reading_;
  Semaphore got_command_;
  std::mutex distances_lock_;  // for these two
  std::vector<mavlinkcom::MavLinkDistanceSensor> distances_;
  std::vector<mavlinkcom::MavLinkHilOpticalFlow> flows_;
  mavlinkcom::MavLinkHilGps fix_;
};

// PX4 stores the readings of the motion sensor as 16-bit numbers, which end at
// 16 g and at 2000 deg/s (SimulatorMavlink.cpp). The reading of a hard crash
// would arrive there with the opposite sign.
TEST(MavLinkApi, SendsNoMoreThanPx4CanStore) {
  auto clock = std::make_shared<ManualClock>();
  projectairsim::SimClock::Get(clock);
  auto robot = projectairsim::Scene::MakePathTestRobot(
      "{}", "quadrotor-x", 0.055f, 1, 0, 0,
      R"([{"id": "IMU", "type": "imu", "enabled": true,
           "parent-link": "body"}])",
      FakePx4::kSettings);
  RobotFrames frames(robot);
  projectairsim::Kinematics crash;
  crash.accels.linear = projectairsim::Vector3(0, 0, -400);
  crash.twist.angular = projectairsim::Vector3(50, 0, -50);
  constexpr TimeNano kStep = 3000000;
  robot.BeginUpdate();
  robot.UpdateKinematics(crash);
  robot.UpdateEnvironment(kStep);
  robot.UpdateSensors(clock->now, kStep);

  projectairsim::MavLinkApi api(robot, &frames);
  api.BeginUpdate();
  FakePx4 px4;
  bool arrived = false;
  for (int i = 0; i < 100 && !arrived; ++i) {
    px4.SendHeartbeat();
    clock->now += kStep;
    api.Update();
    arrived = px4.WaitForReading(50);
  }
  api.EndUpdate();
  robot.EndUpdate();
  ASSERT_TRUE(arrived);

  // In PX4's units. From 99.9 % of its range on, it knows that a reading is at
  // the limit and trusts it less.
  const float up = -px4.reading.zacc / (9.80665f / 2048);
  EXPECT_LT(up, 32768.0f);
  EXPECT_GE(up, 32736.0f);
  const float turning =
      projectairsim::TransformUtils::ToDegrees(px4.reading.xgyro) /
      (2000.0f / 32768);
  EXPECT_LT(turning, 32768.0f);
  EXPECT_GE(turning, 32736.0f);
}

TEST(MavLinkApi, TellsPx4NothingOfSensorsThatHaveStopped) {
  auto clock = std::make_shared<ManualClock>();
  projectairsim::SimClock::Get(clock);
  // The bits of a HIL_SENSOR message that each of them sets
  const std::vector<std::pair<std::string, uint32_t>> fields = {
      {"imu", 0b0000000111111},
      {"magnetometer", 0b0000111000000},
      {"barometer", 0b0101000000000},
      {"airspeed", 0b0010000000000},
      {"gps", 0}};
  auto sensors = nlohmann::json::array();
  uint32_t all = 0b1000000000000;  // The temperature is always there
  for (const auto& [type, bits] : fields) {
    sensors.push_back({{"id", type},
                       {"type", type},
                       {"enabled", true},
                       {"parent-link", "body"}});
    all |= bits;
  }
  auto robot = projectairsim::Scene::MakePathTestRobot(
      "{}", "quadrotor-x", 0.055f, 1, 0, 0, sensors.dump().c_str(),
      FakePx4::kSettings);
  RobotFrames frames(robot);
  robot.BeginUpdate();
  projectairsim::MavLinkApi api(robot, &frames);
  api.BeginUpdate();
  FakePx4 px4;
  const auto step = [&] {
    px4.SendHeartbeat();
    clock->now += 3000000;
    robot.UpdateSensors(clock->now, 3000000);
    api.Update();
    return px4.WaitForReading(50);
  };
  // What PX4 gets after some more time: the bits, and how many GPS fixes
  const auto listen = [&] {
    for (int i = 0; i < 5; ++i) step();
    px4.fixes = 0;
    for (int i = 0; i < 100; ++i) step();
    return std::make_pair(px4.reading.fields_updated, px4.fixes.load());
  };
  bool arrived = false;
  for (int i = 0; i < 100 && !arrived; ++i) arrived = step();
  ASSERT_TRUE(arrived);
  auto told = listen();
  EXPECT_EQ(told.first, all);
  EXPECT_GT(told.second, 0);

  for (size_t i = 0; i < fields.size(); ++i) {
    const auto& [type, bits] = fields[i];
    auto& sensor = robot.GetSensors()[i].get();
    sensor.SetFault("stop");
    told = listen();
    EXPECT_EQ(told.first, all & ~bits) << type;
    EXPECT_EQ(told.second > 0, type != "gps") << type;
    sensor.SetFault("none");
  }
  told = listen();
  EXPECT_EQ(told.first, all);
  EXPECT_GT(told.second, 0);

  px4.Stop();
  api.EndUpdate();
  robot.EndUpdate();
  projectairsim::SimClock::Get(
      std::make_shared<projectairsim::RealTimeClock>());
}

// PX4 gets them from the other program itself
TEST(MavLinkApi, TakesNoPositionsFromOtherPrograms) {
  const auto robot = projectairsim::Scene::MakePathTestRobot(
      "{}", "quadrotor-x", 0.055f, 1, 0, 0, "[]", FakePx4::kSettings);
  RobotFrames frames(robot);
  projectairsim::MavLinkApi api(robot, &frames);
  EXPECT_THROW(api.SendExternalPosition({0, 0}, {}, -1, 0.1, 0.1),
               projectairsim::Error);
}

TEST(MavLinkApi, TellsPx4HowFarAwayThingsAre) {
  using mavlinkcom::MAV_SENSOR_ORIENTATION;
  auto clock = std::make_shared<ManualClock>();
  projectairsim::SimClock::Get(clock);
  auto sensors = nlohmann::json::parse(R"([
      {"id": "IMU", "type": "imu", "enabled": true, "parent-link": "body"},
      {"id": "Down", "type": "distance-sensor", "enabled": true,
       "parent-link": "body", "min-distance": 0.25, "max-distance": 40,
       "beam-angle-deg": 2, "origin": {"xyz": "0 0 0", "rpy-deg": "0 -75 0"}},
      {"id": "Right", "type": "distance-sensor", "enabled": true,
       "parent-link": "body", "min-distance": 0.5, "max-distance": 12,
       "origin": {"xyz": "0 0 0", "rpy-deg": "0 0 90"}},
      {"id": "Slanted", "type": "distance-sensor", "enabled": true,
       "parent-link": "body", "min-distance": 0.5, "max-distance": 1000,
       "origin": {"xyz": "0 0 0", "rpy-deg": "10 -20 5"}}])");
  const std::map<std::string, MAV_SENSOR_ORIENTATION> directions = {
      {"0 0 0", MAV_SENSOR_ORIENTATION::MAV_SENSOR_ROTATION_NONE},
      {"0 0 180", MAV_SENSOR_ORIENTATION::MAV_SENSOR_ROTATION_PITCH_180},
      {"0 0 -90", MAV_SENSOR_ORIENTATION::MAV_SENSOR_ROTATION_YAW_270},
      {"0 80 0", MAV_SENSOR_ORIENTATION::MAV_SENSOR_ROTATION_PITCH_90}};
  for (const auto& direction : directions) {
    auto sensor = sensors.at(1);
    sensor["id"] = "Sensor" + std::to_string(sensors.size());
    sensor["origin"]["rpy-deg"] = direction.first;
    sensors.push_back(sensor);
  }
  auto robot = projectairsim::Scene::MakePathTestRobot(
      "{}", "quadrotor-x", 0.055f, 1, 0, 0, sensors.dump().c_str(),
      FakePx4::kSettings);
  RobotFrames frames(robot);
  robot.BeginUpdate();
  projectairsim::MavLinkApi api(robot, &frames);
  api.BeginUpdate();
  FakePx4 px4;
  const auto step = [&] {
    px4.SendHeartbeat();
    clock->now += 3000000;
    api.Update();
    return px4.WaitForReading(50);
  };
  bool arrived = false;
  for (int i = 0; i < 100 && !arrived; ++i) arrived = step();
  ASSERT_TRUE(arrived);
  for (int i = 0; i < 5; ++i) step();
  // Nothing has been measured yet.
  EXPECT_TRUE(px4.TakeDistances().empty());

  // The drone itself flies on its side. That is not what PX4 asks for.
  const projectairsim::Pose pose({1, 2, 3}, {0.7071f, 0.7071f, 0, 0});
  const auto measure = [&](int number, float distance) {
    auto& sensor = robot.GetSensors()[number].get();
    ASSERT_EQ(sensor.GetType(), projectairsim::SensorType::kDistanceSensor);
    static_cast<projectairsim::DistanceSensor&>(sensor)
        .PublishDistanceSensorMsg(
            projectairsim::DistanceSensorMessage(clock->now, distance, pose));
  };
  measure(1, 12.345f);
  measure(2, INFINITY);
  measure(3, 0.0f);
  for (int i = 4; i < 8; ++i) measure(i, 5.0f);
  std::vector<mavlinkcom::MavLinkDistanceSensor> told;
  for (int i = 0; i < 20; ++i) {
    step();
    for (const auto& distance : px4.TakeDistances()) told.push_back(distance);
  }
  // Each measurement only once
  ASSERT_EQ(told.size(), 7u);
  // In cm
  EXPECT_EQ(told[0].min_distance, 25);
  EXPECT_EQ(told[0].max_distance, 4000);
  EXPECT_NEAR(told[0].current_distance, 1234.5, 0.6);
  EXPECT_EQ(
      told[0].orientation,
      static_cast<int>(MAV_SENSOR_ORIENTATION::MAV_SENSOR_ROTATION_PITCH_270));
  EXPECT_NEAR(told[0].horizontal_fov, 0.0349, 1e-4);
  EXPECT_NEAR(told[0].vertical_fov, 0.0349, 1e-4);
  // Nothing within its range
  EXPECT_EQ(told[1].max_distance, 1200);
  EXPECT_EQ(told[1].current_distance, 1201);
  EXPECT_EQ(
      told[1].orientation,
      static_cast<int>(MAV_SENSOR_ORIENTATION::MAV_SENSOR_ROTATION_YAW_90));
  // Something too close, and a range that PX4 cannot store
  EXPECT_EQ(told[2].current_distance, 0);
  EXPECT_EQ(told[2].max_distance, 65500);
  EXPECT_EQ(
      told[2].orientation,
      static_cast<int>(MAV_SENSOR_ORIENTATION::MAV_SENSOR_ROTATION_CUSTOM));
  EXPECT_NEAR(told[2].quaternion[0], 0.9795, 1e-4);
  EXPECT_NEAR(told[2].quaternion[1], 0.0933, 1e-4);
  EXPECT_NEAR(told[2].quaternion[2], -0.1691, 1e-4);
  EXPECT_NEAR(told[2].quaternion[3], 0.0579, 1e-4);
  int number = 3;
  for (const auto& direction : directions) {
    EXPECT_EQ(told[number++].orientation, static_cast<int>(direction.second))
        << direction.first;
  }
  std::set<int> ids;
  for (const auto& distance : told) ids.insert(distance.id);
  EXPECT_EQ(ids.size(), 7u);

  measure(1, 11.0f);
  for (int i = 0; i < 20 && told.size() == 7; ++i) {
    step();
    for (const auto& distance : px4.TakeDistances()) told.push_back(distance);
  }
  ASSERT_EQ(told.size(), 8u);
  EXPECT_EQ(told[7].current_distance, 1100);
  EXPECT_EQ(told[7].id, told[0].id);

  api.EndUpdate();
  robot.EndUpdate();
}

TEST(MavLinkApi, TellsPx4HowWellTheGpsHears) {
  for (const bool needs_open_sky : {false, true}) {
    auto clock = std::make_shared<ManualClock>();
    projectairsim::SimClock::Get(clock);
    auto sensors = nlohmann::json::parse(R"([
        {"id": "IMU", "type": "imu", "enabled": true, "parent-link": "body"},
        {"id": "GPS", "type": "gps", "enabled": true, "parent-link": "body",
         "eph-initial": 1000, "eph-final": 0.7,
         "epv-initial": 2000, "epv-final": 1.1}])");
    sensors[1]["needs-open-sky"] = needs_open_sky;
    auto robot = projectairsim::Scene::MakePathTestRobot(
        "{}", "quadrotor-x", 0.055f, 1, 1, 0, sensors.dump().c_str(),
        FakePx4::kSettings);
    projectairsim::Surroundings surroundings;
    surroundings.GetThings().Add("Roof");
    const auto roof = std::make_shared<FlatGround>();
    roof->depth = -10;
    roof->is_there = false;
    surroundings.Add(roof);
    robot.LetSensorsLookAt(&surroundings);
    RobotFrames frames(robot);
    robot.BeginUpdate();
    projectairsim::MavLinkApi api(robot, &frames);
    api.BeginUpdate();
    FakePx4 px4;
    constexpr TimeNano kStep = 4000000;
    const auto step = [&] {
      px4.SendHeartbeat();
      clock->now += kStep;
      robot.UpdateSensors(clock->now, kStep);
      api.Update();
      return px4.WaitForReading(50);
    };
    bool arrived = false;
    for (int i = 0; i < 100 && !arrived; ++i) arrived = step();
    ASSERT_TRUE(arrived);
    // It takes some seconds until it is as exact as it gets. More than 655.35
    // does not fit into the message.
    for (int i = 0; i < 5; ++i) step();
    EXPECT_EQ(px4.GetFix().eph, 65535);
    EXPECT_EQ(px4.GetFix().epv, 65535);
    EXPECT_EQ(px4.GetFix().fix_type, 0);
    for (int i = 0; i < 2500; ++i) step();
    EXPECT_NEAR(px4.GetFix().eph, 70, 2);
    EXPECT_NEAR(px4.GetFix().epv, 110, 3);
    EXPECT_EQ(px4.GetFix().fix_type, 3);
    if (needs_open_sky)
      EXPECT_GT(px4.GetFix().satellites_visible, 20);
    else
      EXPECT_EQ(px4.GetFix().satellites_visible, 15);

    roof->is_there = true;
    for (int i = 0; i < 50; ++i) step();
    EXPECT_EQ(px4.GetFix().satellites_visible, needs_open_sky ? 0 : 15);
    EXPECT_EQ(px4.GetFix().fix_type, needs_open_sky ? 0 : 3);
    api.EndUpdate();
    robot.EndUpdate();
  }
}

// PX4 takes the top of the picture for what is ahead of the drone, but the
// sensor can be mounted in any other way.
TEST(MavLinkApi, TellsPx4HowTheGroundGoesBy) {
  for (const std::string mounting : {"0 -90 0", "0 -90 90", "0 -90 -160"}) {
    auto clock = std::make_shared<ManualClock>();
    projectairsim::SimClock::Get(clock);
    auto sensors = nlohmann::json::parse(R"([
        {"id": "IMU", "type": "imu", "enabled": true, "parent-link": "body"},
        {"id": "Ahead", "type": "optical-flow", "enabled": true,
         "parent-link": "body"},
        {"id": "Down", "type": "optical-flow", "enabled": true,
         "parent-link": "body", "report-frequency": 50}])");
    sensors[2]["origin"] = {{"xyz", "0 0 0"}, {"rpy-deg", mounting}};
    // PX4 would take the flows of a second one for those of the first one
    sensors.push_back(sensors[2]);
    sensors[3]["id"] = "Spare";
    sensors[3]["scale-factor"] = 2.0;
    auto robot = projectairsim::Scene::MakePathTestRobot(
        "{}", "quadrotor-x", 0.055f, 1, 2, 0, sensors.dump().c_str(),
        FakePx4::kSettings);
    projectairsim::Surroundings surroundings;
    surroundings.GetThings().Add("Ground");
    const auto ground = std::make_shared<FlatGround>();
    surroundings.Add(ground);
    robot.LetSensorsLookAt(&surroundings);
    RobotFrames frames(robot);
    robot.BeginUpdate();
    projectairsim::MavLinkApi api(robot, &frames);
    api.BeginUpdate();
    FakePx4 px4;
    constexpr TimeNano kStep = 4000000;
    uint64_t version = 0;
    const auto step = [&] {
      px4.SendHeartbeat();
      clock->now += kStep;
      // It flies ahead and to the right, and rolls to the right
      const float time = (clock->now - 500000000) * 1e-9f;
      auto state = robot.GetKinematicsForStep(&version);
      state.pose.position = {0.4f * time, 0.2f * time, -2.0f};
      state.pose.orientation = projectairsim::Quaternion(
          Eigen::AngleAxisf(0.05f * time, projectairsim::Vector3::UnitX()));
      robot.UpdateKinematicsAfterStep(state, 0, &version);
      robot.UpdateSensors(clock->now, kStep);
      api.Update();
      return px4.WaitForReading(50);
    };
    bool arrived = false;
    for (int i = 0; i < 100 && !arrived; ++i) arrived = step();
    ASSERT_TRUE(arrived);
    // In its first step, it jumped to the start of this flight
    for (int i = 0; i < 10; ++i) step();
    px4.TakeFlows();
    std::vector<mavlinkcom::MavLinkHilOpticalFlow> told;
    for (int i = 0; i < 20; ++i) {
      step();
      for (const auto& flow : px4.TakeFlows()) told.push_back(flow);
    }

    // One in 5 steps
    ASSERT_GE(told.size(), 3u) << mounting;
    ASSERT_LE(told.size(), 4u) << mounting;
    for (const auto& flow : told) {
      EXPECT_EQ(flow.integration_time_us, 20000);
      EXPECT_NEAR(flow.integrated_x, 0.02 * (0.05 - 0.2 / 2), 2e-5) << mounting;
      EXPECT_NEAR(flow.integrated_y, 0.02 * (0.4 / 2), 2e-5) << mounting;
      EXPECT_EQ(flow.quality, 255);
      // It cannot tell how far away the ground is or how the drone turns. PX4
      // has other sensors for that.
      EXPECT_LT(flow.distance, 0);
      EXPECT_TRUE(std::isnan(flow.integrated_xgyro));
      EXPECT_TRUE(std::isnan(flow.integrated_ygyro));
      EXPECT_TRUE(std::isnan(flow.integrated_zgyro));
    }
    EXPECT_EQ(told[1].time_usec - told[0].time_usec, 20000u);

    ground->is_there = false;
    for (int i = 0; i < 20; ++i) step();
    told = px4.TakeFlows();
    ASSERT_FALSE(told.empty());
    EXPECT_EQ(told.back().quality, 0);
    EXPECT_EQ(told.back().integrated_x, 0);

    robot.GetSensors()[2].get().SetFault("stop");
    for (int i = 0; i < 3; ++i) step();
    px4.TakeFlows();
    for (int i = 0; i < 20; ++i) step();
    EXPECT_TRUE(px4.TakeFlows().empty());

    px4.Stop();
    api.EndUpdate();
    robot.EndUpdate();
  }
}

// Whoever works on PX4 starts it again and again while the scene stays loaded.
void ExpectReadingsAfterEveryStart(const char* settings) {
  auto clock = std::make_shared<ManualClock>();
  projectairsim::SimClock::Get(clock);
  auto robot = projectairsim::Scene::MakePathTestRobot(
      "{}", "quadrotor-x", 0.055f, 1, 0, 0,
      R"([{"id": "IMU", "type": "imu", "enabled": true,
           "parent-link": "body"}])",
      settings);
  RobotFrames frames(robot);
  robot.BeginUpdate();
  projectairsim::MavLinkApi api(robot, &frames);
  api.BeginUpdate();
  const auto step = [&] {
    clock->now += 3000000;
    api.Update();
  };
  for (const char* start : {"first start", "second start"}) {
    FakePx4 px4;
    bool arrived = false;
    for (int i = 0; i < 100 && !arrived; ++i) {
      px4.SendHeartbeat();
      step();
      arrived = px4.WaitForReading(50);
    }
    EXPECT_TRUE(arrived) << start;
    px4.Stop();
    // Sending the next readings fails, then the simulator listens again.
    for (int i = 0; i < 100; ++i) {
      step();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  api.EndUpdate();
  robot.EndUpdate();
}

TEST(MavLinkApi, ServesAPx4ThatWasStartedAgain) {
  ExpectReadingsAfterEveryStart(FakePx4::kSettings);
}

// The simulator is still busy with its connection for the gimbal then, because
// somebody else has that port.
TEST(MavLinkApi, ServesTheNextPx4AfterOneThatEndedSoon) {
  const auto other =
      MavLinkConnection::connectLocalUdp("other", "127.0.0.1", 14595);
  ExpectReadingsAfterEveryStart(R"({"use-serial": false, "use-tcp": true,
      "tcp-port": 14598, "control-port-local": 14597, "gimbal-port": 14595,
      "parameters": {"MNT_MODE_IN": 4}})");
  other->close();
}

constexpr const char* kImu = R"([{"id": "IMU", "type": "imu", "enabled": true,
                                  "parent-link": "body"}])";

// The flight controller may not be plugged in, whether its port has a name or
// has to be found
TEST(MavLinkApi, EndsAlthoughItNeverFindsItsSerialPort) {
  projectairsim::SimClock::Get(std::make_shared<ManualClock>());
  for (const char* port : {"/dev/not-there", "*"}) {
    SCOPED_TRACE(port);
    const auto settings =
        std::string(R"({"use-serial": true, "serial-port": ")") + port + "\"}";
    auto robot = projectairsim::Scene::MakePathTestRobot(
        "{}", "quadrotor-x", 0.055f, 1, 0, 0, kImu, settings.c_str());
    RobotFrames frames(robot);
    robot.BeginUpdate();
    projectairsim::MavLinkApi api(robot, &frames);
    api.BeginUpdate();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const auto start = std::chrono::steady_clock::now();
    api.EndUpdate();
    EXPECT_LT(std::chrono::steady_clock::now() - start,
              std::chrono::milliseconds(500));
    robot.EndUpdate();
  }
}

TEST(MavLinkApi, NeedsABaudRateForASerialPort) {
  const auto load = [](const char* settings) {
    auto robot = projectairsim::Scene::MakePathTestRobot(
        "{}", "quadrotor-x", 0.055f, 1, 0, 0, kImu, settings);
    RobotFrames frames(robot);
    projectairsim::MavLinkApi api(robot, &frames);
  };
  EXPECT_THROW(load(R"({"use-serial": true, "serial-baud-rate": 0})"),
               projectairsim::Error);
  EXPECT_NO_THROW(load(R"({"use-serial": false, "serial-baud-rate": 0})"));
}

// A heading of 0 means north and 90 degrees means east.
TEST(MavLinkApi, FliesInTheDirectionOfTheHeading) {
  struct Api : projectairsim::MavLinkApi {
    using MavLinkApi::CommandHeading;
    using MavLinkApi::MavLinkApi;
  };
  auto clock = std::make_shared<ManualClock>();
  projectairsim::SimClock::Get(clock);
  auto robot = projectairsim::Scene::MakePathTestRobot(
      "{}", "quadrotor-x", 0.055f, 1, 0, 0,
      R"([{"id": "IMU", "type": "imu", "enabled": true,
           "parent-link": "body"}])",
      FakePx4::kSettings);
  RobotFrames frames(robot);
  robot.BeginUpdate();
  Api api(robot, &frames);
  api.BeginUpdate();
  FakePx4 px4;
  bool arrived = false;
  for (int i = 0; i < 100 && !arrived; ++i) {
    px4.SendHeartbeat();
    clock->now += 3000000;
    api.Update();
    arrived = px4.WaitForReading(50);
  }
  ASSERT_TRUE(arrived);
  api.RequestControl(0);

  for (float degrees : {0.0f, 90.0f, 135.0f, -90.0f}) {
    SCOPED_TRACE(degrees);
    const float heading = projectairsim::TransformUtils::ToRadians(degrees);
    api.CommandHeading(heading, 10.0f, 0.0f);
    ASSERT_TRUE(px4.WaitForCommand(5000));
    EXPECT_NEAR(px4.asked.vx, 10.0f * std::cos(heading), 1e-4f) << "north";
    EXPECT_NEAR(px4.asked.vy, 10.0f * std::sin(heading), 1e-4f) << "east";
    EXPECT_NEAR(px4.asked.yaw, heading, 1e-4f);
  }
  api.EndUpdate();
  robot.EndUpdate();
}
