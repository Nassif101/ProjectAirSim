// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <stdexcept>
#include <thread>

#include "MavLinkConnection.hpp"
#include "MavLinkMessages.hpp"
#include "Semaphore.hpp"
#include "flown_drone.hpp"
#include "gtest/gtest.h"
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

  mavlinkcom::MavLinkHilSensor reading;
  mavlinkcom::MavLinkSetPositionTargetLocalNed asked;

 private:
  std::shared_ptr<MavLinkConnection> sensors_;
  std::shared_ptr<MavLinkConnection> control_;
  Semaphore got_reading_;
  Semaphore got_command_;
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
