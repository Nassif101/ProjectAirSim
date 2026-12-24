// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <chrono>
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

// Connects to the simulator as PX4 does: over TCP for the sensors and over UDP
// for everything else
class FakePx4 {
 public:
  static constexpr const char* kSettings = R"({"use-serial": false,
      "use-tcp": true, "tcp-port": 14598, "control-port-local": 14597})";

  FakePx4() {
    control_ = MavLinkConnection::connectRemoteUdp("px4", "127.0.0.1",
                                                   "127.0.0.1", 14597);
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
  ~FakePx4() {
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

  mavlinkcom::MavLinkHilSensor reading;

 private:
  std::shared_ptr<MavLinkConnection> sensors_;
  std::shared_ptr<MavLinkConnection> control_;
  Semaphore got_reading_;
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
