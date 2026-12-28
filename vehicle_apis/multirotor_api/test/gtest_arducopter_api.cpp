// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

// What ArduPilot gets from the simulator

#include <array>
#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "UdpSocket.hpp"
#include "arducopter_api.hpp"
#include "flown_drone.hpp"
#include "gtest/gtest.h"
#include "json.hpp"

namespace projectairsim = microsoft::projectairsim;

namespace {

// Answers everything that the simulator sends with signals for the motors
class FakeArduPilot {
 public:
  FakeArduPilot() {
    socket_.bind("127.0.0.1", 14593);
    thread_ = std::thread([this] {
      std::array<char, 4096> buffer;
      const std::array<uint16_t, 11> signals = {1500, 1500, 1500, 1500};
      while (!is_ending_) {
        const int size = socket_.recv(buffer.data(), buffer.size(), 50);
        if (size <= 0) continue;
        {
          std::lock_guard<std::mutex> lock(lock_);
          text_.assign(buffer.data(), size);
        }
        socket_.sendto(signals.data(), sizeof(signals), "127.0.0.1", 14594);
      }
    });
  }
  ~FakeArduPilot() {
    is_ending_ = true;
    thread_.join();
    socket_.close();
  }

  // The latest message
  std::string GetText() {
    std::lock_guard<std::mutex> lock(lock_);
    return text_;
  }

 private:
  mavlinkcom::UdpSocket socket_;
  std::atomic<bool> is_ending_{false};
  std::mutex lock_;
  std::string text_;
  std::thread thread_;
};

// A drone with an altimeter, flown by that ArduPilot
class ArduCopterApiTest : public ::testing::Test {
 protected:
  void Start(const std::string& more_settings) {
    robot_.emplace(projectairsim::Scene::MakePathTestRobot(
        "{}", "quadrotor-x", 0.055f, 1, 0, 0,
        R"([{"id": "IMU", "type": "imu", "enabled": true,
             "parent-link": "body"},
            {"id": "Down", "type": "distance-sensor", "enabled": true,
             "parent-link": "body"}])",
        (R"({"ardupilot-ip": "127.0.0.1", "ardupilot-udp-port": 14593,
             "local-host-ip": "127.0.0.1", "local-host-udp-port": 14594)" +
         more_settings + "}")
            .c_str()));
    projectairsim::SimClock::Get(clock_);
    frames_.emplace(*robot_);
    robot_->BeginUpdate();
    api_.emplace(*robot_, &*frames_);
    api_->BeginUpdate();
    nlohmann::json told;
    for (int i = 0; i < 100 && !told.contains("imu"); ++i) {
      told = Step();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(told.contains("imu"));
  }

  void TearDown() override {
    api_->EndUpdate();
    robot_->EndUpdate();
  }

  // Returns what ArduPilot was told
  nlohmann::json Step() {
    clock_->now += 3000000;
    api_->Update();
    return nlohmann::json::parse(ardupilot_.GetText(), nullptr, false);
  }

  void Measure(float distance) {
    static_cast<projectairsim::DistanceSensor&>(robot_->GetSensors()[1].get())
        .PublishDistanceSensorMsg(projectairsim::DistanceSensorMessage(
            clock_->now, distance, projectairsim::Pose()));
  }

  std::shared_ptr<ManualClock> clock_ = std::make_shared<ManualClock>();
  FakeArduPilot ardupilot_;
  std::optional<projectairsim::Robot> robot_;
  std::optional<RobotFrames> frames_;
  std::optional<projectairsim::ArduCopterApi> api_;
};

}  // namespace

TEST_F(ArduCopterApiTest, TellsHowFarAwayThingsAre) {
  Start(R"(, "use-distance-sensor": true)");
  // Nothing has been measured yet. ArduPilot would take an empty list for 0 m.
  EXPECT_FALSE(Step().contains("rng"));

  const auto tell = [this](float distance) {
    Measure(distance);
    return Step()["rng"]["distances"].at(0).get<double>();
  };
  EXPECT_NEAR(tell(12.345f), 12.345, 1e-6);
  EXPECT_EQ(tell(0.0f), 0.0);
  // Its range finders reach up to 650 m.
  EXPECT_GT(tell(INFINITY), 650.0);
}

TEST_F(ArduCopterApiTest, TellsDistancesOnlyIfItShould) {
  Start("");
  Measure(12.345f);
  EXPECT_FALSE(Step().contains("rng"));
}
