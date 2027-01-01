// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "simple_flight/AirSimSimpleFlightBoard.hpp"
#include "simple_flight/AirSimSimpleFlightCommLink.hpp"
#include "simple_flight/AirSimSimpleFlightEstimator.hpp"
#include "simple_flight/AirSimSimpleFlightEstimatorFW.hpp"
#include "simple_flight/firmware/Firmware.hpp"
#include "simple_flight/firmware/Params.hpp"

namespace projectairsim = microsoft::projectairsim;

TEST(SimpleFlight, Constructor) {
  // General description:
  // Verifies constructor for SimpleFlight.
  // Arrange: prepare context for `auto params = std::make_unique<simple_flight::Params>();`.
  auto params = std::make_unique<simple_flight::Params>();
  auto board =
      std::make_unique<projectairsim::AirSimSimpleFlightBoard>(params.get());
  auto comm_link = std::make_unique<projectairsim::AirSimSimpleFlightCommLink>();
  auto state_estimator =
      std::make_unique<projectairsim::AirSimSimpleFlightEstimator>();
  auto state_estimator_fw =
      std::make_unique<projectairsim::AirSimSimpleFlightEstimatorFW>();
  auto firmware = std::make_unique<simple_flight::Firmware>(
      // Act: run `params.get(), board.get(), comm_link.get(), state_estimator.get(),`.
      params.get(), board.get(), comm_link.get(), state_estimator.get(),
      state_estimator_fw.get());
  // Assert: check result from `EXPECT_NE(firmware, nullptr);`.
  EXPECT_NE(firmware, nullptr);
}

// While it touches something, its speeds change in another way than the
// accelerations tell that it would have in free air
TEST(SimpleFlight, KnowsHowItsSpeedsReallyChange) {
  using projectairsim::Vector3;
  projectairsim::Kinematics kinematics;
  kinematics.accels = {Vector3(1, 0, 9.5f), Vector3(0, -3, 0.5f)};
  kinematics.contact_accels = {Vector3(-5, 0, -9.5f), Vector3(0, 3, -0.25f)};
  simple_flight::Params params;
  projectairsim::AirSimSimpleFlightBoard board(&params);
  projectairsim::AirSimSimpleFlightEstimator estimator;
  board.SetGroundTruthKinematics(&kinematics);
  estimator.SetGroundTruthKinematics(&kinematics);

  float felt[3];
  board.ReadAccel(felt);
  const auto state = estimator.GetKinematicsEstimated();

  EXPECT_EQ(Vector3(felt[0], felt[1], felt[2]), Vector3(-4, 0, 0));
  const auto& speed = state.linear_acceleration;
  EXPECT_EQ(Vector3(speed[0], speed[1], speed[2]), Vector3(-4, 0, 0));
  const auto& spin = state.angular_acceleration;
  EXPECT_EQ(Vector3(spin[0], spin[1], spin[2]), Vector3(0, 0, 0.25f));
}

// Commands arrive on another thread than the simulation steps. A step must not
// see the goal of one command together with the mode of another.
TEST(SimpleFlight, GoalAndModeChangeTogether) {
  using simple_flight::GoalModeType;
  simple_flight::Params params;
  projectairsim::Kinematics kinematics{};
  projectairsim::AirSimSimpleFlightBoard board(&params);
  projectairsim::AirSimSimpleFlightCommLink comm_link;
  projectairsim::AirSimSimpleFlightEstimator estimator;
  projectairsim::AirSimSimpleFlightEstimatorFW estimator_fw;
  board.SetGroundTruthKinematics(&kinematics);
  estimator.SetGroundTruthKinematics(&kinematics);
  simple_flight::Firmware firmware(&params, &board, &comm_link, &estimator,
                                   &estimator_fw);
  firmware.Reset();
  auto& api = firmware.OffboardApi();
  std::string message;
  ASSERT_TRUE(api.RequestApiControl(message));

  // Turn at 1 rad/s or to an angle of 2 rad
  const auto command = [&api](bool is_rate) {
    const simple_flight::Axis4r goal(0, 0, is_rate ? 1.0f : 2.0f, 0);
    simple_flight::GoalMode mode = simple_flight::GoalMode::GetAllRateMode();
    if (!is_rate) mode[2] = GoalModeType::kAngleLevel;
    std::string message;
    api.SetGoalAndMode(&goal, &mode, message);
  };
  command(true);
  std::atomic<bool> is_done{false};
  std::thread commands([&] {
    for (bool is_rate = false; !is_done; is_rate = !is_rate) command(is_rate);
  });
  int mixed = 0;
  for (int step = 0; step < 100000; ++step) {
    firmware.Update();
    const bool is_rate = api.GetGoalMode()[2] == GoalModeType::kAngleRate;
    if (api.GetGoalValue()[2] != (is_rate ? 1.0f : 2.0f)) ++mixed;
  }
  is_done = true;
  commands.join();
  EXPECT_EQ(mixed, 0);
}

// The API and the simulation run on different threads, and both write messages
TEST(SimpleFlightCommLink, KeepsAllMessagesOfTwoThreads) {
  projectairsim::AirSimSimpleFlightCommLink comm_link;
  static constexpr size_t kMessages = 100000;
  const auto write = [&comm_link] {
    for (size_t i = 0; i < kMessages; ++i) comm_link.Log("Vehicle is armed");
  };
  std::thread other(write);
  write();
  other.join();

  std::vector<std::string> messages;
  comm_link.GetStatusMessages(messages);
  EXPECT_EQ(messages.size(), 2 * kMessages);
}
