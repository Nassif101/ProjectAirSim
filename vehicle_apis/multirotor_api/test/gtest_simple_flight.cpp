// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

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

// The API and the simulation run on different threads, and both write messages
TEST(SimpleFlightCommLink, KeepsAllMessagesOfTwoThreads) {
  projectairsim::AirSimSimpleFlightCommLink comm_link;
  constexpr size_t kMessages = 100000;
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
