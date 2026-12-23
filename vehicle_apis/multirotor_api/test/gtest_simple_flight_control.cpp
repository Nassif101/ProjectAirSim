// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "flown_quad.hpp"
#include "gtest/gtest.h"

using Vector3 = FlownQuad::Vector3;

namespace {
constexpr float kDegrees = 3.14159265f / 180.0f;
}

class SimpleFlightHeading : public ::testing::TestWithParam<int> {};

// Which way is north depends on where the drone faces. Facing east, it takes a
// lean to the left.
TEST_P(SimpleFlightHeading, FliesToAPositionAndStaysThere) {
  FlownQuad quad(GetParam() * kDegrees);
  const Vector3 goal(3, 2, -20);
  quad.AskForPosition(goal);
  quad.Fly(20);
  EXPECT_LT((quad.Position() - goal).norm(), 0.1f)
      << "is at " << quad.Position().transpose();
}

INSTANTIATE_TEST_SUITE_P(Degrees, SimpleFlightHeading,
                         ::testing::Values(0, 45, 90, 135, 180, -90));

// ---------------------------------------------------------------------------
// When no more commands arrive, the drone hovers for safety

// The parameter tells how many seconds ago the last command was
class SimpleFlightDisarm : public ::testing::TestWithParam<float> {};

TEST_P(SimpleFlightDisarm, KeepsTheRotorsOff) {
  FlownQuad quad;
  quad.AskForVelocity({5, 0, 0});
  quad.Fly(5);
  quad.FlyAlone(GetParam());
  std::string message;
  EXPECT_TRUE(quad.Api().Disarm(message));
  quad.FlyAlone(1);
  EXPECT_LT(quad.Throttle(), 0.01f);
  // Arming alone does not make it fly either
  EXPECT_TRUE(quad.Api().Arm(message));
  quad.FlyAlone(1);
  EXPECT_LE(quad.Throttle(), simple_flight::Params::MinArmedThrottle());
}

INSTANTIATE_TEST_SUITE_P(Seconds, SimpleFlightDisarm,
                         ::testing::Values(0.0f, 0.03f, 0.2f));

TEST(SimpleFlightHover, GoesOnWhenApiControlIsRequestedAgain) {
  FlownQuad quad;
  quad.AskForPosition(quad.Position());
  quad.Fly(5);
  quad.FlyAlone(1);
  std::string message;
  EXPECT_TRUE(quad.Api().RequestApiControl(message));
  quad.FlyAlone(3);
  EXPECT_NEAR(quad.Position().z(), -20, 0.1f);
}
