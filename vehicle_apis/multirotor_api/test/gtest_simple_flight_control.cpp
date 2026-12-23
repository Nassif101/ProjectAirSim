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
