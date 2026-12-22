// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for wind by height and turbulence

#include "core_sim/wind.hpp"

#include <cmath>
#include <vector>

#include "core_sim/environment.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;
using projectairsim::Vector3;

namespace {

constexpr float kLight = 15 * 0.514444f;  // 15 knots at 20 ft

// Strength and length of the gusts at 50 m, from the formulas in MIL-F-8785C
// (in feet: k = 0.177 + 0.000823 h).
constexpr float kHeight = 50.0f;
const float kShape = 0.177f + 0.000823f * kHeight / 0.3048f;
const float kSigmaDown = 0.1f * kLight;
const float kSigmaLevel = kSigmaDown / std::pow(kShape, 0.4f);
const float kLengthLevel = kHeight / std::pow(kShape, 1.2f);

std::vector<Vector3> Record(float strength, float height, const Vector3& air,
                            int n, float dt, const std::string& name = "drone",
                            uint32_t seed = 1) {
  projectairsim::Turbulence turbulence;
  turbulence.Start(seed, name);
  std::vector<Vector3> gusts;
  gusts.reserve(n);
  for (int i = 0; i < n; ++i)
    gusts.push_back(turbulence.Update(strength, height, air, dt));
  return gusts;
}

// How alike a gust component is to itself `lag` samples later (1 = the same).
float Similarity(const std::vector<Vector3>& gusts, int axis, int lag) {
  double same = 0, later = 0;
  const int n = static_cast<int>(gusts.size()) - lag;
  for (int i = 0; i < n; ++i) {
    same += gusts[i][axis] * gusts[i][axis];
    later += gusts[i][axis] * gusts[i + lag][axis];
  }
  return static_cast<float>(later / same);
}

float Strength(const std::vector<Vector3>& gusts, int axis) {
  double sum = 0;
  for (const auto& gust : gusts) sum += gust[axis] * gust[axis];
  return static_cast<float>(std::sqrt(sum / gusts.size()));
}

}  // namespace

// -----------------------------------------------------------------------------
// Wind by height

TEST(WindSettings, SameWindAtEveryHeightByDefault) {
  projectairsim::WindSettings settings;
  for (float height : {-5.0f, 0.0f, 1.0f, 10.0f, 120.0f, 5000.0f})
    EXPECT_EQ(settings.GetHeightFactor(height), 1.0f) << height;
}

TEST(WindSettings, WindGrowsWithHeight) {
  projectairsim::WindSettings settings;
  settings.height_exponent = 0.14f;
  settings.reference_height = 10.0f;
  EXPECT_FLOAT_EQ(settings.GetHeightFactor(10.0f), 1.0f);
  EXPECT_NEAR(settings.GetHeightFactor(100.0f), 1.3804f, 1e-3f);
  EXPECT_NEAR(settings.GetHeightFactor(1.0f), 0.7244f, 1e-3f);
  EXPECT_EQ(settings.GetHeightFactor(0.0f), 0.0f);
  EXPECT_EQ(settings.GetHeightFactor(-3.0f), 0.0f);
}

TEST(WindSettings, WindStopsGrowingAboveTheLayerNearTheGround) {
  projectairsim::WindSettings settings;
  settings.height_exponent = 0.14f;
  EXPECT_EQ(settings.GetHeightFactor(3000.0f),
            settings.GetHeightFactor(304.8f));
  EXPECT_LT(settings.GetHeightFactor(300.0f),
            settings.GetHeightFactor(304.8f));
}

// -----------------------------------------------------------------------------
// Turbulence

TEST(Turbulence, NoGustsWithoutStrength) {
  for (const auto& gust : Record(0.0f, kHeight, {10, 0, 0}, 100, 0.01f))
    EXPECT_EQ(gust, Vector3::Zero());
}

TEST(Turbulence, StrengthFollowsTheStandard) {
  const auto gusts = Record(kLight, kHeight, {20, 0, 0}, 1000000, 0.1f);
  EXPECT_NEAR(Strength(gusts, 0), kSigmaLevel, 0.04f * kSigmaLevel);
  EXPECT_NEAR(Strength(gusts, 1), kSigmaLevel, 0.04f * kSigmaLevel);
  EXPECT_NEAR(Strength(gusts, 2), kSigmaDown, 0.04f * kSigmaDown);
}

TEST(Turbulence, GustsLastAsLongAsTheStandardSays) {
  // After the time to fly one gust length, gusts along the flight path are 1/e
  // like before, and gusts across it half of that.
  const float speed = 20.0f, dt = 0.05f;
  const auto gusts = Record(kLight, kHeight, {0, speed, 0}, 2000000, dt);
  const int level = static_cast<int>(std::lround(kLengthLevel / speed / dt));
  const int down = static_cast<int>(std::lround(kHeight / speed / dt));
  EXPECT_NEAR(Similarity(gusts, 1, level), std::exp(-1.0f), 0.04f);
  EXPECT_NEAR(Similarity(gusts, 0, level), 0.5f * std::exp(-1.0f), 0.04f);
  EXPECT_NEAR(Similarity(gusts, 2, down), 0.5f * std::exp(-1.0f), 0.04f);
}

TEST(Turbulence, TimeStepDoesNotChangeTheGusts) {
  const auto fine = Record(kLight, 5.0f, {15, 0, 0}, 2000000, 0.003f);
  const auto coarse = Record(kLight, 5.0f, {15, 0, 0}, 300000, 0.02f);
  for (int axis : {0, 1, 2}) {
    EXPECT_NEAR(Strength(fine, axis) / Strength(coarse, axis), 1.0f, 0.08f);
    EXPECT_NEAR(Similarity(fine, axis, 100), Similarity(coarse, axis, 15),
                0.05f);
  }
}

TEST(Turbulence, FasterFlightMeetsGustsFaster) {
  const auto slow = Record(kLight, kHeight, {5, 0, 0}, 300000, 0.05f);
  const auto fast = Record(kLight, kHeight, {20, 0, 0}, 300000, 0.05f);
  EXPECT_LT(Similarity(fast, 0, 40), Similarity(slow, 0, 40) - 0.05f);
}

TEST(Turbulence, GustsStillChangeWhileHoveringInCalmAir) {
  const auto gusts = Record(kLight, 10.0f, Vector3::Zero(), 100000, 0.1f);
  EXPECT_LT(Similarity(gusts, 0, 1000), 0.2f);
  EXPECT_LT(Similarity(gusts, 1, 1000), 0.2f);
  EXPECT_LT(Similarity(gusts, 2, 1000), 0.2f);
}

TEST(Turbulence, TurningAroundDoesNotFlipTheGusts) {
  projectairsim::Turbulence turbulence;
  turbulence.Start(1, "drone");
  Vector3 before;
  for (int i = 0; i < 1000; ++i)
    before = turbulence.Update(kLight, kHeight, {10, 0, 0}, 0.003f);
  const Vector3 after = turbulence.Update(kLight, kHeight, {-10, 0, 0}, 0.003f);
  EXPECT_LT((after - before).norm(), 0.2f);
}

TEST(Turbulence, SameSeedGivesTheSameGusts) {
  const Vector3 air(10, 0, 0);
  const auto gusts = Record(kLight, kHeight, air, 50, 0.1f, "a", 7);
  EXPECT_EQ(gusts, Record(kLight, kHeight, air, 50, 0.1f, "a", 7));
  EXPECT_NE(gusts, Record(kLight, kHeight, air, 50, 0.1f, "a", 8));
  EXPECT_NE(gusts, Record(kLight, kHeight, air, 50, 0.1f, "b", 7));
}

// -----------------------------------------------------------------------------
// Environment

class EnvironmentWind : public ::testing::Test {
 protected:
  void SetUp() override { TearDown(); }
  void TearDown() override {
    projectairsim::Environment::wind_velocity = Vector3::Zero();
    projectairsim::Environment::wind_settings = projectairsim::WindSettings();
  }
};

TEST_F(EnvironmentWind, IsTheSceneWindByDefault) {
  projectairsim::Environment environment;
  projectairsim::Environment::wind_velocity = {3, -2, 1};
  environment.position_ned = {0, 0, -80};
  environment.UpdateWind({5, 0, 0}, 0.003f);
  EXPECT_EQ(environment.GetWindVelocity(), Vector3(3, -2, 1));
}

TEST_F(EnvironmentWind, GrowsWithHeightAndHasGusts) {
  projectairsim::Environment environment;
  projectairsim::Environment::wind_velocity = {5, 0, 0};
  projectairsim::Environment::wind_settings.height_exponent = 0.14f;
  environment.position_ned = {0, 0, -100};
  EXPECT_NEAR(environment.GetWindVelocity().x(), 6.902f, 1e-2f);

  projectairsim::Environment::wind_settings.turbulence_wind_speed = kLight;
  environment.UpdateWind(Vector3::Zero(), 0.003f);
  EXPECT_NE(environment.turbulence.GetVelocity(), Vector3::Zero());
  EXPECT_NEAR(environment.GetWindVelocity().x(),
              6.902f + environment.turbulence.GetVelocity().x(), 1e-2f);
}
