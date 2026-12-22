// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include "core_sim/wind.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "core_sim/error.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

constexpr float kMetersPerFoot = 0.3048f;

// The heights that the low-altitude formulas of MIL-F-8785C cover (m)
constexpr float kMinHeight = 10.0f * kMetersPerFoot;
constexpr float kMaxHeight = 1000.0f * kMetersPerFoot;

// Gusts across the flight path, for a strength of 1. `slow` follows `fast`.
template <typename T>
T AcrossGust(const T& fast, const T& slow) {
  static const float kSqrt3 = std::sqrt(3.0f);
  return (kSqrt3 * fast + (1.0f - kSqrt3) * slow) / std::sqrt(2.0f);
}

}  // namespace

float WindSettings::GetTurbulenceWindSpeed(const std::string& level) {
  constexpr float kMetersPerSecondPerKnot = 0.514444f;
  if (level == "none") return 0.0f;
  if (level == "light") return 15.0f * kMetersPerSecondPerKnot;
  if (level == "moderate") return 30.0f * kMetersPerSecondPerKnot;
  if (level == "severe") return 45.0f * kMetersPerSecondPerKnot;
  throw Error("'wind.turbulence' must be 'none', 'light', 'moderate' or "
              "'severe', not '" + level + "'.");
}

float WindSettings::GetHeightFactor(float height) const {
  return std::pow(std::clamp(height, 0.0f, kMaxHeight) / reference_height,
                  height_exponent);
}

void Turbulence::Start(uint32_t seed, const std::string& name) {
  std::vector<uint32_t> seeds(name.begin(), name.end());
  seeds.push_back(seed);
  std::seed_seq sequence(seeds.begin(), seeds.end());
  random_.seed(sequence);
  normal_.reset();

  // Start in the middle of the gusts instead of in calm air. In the long run,
  // `slow_` has half the variance of `fast_` and is half made up of it.
  fast_ = RandomVector();
  slow_ = 0.5f * (fast_ + RandomVector());
  velocity_ = Vector3::Zero();
}

const Vector3& Turbulence::Update(float wind_speed_20ft, float height,
                                  const Vector3& air_velocity, TimeSec dt) {
  if (wind_speed_20ft <= 0.0f) {
    velocity_ = Vector3::Zero();
    return velocity_;
  }

  // Strength (m/s) and length (m) of the gusts, MIL-F-8785C 3.7.3
  height = std::clamp(height, kMinHeight, kMaxHeight);
  const float shape = 0.177f + 0.000823f * height / kMetersPerFoot;
  const float strength_down = 0.1f * wind_speed_20ft;
  const float strength_level = strength_down / std::pow(shape, 0.4f);
  const float length_down = height;
  const float length_level = height / std::pow(shape, 1.2f);

  // The robot flies through gusts that hardly change by themselves. The gusts
  // also move each other, so they pass even in calm air.
  const float speed = std::hypot(air_velocity.norm(), strength_level);
  const float keep_level = std::exp(-speed * dt / length_level);
  const float keep_down = std::exp(-speed * dt / length_down);
  const Vector3 keep(keep_level, keep_level, keep_down);
  const Vector3 change = Vector3::Ones() - keep;

  const Vector3 noise = RandomVector();
  fast_ = keep.cwiseProduct(fast_) +
          (Vector3::Ones() - keep.cwiseProduct(keep))
              .cwiseSqrt()
              .cwiseProduct(noise);
  slow_ = keep.cwiseProduct(slow_) + change.cwiseProduct(fast_);

  // Gusts along the flight path change more slowly than those across it. The
  // states stay in world axes, so that a turn doesn't turn the gusts.
  Vector3 along(air_velocity.x(), air_velocity.y(), 0.0f);
  along = along.norm() > 1e-3f ? along.normalized() : Vector3::UnitX();
  const Vector3 gust = AcrossGust(fast_, slow_);
  const Vector3 level = gust + along * along.dot(fast_ - gust);
  velocity_ = Vector3(strength_level * level.x(), strength_level * level.y(),
                      strength_down * gust.z());
  return velocity_;
}

Vector3 Turbulence::RandomVector() {
  const float x = normal_(random_);
  const float y = normal_(random_);
  const float z = normal_(random_);
  return Vector3(x, y, z);
}

}  // namespace projectairsim
}  // namespace microsoft
