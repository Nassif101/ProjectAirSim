// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>

#include "core_sim/transforms/transform_utils.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

TEST(TransformUtils, ToQuaternion) {
  // General description:
  // Verifies to quaternion for TransformUtils.
  // Test basic example case
  // Arrange: prepare context for `constexpr float t0_roll = M_PI / 6.0f;`.
  constexpr float t0_roll = M_PI / 6.0f;
  constexpr float t0_pitch = M_PI / 3.0f;
  constexpr float t0_yaw = M_PI / 2.0f;
  constexpr float a0_w = 0.68301266f;
  constexpr float a0_x = -0.18301269f;
  constexpr float a0_y = 0.5f;
  constexpr float a0_z = 0.5f;

  // Act: run `auto q = projectairsim::TransformUtils::ToQuaternion(t0_roll, t0_pitch, t0_yaw);`.
  auto q = projectairsim::TransformUtils::ToQuaternion(t0_roll, t0_pitch, t0_yaw);

  // Assert: check result from `EXPECT_FLOAT_EQ(q.w(), a0_w);`.
  EXPECT_NEAR(q.w(), a0_w, 1e-6f);
  EXPECT_NEAR(q.x(), a0_x, 1e-6f);
  EXPECT_NEAR(q.y(), a0_y, 1e-6f);
  EXPECT_NEAR(q.z(), a0_z, 1e-6f);
}

namespace {

constexpr float kDegree = static_cast<float>(M_PI / 180.0);

// The largest angle between two rotations, in rad
double GetAngleBetween(const Eigen::Quaterniond& a,
                       const Eigen::Quaterniond& b) {
  return 2.0 * std::asin(std::min(1.0, (a.conjugate() * b).vec().norm()));
}

Eigen::Quaterniond MakeRotation(double roll, double pitch, double yaw) {
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}

}  // namespace

TEST(TransformUtils, ToQuaternionPointsExactlyUpAndDown) {
  for (const float yaw : {-170.0f, 0.0f, 35.0f}) {
    const auto down = projectairsim::TransformUtils::ToQuaternion(
        0.0f, -90.0f * kDegree, yaw * kDegree);
    const auto up = projectairsim::TransformUtils::ToQuaternion(
        0.0f, 90.0f * kDegree, yaw * kDegree);
    const projectairsim::Vector3 ahead(1.0f, 0.0f, 0.0f);
    // -90 degrees of pitch is down, and +z is down, too
    EXPECT_NEAR(((down * ahead) - projectairsim::Vector3(0, 0, 1)).norm(), 0.0f,
                1e-6f);
    EXPECT_NEAR(((up * ahead) - projectairsim::Vector3(0, 0, -1)).norm(), 0.0f,
                1e-6f);
  }
}

TEST(TransformUtils, KeepsTheRotationAroundStraightUpAndDown) {
  for (const float pitch :
       {89.0f, 89.5f, 89.9f, 89.99f, 89.9999f, 90.0f, 90.001f, 90.1f, 91.0f}) {
    for (const float sign : {-1.0f, 1.0f}) {
      for (const float roll : {-150.0f, 0.0f, 20.0f, 90.0f}) {
        for (const float yaw : {-170.0f, 0.0f, 35.0f, 90.0f}) {
          const float roll_rad = roll * kDegree;
          const float pitch_rad = sign * pitch * kDegree;
          const float yaw_rad = yaw * kDegree;
          const auto rotation = MakeRotation(roll_rad, pitch_rad, yaw_rad);
          const auto quaternion = projectairsim::TransformUtils::ToQuaternion(
              roll_rad, pitch_rad, yaw_rad);
          EXPECT_LT(GetAngleBetween(quaternion.cast<double>(), rotation), 1e-6)
              << roll << " " << sign * pitch << " " << yaw;

          // There are many angles for the same rotation, but all have to lead
          // back to it
          const auto angles = projectairsim::TransformUtils::ToRPY(quaternion);
          EXPECT_LE(std::abs(angles.y()), 90.001f * kDegree);
          EXPECT_LT(
              GetAngleBetween(MakeRotation(angles.x(), angles.y(), angles.z()),
                              rotation),
              1e-5)
              << roll << " " << sign * pitch << " " << yaw;
        }
      }
    }
  }
}

TEST(TransformUtils, ToRpy) {
  // General description:
  // Verifies to rpy for TransformUtils.
  // Arrange: prepare context for `microsoft::projectairsim::Quaternion q(0.68301266f, -0.18301269f, 0.5f,`.
  microsoft::projectairsim::Quaternion q(0.68301266f, -0.18301269f, 0.5f,
                                       0.5f);  // w, x, y, z

  // Act: run `auto v = projectairsim::TransformUtils::ToRPY(q);`.
  auto v = projectairsim::TransformUtils::ToRPY(q);

  // Assert: check result from `EXPECT_FLOAT_EQ(v.x(), M_PI / 6.0f);`.
  EXPECT_FLOAT_EQ(v.x(), M_PI / 6.0f);
  EXPECT_FLOAT_EQ(v.y(), M_PI / 3.0f);
  EXPECT_FLOAT_EQ(v.z(), M_PI / 2.0f);
}

TEST(TransformUtils, Vector3ToCentimeters) {
  // General description:
  // Verifies vector3 to centimeters for TransformUtils.
  // Arrange: prepare context for `auto x_meters = projectairsim::Vector3(1, 2, 3);`.
  auto x_meters = projectairsim::Vector3(1, 2, 3);
      // Act: run `auto v = projectairsim::TransformUtils::ToCentimeters<projectairsim::Vector3>(`.
  auto v = projectairsim::TransformUtils::ToCentimeters<projectairsim::Vector3>(
      x_meters);

  // Assert: check result from `EXPECT_FLOAT_EQ(v.x(), 100);`.
  EXPECT_FLOAT_EQ(v.x(), 100);
  EXPECT_FLOAT_EQ(v.y(), 200);
  EXPECT_FLOAT_EQ(v.z(), 300);
}

TEST(TransformUtils, FloatToCentimeters) {
  // General description:
  // Verifies float to centimeters for TransformUtils.
  // Arrange: prepare context for `float x_meters = 1.23;`.
  float x_meters = 1.23;
  // Act: run `auto v = projectairsim::TransformUtils::ToCentimeters<float>(x_meters);`.
  auto v = projectairsim::TransformUtils::ToCentimeters<float>(x_meters);

  // Assert: check result from `EXPECT_FLOAT_EQ(v, 123);`.
  EXPECT_FLOAT_EQ(v, 123);
}

TEST(TransformUtils, Vector3ToMeters) {
  // General description:
  // Verifies vector3 to meters for TransformUtils.
  // Arrange: prepare context for `auto x_centimeters = projectairsim::Vector3(100, 200, 300);`.
  auto x_centimeters = projectairsim::Vector3(100, 200, 300);
      // Act: run `auto v = projectairsim::TransformUtils::ToMeters<projectairsim::Vector3>(`.
  auto v = projectairsim::TransformUtils::ToMeters<projectairsim::Vector3>(
      x_centimeters);

  // Assert: check result from `EXPECT_FLOAT_EQ(v.x(), 1.0);`.
  EXPECT_FLOAT_EQ(v.x(), 1.0);
  EXPECT_FLOAT_EQ(v.y(), 2.0);
  EXPECT_FLOAT_EQ(v.z(), 3.0);
}

TEST(TransformUtils, FloatToMeters) {
  // General description:
  // Verifies float to meters for TransformUtils.
  // Arrange: prepare context for `float x_centimeters = 123;`.
  float x_centimeters = 123;
  // Act: run `auto v = projectairsim::TransformUtils::ToMeters<float>(x_centimeters);`.
  auto v = projectairsim::TransformUtils::ToMeters<float>(x_centimeters);

  // Assert: check result from `EXPECT_FLOAT_EQ(v, 1.23);`.
  EXPECT_FLOAT_EQ(v, 1.23);
}
