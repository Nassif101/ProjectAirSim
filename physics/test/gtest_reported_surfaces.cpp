// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <vector>

#include "gtest/gtest.h"
#include "reported_surfaces.hpp"

namespace projectairsim = microsoft::projectairsim;

using projectairsim::Vector3;

// A box that is 1 m long and wide and 0.2 m high. The ground is at a height of
// 0 and a wall at x = 2 m.
class ReportedSurfaces : public ::testing::Test {
 protected:
  void SetUp() override {
    std::vector<Vector3> corners;
    for (float x : {-0.5f, 0.5f})
      for (float y : {-0.5f, 0.5f})
        for (float z : {-0.1f, 0.1f}) corners.emplace_back(x, y, z);
    surfaces_.SetCorners(corners);
  }

  void Report(const Vector3& normal, const Vector3& place, float depth = 0) {
    report_ = projectairsim::CollisionInfo(true, normal, place,
                                           vehicle_.position, depth, 0, "", 0);
    surfaces_.Update(report_, vehicle_, 0.003f);
  }
  void StopReporting() {
    report_.has_collided = false;
    surfaces_.Update(report_, vehicle_, 0.003f);
  }
  void Move(const Vector3& position, float seconds = 0.003f) {
    vehicle_.position = position;
    surfaces_.Update(report_, vehicle_, seconds);
  }

  std::vector<projectairsim::Contact> Find() const {
    return surfaces_.FindContacts(vehicle_, 0.05);
  }
  // The surface keeps the vehicle 1 mm away from the obstacle. Otherwise the
  // engine reports the same touch again and again.
  void ExpectGap(double gap) const {
    const auto contacts = Find();
    EXPECT_EQ(contacts.size(), 4);
    for (const auto& contact : contacts)
      EXPECT_NEAR(contact.gap, gap - 0.001, 1e-5);
  }

  projectairsim::ReportedSurfaces surfaces_;
  projectairsim::Pose vehicle_{Vector3(0, 0, -0.1f),
                               projectairsim::Quaternion::Identity()};
  projectairsim::CollisionInfo report_;
  const Vector3 up_{0, 0, -1};
};

TEST_F(ReportedSurfaces, FindsAllCornersThatTouch) {
  EXPECT_TRUE(Find().empty()) << "Nothing is reported yet";
  Report(up_, {0.5f, 0.5f, 0});
  ExpectGap(0);
  for (const auto& contact : Find()) {
    EXPECT_NEAR(contact.arm.z(), 0.1, 1e-6);
    EXPECT_NEAR(contact.arm.head<2>().cwiseAbs().minCoeff(), 0.5, 1e-6);
    EXPECT_EQ(contact.normal, Eigen::Vector3d(0, 0, -1));
  }

  // On its nose
  vehicle_.position.z() = -0.5f;
  vehicle_.orientation =
      projectairsim::AngleAxis(-static_cast<float>(M_PI_2), Vector3::UnitY());
  ExpectGap(0);
}

TEST_F(ReportedSurfaces, StayWhileTheVehicleTouchesThem) {
  Report(up_, {0.5f, 0.5f, 0});
  StopReporting();
  Move({0.02f, 0, -0.105f}, 10.0f);
  ExpectGap(0.005);

  // It comes back from a small jump before the engine notices that
  Move({0.02f, 0, -0.14f}, 0.1f);
  ExpectGap(0.04);
  Move({0.02f, 0, -0.1f});
  ExpectGap(0);

  Move({0.02f, 0, -0.14f}, 0.3f);
  EXPECT_TRUE(Find().empty()) << "The vehicle has left the surface";
}

TEST_F(ReportedSurfaces, StayWhileTheyAreReported) {
  Report(up_, {0.5f, 0.5f, 0});
  Move({3, 0, -0.14f}, 10.0f);
  ExpectGap(0.04);
  Move({3, 0, -0.4f}, 10.0f);
  Move({6, 0, -0.1f});
  ExpectGap(0);
}

TEST_F(ReportedSurfaces, EndSomewhere) {
  Report(up_, {0.5f, 0.5f, 0});
  StopReporting();
  Move({0.7f, 0, -0.1f});
  ExpectGap(0);
  Move({0.8f, 0, -0.1f});
  EXPECT_TRUE(Find().empty()) << "Nobody knows what is here";
}

TEST_F(ReportedSurfaces, AreWhereTheVehicleComesOut) {
  vehicle_.position.z() = -0.08f;
  for (float place : {0.0f, 0.02f}) {
    SCOPED_TRACE(place > 0.0f ? "Place on the vehicle" : "Place on the ground");
    surfaces_.Clear();
    Report(up_, {0.5f, 0.5f, place}, 0.02f);
    ExpectGap(-0.02);
  }
}

// It has moved on until it was reported
TEST_F(ReportedSurfaces, StayWhereTheTouchWas) {
  vehicle_.position.z() = 0.0f;
  Report(up_, {0.5f, 0.5f, 0}, 0.01f);
  ExpectGap(-0.1);
}

// Then the vehicle is not as small as its corners tell
TEST_F(ReportedSurfaces, HoldAVehicleWithUnknownLegs) {
  vehicle_.position.z() = -0.4f;
  Report(up_, {0.3f, 0.3f, 0});
  ExpectGap(0);
}

TEST_F(ReportedSurfaces, KeepTheVehicleInACorner) {
  vehicle_.position.x() = 1.5f;
  Report(up_, {1, 0.5f, 0});
  Report({-1, 0, 0}, {2, 0.5f, -0.1f});
  EXPECT_EQ(Find().size(), 8);

  Report(up_, {1.2f, -0.5f, 0});
  EXPECT_EQ(Find().size(), 8) << "It has reported the ground before";
  surfaces_.Clear();
  EXPECT_TRUE(Find().empty());
}

// Somebody has put the vehicle somewhere else, but the engine does not know yet
TEST_F(ReportedSurfaces, DoNotPullTheVehicleOutOfFarAway) {
  Report(up_, {0.5f, 0.5f, 0});
  ExpectGap(0);
  Move({0, 0, 3});
  EXPECT_TRUE(Find().empty());
}
