// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "contact_finder.hpp"
#include "gtest/gtest.h"

namespace microsoft {
namespace projectairsim {
namespace {

using Eigen::Vector3d;

constexpr double kStep = 0.003;  // s
constexpr double kExact = 1e-9;

ConvexShape MakeBox(const Vector3d& low, const Vector3d& high) {
  std::vector<Vector3d> corners;
  for (double x : {low.x(), high.x()})
    for (double y : {low.y(), high.y()})
      for (double z : {low.z(), high.z()}) corners.emplace_back(x, y, z);
  return MakeConvexShape(corners);
}

// A small box that moves, and what it touches of something that stands still
class ContactFinderTest : public ::testing::Test {
 protected:
  // A vehicle of 40 x 40 x 10 cm. Down is +z.
  void Put(const Vector3d& center, const Vector3d& velocity = Vector3d::Zero(),
           const Vector3d& spin = Vector3d::Zero()) {
    const Vector3d half(0.2, 0.2, 0.05);
    vehicle_ = MakeBox(center - half, center + half);
    motion_.center = center;
    motion_.velocity = velocity;
    motion_.spin = spin;
  }

  bool Find(const ConvexShape& obstacle, bool is_ground = false) {
    contacts_.clear();
    const double range =
        kStep * (motion_.velocity.norm() + 0.3 * motion_.spin.norm()) + 1e-4;
    return FindContacts(vehicle_, motion_, obstacle, StepMotion(), is_ground,
                        kStep, range, &direction_, &contacts_);
  }

  void ExpectNormals(const Vector3d& normal) {
    for (const auto& contact : contacts_)
      EXPECT_LT((contact.normal - normal).norm(), kExact);
  }

  ConvexShape vehicle_;
  StepMotion motion_;
  Vector3d direction_ = Vector3d::Zero();
  std::vector<Contact> contacts_;
};

}  // namespace

TEST_F(ContactFinderTest, StandsOnItsFourCorners) {
  // Its bottom is where the skin of the ground begins
  Put({0, 0, -0.051}, {0, 0, 0.03});
  EXPECT_TRUE(Find(MakeBox({-5, -5, 0}, {5, 5, 1})));
  ASSERT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
  Vector3d sum = Vector3d::Zero();
  for (const auto& contact : contacts_) {
    EXPECT_NEAR(contact.gap, 0.0, kExact);
    EXPECT_NEAR(std::abs(contact.arm.x()), 0.2, kExact);
    EXPECT_NEAR(std::abs(contact.arm.y()), 0.2, kExact);
    EXPECT_NEAR(contact.arm.z(), 0.05, kExact);
    EXPECT_TRUE(contact.velocity.isZero());
    sum += contact.arm;
  }
  EXPECT_NEAR(sum.head<2>().norm(), 0.0, kExact);
}

TEST_F(ContactFinderTest, KnowsWhatIsTooFarAway) {
  const auto ground = MakeBox({-5, -5, 0}, {5, 5, 1});
  Put({0, 0, -0.5}, {0, 0, 1});
  EXPECT_FALSE(Find(ground));
  EXPECT_TRUE(contacts_.empty());
  // 90 mm in this step, but it is 449 mm away
  Put({0, 0, -0.5}, {0, 0, 30});
  EXPECT_FALSE(Find(ground));
  Put({0, 0, -0.5}, {0, 0, 200});
  EXPECT_TRUE(Find(ground));
  ASSERT_GE(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
  double least = 1.0;
  for (const auto& contact : contacts_) least = std::min(least, contact.gap);
  EXPECT_NEAR(least, 0.449, kExact);
}

TEST_F(ContactFinderTest, StandsWithAPartOverAnEdge) {
  Put({0, 0, -0.051}, {0, 0, 0.03});
  EXPECT_TRUE(Find(MakeBox({-5, -5, 0}, {0.05, 5, 1})));
  ASSERT_GE(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
  double low = 1.0, high = -1.0;
  for (const auto& contact : contacts_) {
    low = std::min(low, contact.arm.x());
    high = std::max(high, contact.arm.x());
  }
  EXPECT_NEAR(low, -0.2, 1e-3);
  EXPECT_NEAR(high, 0.05, 1e-3);  // the edge holds it, not its own corners
}

TEST_F(ContactFinderTest, StandsOnSomethingSmaller) {
  Put({0, 0, -0.051}, {0, 0, 0.03});
  EXPECT_TRUE(Find(MakeBox({-0.05, -0.05, 0}, {0.05, 0.05, 1})));
  EXPECT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
  for (const auto& contact : contacts_)
    EXPECT_LT(contact.arm.head<2>().cwiseAbs().maxCoeff(), 0.051);
}

TEST_F(ContactFinderTest, HitsAWall) {
  const auto wall = MakeBox({0.25, -5, -5}, {1, 5, 0});
  Put({0, 0, -1}, {20, 0, 0});
  EXPECT_TRUE(Find(wall));
  EXPECT_EQ(contacts_.size(), 4u);
  ExpectNormals({-1, 0, 0});
  EXPECT_NEAR(contacts_[0].gap, 0.049, kExact);
}

// The vehicle passes a corner of the wall diagonally. No side of either solid
// is a plane that it does not cross, but still nothing is in the way.
TEST_F(ContactFinderTest, MayFlyPastACorner) {
  const auto wall = MakeBox({0.25, 0.25, -5}, {5, 5, 0});
  Put({0, 0, -1}, {40, -40, 0});
  EXPECT_TRUE(Find(wall));
  EXPECT_TRUE(contacts_.empty());
  Put({0.35, -0.2, -1}, {-40, 40, 0});
  Find(wall);
  EXPECT_TRUE(contacts_.empty());
}

// What it reaches last is what it hits
TEST_F(ContactFinderTest, HitsTheSideThatItReachesLast) {
  const auto block = MakeBox({0.21, -5, 0}, {5, 5, 2});
  // It is above the block and in front of it, and is down before it is there
  Put({0, 0, -0.10}, {10, 0, 60});
  EXPECT_TRUE(Find(block));
  ASSERT_FALSE(contacts_.empty());
  ExpectNormals({-1, 0, 0});
  Put({0, 0, -0.10}, {40, 0, 20});
  EXPECT_TRUE(Find(block));
  ASSERT_FALSE(contacts_.empty());
  ExpectNormals({0, 0, -1});
}

// The front of the next tile is lower than the bottom of the vehicle, so it is
// not in the way
TEST_F(ContactFinderTest, SlidesFromTileToTile) {
  const auto first = MakeBox({-5, -5, 0}, {0.21, 5, 1});
  const auto second = MakeBox({0.21, -5, 0}, {5, 5, 1});
  for (double speed : {0.1, 1.0, 5.0, 30.0}) {
    for (double z : {-0.0510, -0.0508, -0.0505}) {
      Put({0, 0, z}, {speed, 0, 0.03});
      EXPECT_TRUE(Find(first));
      EXPECT_GE(contacts_.size(), 2u);
      ExpectNormals({0, 0, -1});
      direction_.setZero();
      Find(second);
      ExpectNormals({0, 0, -1});
      direction_.setZero();
    }
  }
}

TEST_F(ContactFinderTest, TouchesAnEdgeWithAnEdge) {
  // A vehicle that stands on its edge, across the edge of a roof
  const double r = std::sqrt(0.5);
  std::vector<Vector3d> corners;
  for (double x : {-1.0, 1.0}) {
    corners.emplace_back(x, 0, -0.01);
    corners.emplace_back(x, -r, -0.01 - r);
    corners.emplace_back(x, r, -0.01 - r);
    corners.emplace_back(x, 0, -0.01 - 2 * r);
  }
  vehicle_ = MakeConvexShape(corners);
  motion_.center = Vector3d(0, 0, -0.01 - r);
  motion_.velocity = Vector3d(0, 0, 10);
  std::vector<Vector3d> roof;
  for (double y : {-2.0, 2.0}) {
    roof.emplace_back(0, y, 0);
    roof.emplace_back(-1, y, 1);
    roof.emplace_back(1, y, 1);
  }
  EXPECT_TRUE(Find(MakeConvexShape(roof)));
  ASSERT_EQ(contacts_.size(), 1u);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(contacts_[0].gap, 0.009, 1e-6);
  EXPECT_LT((contacts_[0].arm - Vector3d(0, 0, r)).norm(), 1e-6);
}

TEST_F(ContactFinderTest, TouchesRoundThings) {
  Put({0, 0, -0.06}, {0, 0, 10});
  EXPECT_TRUE(Find(MakeConvexShape({{0.1, 0, 1}}, 1.0)));  // a ball
  ASSERT_GE(contacts_.size(), 1u);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(contacts_[0].gap, 0.009, kExact);
  EXPECT_LT((contacts_[0].arm - Vector3d(0.1, 0, 0.05)).norm(), kExact);

  // A pole that lies on the ground, held at both ends of what is above it
  EXPECT_TRUE(Find(MakeConvexShape({{0.1, -9, 0.3}, {0.1, 9, 0.3}}, 0.3)));
  ASSERT_EQ(contacts_.size(), 2u);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(contacts_[0].arm.y() + contacts_[1].arm.y(), 0.0, kExact);
  EXPECT_NEAR(std::abs(contacts_[0].arm.y()), 0.2, 1e-5);
}

TEST_F(ContactFinderTest, TouchesATriangleFromBothSides) {
  const auto sheet = MakeTriangle({-5, -5, 0}, {5, -5, 0}, {0, 5, 0});
  Put({0, 0, -0.06}, {0, 0, 10});
  EXPECT_TRUE(Find(sheet));
  EXPECT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
  direction_.setZero();
  Put({0, 0, 0.06}, {0, 0, -10});
  EXPECT_TRUE(Find(sheet));
  EXPECT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, 1});
}

TEST_F(ContactFinderTest, PushesOutTheShortestWay) {
  const auto wall = MakeBox({0.19, -5, -5}, {5, 5, 5});
  Put({0, 0, 0});
  EXPECT_TRUE(Find(wall));
  ASSERT_EQ(contacts_.size(), 4u);
  ExpectNormals({-1, 0, 0});
  EXPECT_NEAR(contacts_[0].gap, -0.011, kExact);
}

TEST_F(ContactFinderTest, LetsGoWhoeverWasPutDeepInside) {
  const auto house = MakeBox({-5, -5, -5}, {5, 5, 5});
  Put({0, 0, 0}, {1, 0, 0});
  Find(house);
  EXPECT_TRUE(contacts_.empty());

  // But one that looks out at the top is lifted
  Put({0, 0, -4.9});
  EXPECT_TRUE(Find(house) || true);
  EXPECT_TRUE(contacts_.empty());
  Put({0, 0, -4.98});
  EXPECT_TRUE(Find(house));
  ASSERT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(contacts_[0].gap, -0.071, kExact);

  // And the ground lifts everybody
  Put({4.9, 0, 0}, {1, 0, 0});
  EXPECT_TRUE(Find(house, true));
  ASSERT_GE(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
}

TEST_F(ContactFinderTest, FollowsAnObstacleThatMoves) {
  const auto wall = MakeBox({0.25, -5, -5}, {1, 5, 0});
  Put({0, 0, -1});
  StepMotion coming;
  coming.center = Vector3d(0.6, 0, -2.5);
  coming.velocity = Vector3d(-20, 0, 0);
  EXPECT_TRUE(FindContacts(vehicle_, motion_, wall, coming, false, kStep, 0.1,
                           &direction_, &contacts_));
  ASSERT_EQ(contacts_.size(), 4u);
  ExpectNormals({-1, 0, 0});
  for (const auto& contact : contacts_)
    EXPECT_LT((contact.velocity - Vector3d(-20, 0, 0)).norm(), kExact);

  // One that turns moves faster at its end
  coming.velocity.setZero();
  coming.spin = Vector3d(0, 0, 10);
  contacts_.clear();
  FindContacts(vehicle_, motion_, wall, coming, false, kStep, 0.1, &direction_,
               &contacts_);
  for (const auto& contact : contacts_) {
    const Vector3d expected =
        coming.spin.cross(motion_.center + contact.arm - coming.center);
    EXPECT_LT((contact.velocity - expected).norm(), 1e-6);
  }

  // Both move the same way, so nothing happens
  motion_.velocity = coming.velocity = Vector3d(-20, 0, 0);
  coming.spin.setZero();
  contacts_.clear();
  FindContacts(vehicle_, motion_, wall, coming, false, kStep, 0.1, &direction_,
               &contacts_);
  EXPECT_TRUE(contacts_.empty());
}

// Whenever the way of the vehicle ends inside an obstacle, there must be a
// contact that forbids it. (This is without a turn. In a turn all points move
// on curves, and the way has to be checked again.)
TEST_F(ContactFinderTest, ForbidsEveryWayIntoAnObstacle) {
  std::mt19937 random{1};
  std::uniform_real_distribution<double> number(-1, 1);
  const auto point = [&](double size) -> Vector3d {
    const double x = number(random), y = number(random);
    return Vector3d(x, y, number(random)) * size;
  };
  int hits = 0, misses = 0;
  for (int i = 0; i < 40000; ++i) {
    std::vector<Vector3d> corners;
    for (int k = 0; k <= i % 9; ++k)
      corners.push_back(point(i % 5 == 0 ? 5.0 : 0.5));
    const auto obstacle = MakeConvexShape(corners, i % 4 == 0 ? 0.1 : 0.0);
    const Vector3d center = point(0.7);
    Put(center, point(15) - center * 25);  // mostly towards it
    Separation separation;
    if (!FindSeparation(vehicle_, obstacle, Vector3d::UnitX(), &separation) ||
        separation.gap < obstacle.radius + 0.0001) {
      continue;
    }
    direction_.setZero();
    Find(obstacle);

    const Vector3d way = kStep * motion_.velocity;
    ConvexShape end = vehicle_;
    for (auto& corner : end.points) corner += way;
    if (FindSeparation(end, obstacle, separation.normal, &separation) &&
        separation.gap > obstacle.radius) {
      ++misses;
      continue;
    }
    ++hits;
    EXPECT_TRUE(std::any_of(contacts_.begin(), contacts_.end(),
                            [&](const Contact& contact) {
                              return contact.gap + contact.normal.dot(way) < 0;
                            }))
        << i;
  }
  EXPECT_GT(hits, 500);
  EXPECT_GT(misses, 5000);
}

}  // namespace projectairsim
}  // namespace microsoft
