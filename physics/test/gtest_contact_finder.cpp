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

constexpr float kStep = 0.003f;  // s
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
  // A vehicle of 40 x 40 x 10 cm that goes some way in this step. Down is +z.
  void Put(const Vector3d& center, const Vector3d& way = Vector3d::Zero(),
           const Vector3d& turn = Vector3d::Zero()) {
    const Vector3d half(0.2, 0.2, 0.05);
    vehicle_ = MakeBox(center - half, center + half);
    Go(center, way, turn);
  }

  void Go(const Vector3d& center, const Vector3d& way,
          const Vector3d& turn = Vector3d::Zero()) {
    center_ = center;
    way_ = way;
    motion_ = Eigen::Translation3d(center + way) *
              Eigen::AngleAxisd(turn.norm(), turn.stableNormalized()) *
              Eigen::Translation3d(-center);
    range_ = way.norm() + 2.0 * turn.norm() + 1e-4;
  }

  bool Find(const ConvexShape& obstacle, bool is_held = false) {
    contacts_.clear();
    const ContactFinder finder(vehicle_, motion_, center_, range_, kStep);
    Separation at_start;
    EXPECT_TRUE(
        FindSeparation(vehicle_, obstacle, Vector3d::UnitX(), &at_start));
    if (!finder.FindHit(obstacle, at_start, is_held, &hit_)) return false;
    finder.AddContacts(obstacle, hit_, &contacts_);
    return true;
  }

  void FindInside(const ConvexShape& obstacle, bool is_ground = false) {
    contacts_.clear();
    ContactFinder(vehicle_, motion_, center_, range_, kStep)
        .AddContactsInside(obstacle, is_ground, &contacts_);
  }

  double FindLeastGap() const {
    double least = 1e9;
    for (const auto& contact : contacts_) least = std::min(least, contact.gap);
    return least;
  }

  void ExpectNormals(const Vector3d& normal) {
    for (const auto& contact : contacts_)
      EXPECT_LT((contact.normal - normal).norm(), 1e-6);
  }

  ConvexShape vehicle_;
  Vector3d center_, way_;
  Eigen::Affine3d motion_;
  double range_ = 0.0;
  ContactFinder::Hit hit_;
  std::vector<Contact> contacts_;
};

}  // namespace

TEST_F(ContactFinderTest, StandsOnItsFourCorners) {
  // Its bottom is where the skin of the ground begins
  Put({0, 0, -0.051}, {0, 0, 1e-4});
  EXPECT_TRUE(Find(MakeBox({-5, -5, 0}, {5, 5, 1})));
  EXPECT_TRUE(hit_.is_resting);
  ASSERT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
  Vector3d sum = Vector3d::Zero();
  for (const auto& contact : contacts_) {
    EXPECT_NEAR(contact.gap, 0.0, kExact);
    EXPECT_NEAR(std::abs(contact.arm.x()), 0.2, kExact);
    EXPECT_NEAR(std::abs(contact.arm.y()), 0.2, kExact);
    EXPECT_NEAR(contact.arm.z(), 0.05, kExact);
    sum += contact.arm;
  }
  EXPECT_NEAR(sum.head<2>().norm(), 0.0, kExact);
}

TEST_F(ContactFinderTest, KnowsWhatIsTooFarAway) {
  const auto ground = MakeBox({-5, -5, 0}, {5, 5, 1});
  Put({0, 0, -0.5}, {0, 0, 0.003});
  EXPECT_FALSE(Find(ground));
  Put({0, 0, -0.5}, {0, 0, 0.4});  // it is 450 mm away
  EXPECT_FALSE(Find(ground));
  Put({0, 0, -0.5}, {0, 0, 0.6});
  EXPECT_TRUE(Find(ground));
  EXPECT_FALSE(hit_.is_resting);
  EXPECT_NEAR(hit_.time, 0.449 / 0.6, kExact);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(FindLeastGap(), 0.449, 1e-7);
}

// Whoever is held by contacts may come into the skin, but not through it
TEST_F(ContactFinderTest, LetsAHeldVehicleSink) {
  const auto ground = MakeBox({-5, -5, 0}, {5, 5, 1});
  Put({0, 0, -0.051}, {0, 0, 3e-4});
  EXPECT_TRUE(Find(ground));
  EXPECT_FALSE(Find(ground, true));
  Put({0, 0, -0.051}, {0, 0, 9.5e-4});
  EXPECT_TRUE(Find(ground, true));
}

TEST_F(ContactFinderTest, StandsWithAPartOverAnEdge) {
  Put({0, 0, -0.051}, {0, 0, 1e-4});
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
  Put({0, 0, -0.051}, {0, 0, 1e-4});
  EXPECT_TRUE(Find(MakeBox({-0.05, -0.05, 0}, {0.05, 0.05, 1})));
  EXPECT_TRUE(hit_.is_resting);
  EXPECT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
  for (const auto& contact : contacts_)
    EXPECT_LT(contact.arm.head<2>().cwiseAbs().maxCoeff(), 0.051);
}

TEST_F(ContactFinderTest, HitsAWall) {
  const auto wall = MakeBox({0.25, -5, -5}, {1, 5, 0});
  Put({0, 0, -1}, {0.06, 0, 0});
  EXPECT_TRUE(Find(wall));
  EXPECT_NEAR(hit_.time, 0.049 / 0.06, kExact);
  EXPECT_EQ(contacts_.size(), 4u);
  ExpectNormals({-1, 0, 0});
  EXPECT_NEAR(contacts_[0].gap, 0.049, kExact);
}

// It comes to the end of a wall from the side. Its front corner passes in front
// of the wall, so only the other one can hit it.
TEST_F(ContactFinderTest, HitsAWallWithTheCornerThatIsOverIt) {
  const auto wall = MakeBox({0.25, 0, -5}, {1, 5, 0});
  Put({0, 0, -1}, {0.06, 0, 0});
  EXPECT_TRUE(Find(wall));
  ASSERT_GE(contacts_.size(), 4u);
  ExpectNormals({-1, 0, 0});
  for (const auto& contact : contacts_) EXPECT_GT(contact.arm.y(), -1.1e-3);
}

// The vehicle passes a corner of the wall diagonally. No side of either solid
// is a plane that it does not cross, but still nothing is in the way.
TEST_F(ContactFinderTest, MayFlyPastACorner) {
  const auto wall = MakeBox({0.25, 0.25, -5}, {5, 5, 0});
  Put({0, 0, -1}, {0.12, -0.12, 0});
  EXPECT_FALSE(Find(wall));
  Put({0.35, -0.2, -1}, {-0.12, 0.12, 0});
  EXPECT_FALSE(Find(wall));
}

// What it reaches last is what it hits
TEST_F(ContactFinderTest, HitsTheSideThatItReachesLast) {
  const auto block = MakeBox({0.21, -5, 0}, {5, 5, 2});
  // It is above the block and in front of it, and is down before it is there
  Put({0, 0, -0.10}, {0.03, 0, 0.18});
  EXPECT_TRUE(Find(block));
  ASSERT_FALSE(contacts_.empty());
  ExpectNormals({-1, 0, 0});
  Put({0, 0, -0.10}, {0.12, 0, 0.06});
  EXPECT_TRUE(Find(block));
  ASSERT_FALSE(contacts_.empty());
  ExpectNormals({0, 0, -1});
}

// The front of the next tile is lower than the bottom of the vehicle, so it is
// not in the way
TEST_F(ContactFinderTest, SlidesFromTileToTile) {
  const auto second = MakeBox({0.21, -5, 0}, {5, 5, 1});
  for (double way : {0.0003, 0.003, 0.015, 0.1}) {
    for (double z : {-0.0510, -0.0508, -0.0507}) {
      Put({0, 0, z}, {way, 0, 1e-4});
      Find(second);
      ExpectNormals({0, 0, -1});
    }
  }
}

// It lands right before the seam between two tiles. On its way down it passes
// the plane of the front of the second one, but the first one holds it before
// it is low enough to run into that.
TEST_F(ContactFinderTest, LandsBeforeItRunsIntoTheNextTile) {
  const auto first = MakeBox({-5, -5, 0}, {0.2007, 5, 1});
  const auto second = MakeBox({0.2007, -5, 0}, {5, 5, 1});
  Put({0, 0, -0.0511}, {0.0007, 0, 0.0015});
  EXPECT_TRUE(Find(first));
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(hit_.time, 0.1 / 1.5, 1e-6);
  EXPECT_TRUE(Find(second));
  ExpectNormals({-1, 0, 0});
  EXPECT_NEAR(hit_.time, 1.1 / 1.5, 1e-3);

  // It was not in front of it before, so it does not rest there either
  Put({0, 0, -0.0502}, {0.0004, 0, 0.0004});
  EXPECT_TRUE(Find(second));
  ExpectNormals({-1, 0, 0});
  EXPECT_FALSE(hit_.is_resting);
  Put({0, 0, -0.0498}, {0.0004, 0, 0.0004});
  EXPECT_TRUE(Find(second));
  EXPECT_TRUE(hit_.is_resting);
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
  Go({0, 0, -0.01 - r}, {0, 0, 0.03});
  std::vector<Vector3d> roof;
  for (double y : {-2.0, 2.0}) {
    roof.emplace_back(0, y, 0);
    roof.emplace_back(-1, y, 1);
    roof.emplace_back(1, y, 1);
  }
  EXPECT_TRUE(Find(MakeConvexShape(roof)));
  EXPECT_FALSE(hit_.is_resting);
  ASSERT_EQ(contacts_.size(), 1u);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(contacts_[0].gap, 0.0095, 1e-6);  // edges have half the skin
  EXPECT_LT((contacts_[0].arm - Vector3d(0, 0, r)).norm(), 1e-6);
}

// A vehicle that lies on edges may sink a little into their skin. The next edge
// of the same height must not be in its way then.
TEST_F(ContactFinderTest, PassesCloseOverTheNextEdge) {
  std::vector<Vector3d> roof;
  for (double y : {-2.0, 2.0}) {
    roof.emplace_back(0.2002, y, 0);
    roof.emplace_back(-0.8, y, 1);
    roof.emplace_back(1.2, y, 1);
  }
  const auto ridge = MakeConvexShape(roof);
  for (double height : {0.00021, 0.00025, 0.0003, 0.0004, 0.0005}) {
    SCOPED_TRACE(height);
    Put({0, 0, -0.05 - height}, {0.0003, 0, 0});
    EXPECT_FALSE(Find(ridge));
  }
  // But one that sinks deeper gets held
  Put({0.1, 0, -0.05025}, {0, 0, 1e-4});
  EXPECT_TRUE(Find(ridge));
  ExpectNormals({0, 0, -1});
}

TEST_F(ContactFinderTest, TouchesRoundThings) {
  Put({0, 0, -0.06}, {0, 0, 0.03});
  EXPECT_TRUE(Find(MakeConvexShape({{0.1, 0, 1}}, 1.0)));  // a ball
  EXPECT_NEAR(hit_.time, 0.3, 1e-6);
  ASSERT_GE(contacts_.size(), 1u);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(contacts_[0].gap, 0.009, 1e-7);
  EXPECT_LT((contacts_[0].arm - Vector3d(0.1, 0, 0.05)).norm(), 1e-6);

  // A pole that lies on the ground, held at both ends of what is above it
  EXPECT_TRUE(Find(MakeConvexShape({{0.1, -9, 0.3}, {0.1, 9, 0.3}}, 0.3)));
  ASSERT_EQ(contacts_.size(), 2u);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(contacts_[0].arm.y() + contacts_[1].arm.y(), 0.0, kExact);
  EXPECT_NEAR(std::abs(contacts_[0].arm.y()), 0.2, 1e-5);
}

// However a ball turns, the ground touches it right below its middle
TEST_F(ContactFinderTest, TouchesABallRightBelowIt) {
  vehicle_ = MakeConvexShape({{0, 0, -0.501}}, 0.5);
  for (double turn : {0.0, 0.3}) {
    Go({0, 0, -0.501}, {0.5 * turn, 0, 1e-4}, {0, -turn, 0});
    EXPECT_TRUE(Find(MakeBox({-5, -5, 0}, {5, 5, 1})));
    ASSERT_EQ(contacts_.size(), 1u);
    ExpectNormals({0, 0, -1});
    EXPECT_LT((contacts_[0].arm - Vector3d(0, 0, 0.5)).norm(), kExact);
    EXPECT_NEAR(contacts_[0].gap, 0.0, kExact);
  }
}

// It turns around its long axis, and the side that comes down hits the ground
TEST_F(ContactFinderTest, HitsWithTheSideThatComesDown) {
  Put({0, 0, -0.06}, {0, 0, 0}, {0.1, 0, 0});
  EXPECT_TRUE(Find(MakeBox({-5, -5, 0}, {5, 5, 1})));
  EXPECT_NEAR(hit_.part, 0.0099 / (0.2 * std::sin(0.1)), 0.02);
  ExpectNormals({0, 0, -1});
  // The places are those from where its corners came
  EXPECT_NEAR(FindLeastGap(), 0.009, 1e-7);
  int corners = 0;
  for (const auto& contact : contacts_)
    corners += (contact.arm - Vector3d(0.2, 0.2, 0.05)).norm() < 1e-9 ||
               (contact.arm - Vector3d(-0.2, 0.2, 0.05)).norm() < 1e-9;
  EXPECT_EQ(corners, 2);
}

TEST_F(ContactFinderTest, TouchesATriangleFromBothSides) {
  const auto sheet = MakeTriangle({-5, -5, 0}, {5, -5, 0}, {0, 5, 0});
  Put({0, 0, -0.06}, {0, 0, 0.03});
  EXPECT_TRUE(Find(sheet));
  EXPECT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
  Put({0, 0, 0.06}, {0, 0, -0.03});
  EXPECT_TRUE(Find(sheet));
  EXPECT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, 1});
}

// Far away a position has only few digits. What it cannot tell apart from the
// skin belongs to the skin.
TEST_F(ContactFinderTest, KnowsHowExactAPositionIs) {
  for (double far : {0.0, 10000.0}) {
    const auto wall = MakeBox({far + 0.2015, -5, -5}, {far + 1, 5, 0});
    Put({far, 0, -1}, {1e-4, 0, 0});
    ASSERT_EQ(Find(wall), far > 0.0);
    if (far > 0.0) EXPECT_NEAR(contacts_[0].gap, 0.0, 1e-6);
    // Along the wall the digits do not matter
    const auto ground = MakeBox({far - 5, -5, 0}, {far + 5, 5, 1});
    Put({far, 0, -0.0515}, {0, 0, 1e-4});
    EXPECT_FALSE(Find(ground));
  }
}

TEST_F(ContactFinderTest, PushesOutTheShortestWay) {
  Put({0, 0, 0});
  FindInside(MakeBox({0.19, -5, -5}, {5, 5, 5}));
  ASSERT_EQ(contacts_.size(), 4u);
  ExpectNormals({-1, 0, 0});
  EXPECT_NEAR(contacts_[0].gap, -0.011, kExact);

  // The edge of a thin pole is in its bottom. It gets lifted off, not aside.
  std::vector<Vector3d> pole;
  for (double y : {-5.0, 5.0}) {
    pole.emplace_back(0, y, 0.04);
    pole.emplace_back(-0.5, y, 0.54);
    pole.emplace_back(0.5, y, 0.54);
  }
  FindInside(MakeConvexShape(pole));
  ASSERT_EQ(contacts_.size(), 2u);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(contacts_[0].gap, -0.011, kExact);
}

// A floor can be so thin that the way down is shorter. But whoever reaches well
// over it belongs on it.
TEST_F(ContactFinderTest, LiftsWhoeverWasPutIntoAFloor) {
  const Vector3d a(-9, -9, 0), b(9, -9, 0), c(0, 9, 0);
  int number = 0;
  for (const auto& floor : {MakeTriangle(a, b, c), MakeTriangle(b, a, c),
                            MakeBox({-9, -9, 0}, {9, 9, 0.01})}) {
    SCOPED_TRACE(++number);
    for (double depth : {-0.03, 0.0, 0.02}) {
      SCOPED_TRACE(depth);
      Put({0, 0, depth});
      FindInside(floor);
      ASSERT_EQ(contacts_.size(), 4u);
      ExpectNormals({0, 0, -1});
      EXPECT_NEAR(contacts_[0].gap, -0.051 - depth, kExact);
    }
    // Not if only its top is in something above it
    Put({0, 0, 0.04});
    FindInside(floor);
    ASSERT_EQ(contacts_.size(), 4u);
    ExpectNormals({0, 0, 1});
  }

  // The edge of a triangle that lies flat does not push it aside, but a wall
  // does
  const auto edge = MakeTriangle({0.19, -9, 0}, {0.19, 9, 0}, {9, 0, 0});
  Put({0, 0, 0.02});
  FindInside(edge);
  ASSERT_FALSE(contacts_.empty());
  ExpectNormals({0, 0, -1});
  FindInside(MakeTriangle({0.19, -9, 9}, {0.19, 9, 9}, {0.19, 0, -9}));
  ASSERT_FALSE(contacts_.empty());
  ExpectNormals({-1, 0, 0});
}

TEST_F(ContactFinderTest, LetsGoWhoeverWasPutDeepInside) {
  const auto house = MakeBox({-5, -5, -5}, {5, 5, 5});
  Put({0, 0, 0}, {0.003, 0, 0});
  FindInside(house);
  EXPECT_TRUE(contacts_.empty());
  Put({0, 0, -4.9});
  FindInside(house);
  EXPECT_TRUE(contacts_.empty());
  Put({4.9, 0, 0});  // it looks out at the side
  FindInside(house);
  EXPECT_TRUE(contacts_.empty());

  // But one that looks out at the top is lifted
  Put({0, 0, -4.98});
  FindInside(house);
  ASSERT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(contacts_[0].gap, -0.071, kExact);

  // And the ground lifts everybody
  Put({4.9, 0, 0}, {0.003, 0, 0});
  FindInside(house, true);
  ASSERT_GE(contacts_.size(), 4u);
  ExpectNormals({0, 0, -1});
}

// Whenever the way of the vehicle leads into an obstacle, there must be a
// contact that forbids it. And whenever it stays away there must be none. (This
// is without a turn. In a turn the contacts have to be looked for again.)
TEST_F(ContactFinderTest, FindsEverythingThatIsInTheWay) {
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
    Put(center, point(0.045) - center * 0.075);  // mostly towards it
    Separation separation;
    if (!FindSeparation(vehicle_, obstacle, Vector3d::UnitX(), &separation) ||
        separation.gap < obstacle.radius + 0.0001) {
      continue;
    }

    // How close do they come?
    double least = separation.gap;
    ConvexShape later = vehicle_;
    for (int part = 0; part < 20; ++part) {
      for (auto& corner : later.points) corner += way_ / 20;
      if (!FindSeparation(later, obstacle, separation.normal, &separation))
        separation.gap = 0.0;
      least = std::min(least, separation.gap - obstacle.radius);
    }

    const bool is_found = Find(obstacle);
    if (least > 0.0011 + way_.norm() / 40) {
      ++misses;
      EXPECT_FALSE(is_found) << i;
    } else if (least <= 0.0) {
      ++hits;
      EXPECT_TRUE(is_found) << i;
      EXPECT_TRUE(std::any_of(contacts_.begin(), contacts_.end(),
                              [&](const Contact& contact) {
                                return contact.gap < -contact.normal.dot(way_);
                              }))
          << i;
    }
  }
  EXPECT_GT(hits, 1000);
  EXPECT_GT(misses, 5000);
}

}  // namespace projectairsim
}  // namespace microsoft
