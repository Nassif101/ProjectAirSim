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
constexpr double kExact = 2e-7;  // a position has only seven digits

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
    speed_ = way / kStep;
    spin_ = turn / kStep;
    range_ = way.norm() + 2.0 * turn.norm() + 1e-4;
  }

  // Turned about y. If the angle is positive, its front goes up.
  static Vector3d Tilted(const Vector3d& point, double angle) {
    return Eigen::AngleAxisd(angle, Vector3d::UnitY()) * point;
  }

  void PutTilted(const Vector3d& center, double angle) {
    Put(Vector3d::Zero());
    std::vector<Vector3d> points;
    for (const Vector3d& point : vehicle_.points)
      points.push_back(center + Tilted(point, angle));
    vehicle_ = MakeConvexShape(points);
    center_ = center;
  }

  // It turns about y around this place, which slides some way
  void RollOver(const Vector3d& place, double angle,
                const Vector3d& slide = Vector3d::Zero()) {
    const Vector3d arm = place - center_;
    Go(center_, arm - Tilted(arm, angle) + slide, {0, angle, 0});
  }

  bool Find(const ConvexShape& obstacle, bool is_held = false) {
    contacts_.clear();
    const ContactFinder finder(vehicle_, motion_, center_, speed_, spin_,
                               range_, kStep, gets_out_);
    Separation at_start;
    EXPECT_TRUE(
        FindSeparation(vehicle_, obstacle, Vector3d::UnitX(), &at_start));
    if (!finder.FindHit(obstacle, at_start, is_held, &hit_)) return false;
    finder.AddContacts(obstacle, hit_, &contacts_);
    return true;
  }

  void FindInside(const ConvexShape& obstacle, bool is_ground = false,
                  bool is_way_down_free = true) {
    contacts_.clear();
    const auto way =
        FindWayOut(vehicle_, obstacle, is_ground, is_way_down_free);
    if (!way) return;
    ContactFinder(vehicle_, motion_, center_, speed_, spin_, range_, kStep,
                  gets_out_)
        .AddContactsOnWayOut(obstacle, way->direction, &contacts_);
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
  Vector3d speed_, spin_;  // it has moved like this before too
  bool gets_out_ = false;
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

  // Gravity alone does not bring anybody down that much in a step
  Put({0, 0, -0.051}, {0, 0, 1e-3});
  EXPECT_TRUE(Find(MakeBox({-5, -5, 0}, {5, 5, 1})));
  EXPECT_FALSE(hit_.is_resting);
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
  EXPECT_NEAR(FindLeastGap(), 0.449, kExact);
  // It comes into the skin, but not through it
  Put({0, 0, -0.0515}, {0, 0, 6e-4});
  EXPECT_TRUE(Find(ground));
  EXPECT_NEAR(hit_.time, 0.5 / 0.6, 1e-5);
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

  // Its back gets over the side in the next step, but not in this one
  Put({0, 0, -0.051}, {0.06, 0, 1e-4});
  EXPECT_TRUE(Find(MakeBox({-0.1, -5, 0}, {5, 5, 1})));
  ASSERT_GE(contacts_.size(), 4u);
  for (const auto& contact : contacts_) EXPECT_GT(contact.arm.x(), -0.161);
}

// One of its corners passes the corner of a table and never is over it
TEST_F(ContactFinderTest, StandsOnlyOnWhatIsBelowIt) {
  Put({-0.17, 0.18, -0.052}, {-0.05, 0.05, 0.01});
  EXPECT_TRUE(Find(MakeBox({-5, -5, 0}, {0, 0, 1})));
  ASSERT_GE(contacts_.size(), 3u);
  ExpectNormals({0, 0, -1});
  for (const auto& contact : contacts_) EXPECT_LT(contact.arm.x(), 0.181);
}

// It stands on its front edge, right over the joint of two tiles
TEST_F(ContactFinderTest, StandsOnBothSidesOfAJoint) {
  PutTilted(Vector3d(0, 0, -0.001) - Tilted({0.2, 0, 0.05}, -0.1), -0.1);
  Go(center_, {0, 0, 1e-4});
  for (double x : {-5.0, 0.0}) {
    SCOPED_TRACE(x);
    EXPECT_TRUE(Find(MakeBox({x, -5, 0}, {x + 5.0, 5, 1})));
    EXPECT_TRUE(hit_.is_resting);
    EXPECT_NEAR(hit_.time, 0.0, 1e-5);
    ExpectNormals({0, 0, -1});
  }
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
  EXPECT_NEAR(hit_.time, 0.1 / 1.5, 1e-5);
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

// Whoever rolls from an edge onto the side next to it is still in the thinner
// skin of the edge. Every lift there would keep it rocking for ever.
TEST_F(ContactFinderTest, LiftsNobodyWhoRollsOverASide) {
  const auto floor = MakeBox({-5, -5, 0}, {5, 5, 1});
  const Vector3d place(0.2, 0, -0.00025);
  PutTilted(place - Tilted({0.2, 0, 0.05}, -0.1), -0.1);
  for (double turn : {-1e-3, 1e-3}) {
    SCOPED_TRACE(turn);
    RollOver(place, turn);
    ASSERT_TRUE(Find(floor));
    EXPECT_NEAR(FindLeastGap(), -kAllowedDepth, 1e-7);
  }
  RollOver(place, 0.0);
  ASSERT_TRUE(Find(floor));
  EXPECT_NEAR(FindLeastGap(), -kAllowedDepth, 1e-7) << "It stands";
  RollOver(place, 0.0, {0, 0, 2e-4});
  ASSERT_TRUE(Find(floor));
  EXPECT_NEAR(FindLeastGap(), -kAllowedDepth, 1e-7) << "It comes down";
  // Whoever has just been in the floor is not where it belongs yet
  gets_out_ = true;
  ASSERT_TRUE(Find(floor));
  EXPECT_NEAR(FindLeastGap(), 0.00025 - kSkin, 1e-8);
}

// There may be the edge of the next triangle ahead
TEST_F(ContactFinderTest, LiftsWhoeverSlidesALittle) {
  const auto floor = MakeBox({-5, -5, 0}, {5, 5, 1});
  Put({0, 0, -0.05025}, {1e-4, 0, 0});
  ASSERT_TRUE(Find(floor));
  const double lift = kRecovery * (-FindLeastGap() - kAllowedDepth);
  EXPECT_NEAR(lift, 1e-5, 1e-8) << "Friction should take more energy";
  Put({0, 0, -0.05025}, {1e-2, 0, 0});
  ASSERT_TRUE(Find(floor));
  EXPECT_NEAR(FindLeastGap(), 0.00025 - kSkin, 1e-8);
}

TEST_F(ContactFinderTest, FeelsAnEdgeOverWhichItRolls) {
  const auto step = MakeBox({-5, -5, 0}, {0, 5, 1});
  const Vector3d edge(0, 0, 0);
  constexpr double kRoom = 0.00045;
  PutTilted(Tilted({0, 0, -0.05 - kRoom}, -0.2), -0.2);
  for (double turn : {-1e-3, 0.0, 1e-3}) {
    SCOPED_TRACE(turn);
    RollOver(edge, turn);
    ASSERT_TRUE(Find(step));
    EXPECT_NEAR(FindLeastGap(), kRoom - kEdgeSkin, 1e-6);
  }
  RollOver(edge, 0.0, {1e-4, 0, 1e-5});
  EXPECT_FALSE(Find(step)) << "It slides";
}

// Whoever has just got out of something can be this close to something else,
// and must be able to turn there
TEST_F(ContactFinderTest, LeavesALittleRoomWhereItIsVeryClose) {
  const auto ground = MakeBox({-5, -5, 0}, {5, 5, 1});
  for (double room : {8e-5, 5e-6}) {
    SCOPED_TRACE(room);
    Put({0, 0, -0.05 - room}, {0, 0, 0.45 * room});
    EXPECT_FALSE(Find(ground, true));
    Put({0, 0, -0.05 - room}, {0, 0, 0.55 * room});
    EXPECT_TRUE(Find(ground, true)) << "It could get in, bit by bit";
  }
  Put({0, 0, -0.05 - 1e-6}, {0, 0, 1e-7});
  EXPECT_TRUE(Find(ground, true)) << "It is as close as anybody may get";
  Put({0, 0, -0.05 - 5e-7}, {1e-4, 0, 0});
  EXPECT_FALSE(Find(ground, true)) << "Even here it can slide";
}

// Its front edge is this close to a ridge that runs ahead
TEST_F(ContactFinderTest, KnowsThePlaceHoweverCloseItIs) {
  std::vector<Vector3d> roof;
  for (double x : {2.0, 4.0}) {
    roof.emplace_back(x, 0, 0);
    roof.emplace_back(x, -1, 1);
    roof.emplace_back(x, 1, 1);
  }
  const Vector3d place(3, 0, -1.5e-9);
  PutTilted(place - Tilted({0.2, 0, 0.05}, -0.1), -0.1);
  Go(center_, {0, 0, 1e-6});
  EXPECT_TRUE(Find(MakeConvexShape(roof)));
  ASSERT_EQ(contacts_.size(), 1u);
  EXPECT_LT((contacts_[0].arm - (place - center_)).norm(), 1e-6);
}

// The direction to the edge of a side can be so close to that of the side that
// it counts as the one in this step and as the other in the next
TEST_F(ContactFinderTest, HoldsWhoeverStandsOnASideThatLooksLikeAnEdge) {
  const auto step = MakeBox({-5, -5, 0}, {0, 5, 1});
  constexpr double kRoom = 0.00065;
  for (double tilt : {-0.002, -0.004}) {
    SCOPED_TRACE(tilt);
    PutTilted(Tilted({0, 0, -0.05 - kRoom}, tilt), tilt);
    RollOver({0, 0, 0}, 0.0);
    ASSERT_TRUE(Find(step));
    EXPECT_EQ(hit_.side, nullptr);
    EXPECT_NEAR(FindLeastGap(), -kAllowedDepth, 1e-6);
    RollOver({0, 0, 0}, 0.0, {1e-4, 0, 1e-5});
    EXPECT_FALSE(Find(step)) << "It slides";
  }
  PutTilted(Tilted({0, 0, -0.05 - kRoom}, -0.006), -0.006);
  RollOver({0, 0, 0}, 0.0);
  EXPECT_FALSE(Find(step)) << "This is an edge";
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

// One end of a beam is higher than the other, but it hits both in this step
TEST_F(ContactFinderTest, HitsBothEndsOfABeam) {
  std::vector<Vector3d> beam;
  for (double y : {-0.1, 0.1}) {
    const double z = 0.0025 + 0.025 * y;
    beam.emplace_back(0, y, z);
    beam.emplace_back(-0.1, y, z + 0.1);
    beam.emplace_back(0.1, y, z + 0.1);
  }
  Put({0, 0, -0.06}, {0, 0, 0.03});
  EXPECT_TRUE(Find(MakeConvexShape(beam)));
  ASSERT_EQ(contacts_.size(), 2u);
  ExpectNormals({0, 0, -1});
  EXPECT_NEAR(contacts_[0].arm.y() + contacts_[1].arm.y(), 0.0, kExact);
  EXPECT_NEAR(contacts_[0].gap + contacts_[1].gap, 0.025 - 2 * kEdgeSkin,
              kExact);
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

// Far away a position has only few digits. The skin is thicker by the last one,
// and what a position cannot tell apart from it belongs to it.
TEST_F(ContactFinderTest, KnowsHowExactAPositionIs) {
  for (double far : {0.0, 10000.0}) {
    const auto wall = MakeBox({far + 0.2025, -5, -5}, {far + 1, 5, 0});
    Put({far, 0, -1}, {1e-4, 0, 0});
    ASSERT_EQ(Find(wall), far > 0.0);
    if (far > 0.0) EXPECT_NEAR(contacts_[0].gap, 0.0, kExact);
    const double digit = far > 0.0 ? std::ldexp(1.0, -10) : 0.0;
    ASSERT_TRUE(Find(MakeBox({far + 0.2008, -5, -5}, {far + 1, 5, 0})));
    EXPECT_NEAR(contacts_[0].gap, 0.0008 - kSkin - digit, kExact);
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

  // Nor does the tip of a steep triangle push it aside
  FindInside(MakeTriangle({0, 0, 0.04}, {0.5, -1, 0.9}, {0.5, 1, 0.9}));
  ASSERT_EQ(contacts_.size(), 1u);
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

// It looks out at both sides of a ridge
TEST_F(ContactFinderTest, LiftsToTheSideOfARoofOnWhichItIs) {
  std::vector<Vector3d> roof;
  for (double y : {-5.0, 5.0}) {
    roof.emplace_back(0, y, 0);
    for (double x : {-6.0, 6.0}) {
      roof.emplace_back(x, y, 2);
      roof.emplace_back(x, y, 5);
    }
  }
  for (double x : {-0.1, 0.1}) {
    SCOPED_TRACE(x);
    Put({x, 0, 0.04});
    FindInside(MakeConvexShape(roof));
    ASSERT_FALSE(contacts_.empty());
    ExpectNormals(Vector3d(x > 0.0 ? 1 : -1, 0, -3).normalized());
  }
}

// Where a triangle ends, the next one of the wall begins
TEST_F(ContactFinderTest, PushesNobodyAlongATriangle) {
  Put({0, 0, 0});
  FindInside(
      MakeTriangle({0.17, -0.199, -1}, {0.17, -0.199, 1}, {0.17, -5, 0}));
  ASSERT_FALSE(contacts_.empty());
  ExpectNormals({-1, 0, 0});
  EXPECT_NEAR(contacts_[0].gap, -0.031, kExact);
}

// There is no room between the ground and a pad that lies on it
TEST_F(ContactFinderTest, PushesNobodyDownWhereTheWayIsNotFree) {
  Put({0, 0, 0.02});
  const auto thick = MakeBox({-1, -1, -0.1}, {1, 1, 0});
  FindInside(thick);
  ASSERT_EQ(contacts_.size(), 4u);
  ExpectNormals({0, 0, 1});
  FindInside(thick, false, false);
  EXPECT_TRUE(contacts_.empty());

  // Here it looks out at the top, but it is squeezed below it
  FindInside(MakeBox({-1, -1, -0.02}, {1, 1, 0}), false, false);
  EXPECT_TRUE(contacts_.empty());

  // To the side it can still go
  FindInside(MakeBox({0.19, -5, -5}, {5, 5, 5}), false, false);
  ASSERT_EQ(contacts_.size(), 4u);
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
