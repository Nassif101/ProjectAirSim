// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <atomic>
#include <limits>
#include <random>
#include <thread>
#include <vector>

#include "box_tree.hpp"
#include "gtest/gtest.h"
#include "obstacles.hpp"

namespace microsoft {
namespace projectairsim {
namespace {

using Eigen::AlignedBox3d;
using Eigen::Vector3d;

std::vector<Vector3d> BoxCorners(const Vector3d& low, const Vector3d& high) {
  std::vector<Vector3d> corners;
  for (double x : {low.x(), high.x()})
    for (double y : {low.y(), high.y()})
      for (double z : {low.z(), high.z()}) corners.emplace_back(x, y, z);
  return corners;
}

Vector3d RandomPoint(std::mt19937* random, double size) {
  std::uniform_real_distribution<double> number(-size, size);
  const double x = number(*random), y = number(*random);
  return Vector3d(x, y, number(*random));
}

AlignedBox3d RandomBox(std::mt19937* random, double range, double size) {
  const Vector3d center = RandomPoint(random, range);
  const Vector3d half = RandomPoint(random, size).cwiseAbs();
  return AlignedBox3d(center - half, center + half);
}

std::vector<int> Numbers(const std::vector<ObstaclePiece>& pieces) {
  std::vector<int> numbers;
  for (const auto& piece : pieces) numbers.push_back(piece.obstacle);
  return numbers;
}

}  // namespace

TEST(BoxTree, FindsTheSameAsLookingAtAll) {
  std::mt19937 random{1};
  for (int count : {0, 1, 2, 5, 100, 3000}) {
    std::vector<AlignedBox3d> boxes;
    for (int i = 0; i < count; ++i)
      boxes.push_back(RandomBox(&random, 10.0, i % 50 == 0 ? 8.0 : 0.5));
    const BoxTree tree(boxes);
    for (int i = 0; i < 200; ++i) {
      const AlignedBox3d region = RandomBox(&random, 11.0, 2.0);
      std::vector<int> all;
      for (int k = 0; k < count; ++k)
        if (region.intersects(boxes[k])) all.push_back(k);
      EXPECT_EQ(tree.Find(region), all);
    }
  }
}

TEST(BoxTree, CanHaveEqualBoxes) {
  const AlignedBox3d box(Vector3d(0, 0, 0), Vector3d(1, 1, 1));
  const BoxTree tree(std::vector<AlignedBox3d>(1000, box));
  EXPECT_EQ(tree.Find(box).size(), 1000u);
  EXPECT_TRUE(
      tree.Find(AlignedBox3d(Vector3d(2, 0, 0), Vector3d(3, 1, 1))).empty());
}

TEST(Obstacles, FindsWhatIsNear) {
  Obstacles obstacles;
  const int house = obstacles.Add("House", BoxCorners({0, 0, -5}, {9, 9, 0}));
  const int ball = obstacles.Add("Ball", {{20, 0, -1}}, 1.0);
  const int pole = obstacles.Add("Pole", {{30, 0, 0}, {30, 0, -9}}, 0.1);

  auto near = obstacles.Find({Vector3d(8, 8, -1), Vector3d(10, 10, 0)});
  ASSERT_EQ(Numbers(near), std::vector<int>{house});
  EXPECT_EQ(near[0].shape.faces.size(), 6u);
  EXPECT_EQ(obstacles.GetName(house), "House");

  // The radius belongs to it
  near = obstacles.Find({Vector3d(18, 0, -1), Vector3d(19.1, 1, 0)});
  ASSERT_EQ(Numbers(near), std::vector<int>{ball});
  EXPECT_EQ(near[0].shape.radius, 1.0);

  near = obstacles.Find({Vector3d(-99, -99, -99), Vector3d(99, 99, 99)});
  EXPECT_EQ(Numbers(near), (std::vector<int>{house, ball, pole}));
  EXPECT_TRUE(
      obstacles.Find({Vector3d(9.1, 0, -1), Vector3d(18, 1, 0)}).empty());
}

TEST(Obstacles, CanBeRemoved) {
  Obstacles obstacles;
  const AlignedBox3d all(Vector3d(-9, -9, -9), Vector3d(9, 9, 9));
  int version = obstacles.GetVersion();
  const auto has_changed = [&]() {
    const int before = version;
    version = obstacles.GetVersion();
    return version != before;
  };
  EXPECT_FALSE(has_changed());
  const int first = obstacles.Add("First", {{0, 0, 0}}, 1.0);
  EXPECT_TRUE(has_changed());
  const int second = obstacles.Add("Second", {{1, 0, 0}}, 1.0);
  EXPECT_EQ(Numbers(obstacles.Find(all)), (std::vector<int>{first, second}));
  EXPECT_TRUE(has_changed());
  EXPECT_FALSE(has_changed());

  obstacles.Remove(first);
  EXPECT_TRUE(has_changed());
  EXPECT_EQ(Numbers(obstacles.Find(all)), std::vector<int>{second});
  EXPECT_EQ(obstacles.GetName(first), "");

  // A number never comes back, so nothing is mistaken for something else
  EXPECT_NE(obstacles.Add("Third", {{2, 0, 0}}, 1.0), first);

  has_changed();
  obstacles.Remove(first);
  obstacles.Remove(-1);
  EXPECT_FALSE(has_changed());

  obstacles.Clear();
  EXPECT_TRUE(has_changed());
  EXPECT_TRUE(obstacles.Find(all).empty());
}

TEST(Obstacles, PlacesAMeshSeveralTimes) {
  std::mt19937 random{1};
  std::vector<Vector3d> points;
  std::vector<int> triangles;
  for (int i = 0; i < 1000; ++i) {
    const Vector3d corner = RandomPoint(&random, 1.0);
    for (int k = 0; k < 3; ++k) {
      triangles.push_back(static_cast<int>(points.size()));
      points.push_back(corner + RandomPoint(&random, i % 20 ? 0.1 : 1.0));
    }
  }
  std::vector<Eigen::Affine3d> places(3, Eigen::Affine3d::Identity());
  places[1].translate(Vector3d(1, 2, -1));
  places[1].rotate(Eigen::AngleAxisd(1.0, Vector3d(1, 2, 3).normalized()));
  places[1].scale(Vector3d(1, -2, 0.5));   // mirrored
  places[2].scale(Vector3d(1.5, 2, 0.0));  // flat
  Obstacles obstacles;
  const int mesh = obstacles.AddMesh(points, triangles);
  std::vector<int> numbers;
  for (const auto& place : places)
    numbers.push_back(obstacles.Place("Mesh", mesh, place));

  int count = 0;
  for (int i = 0; i < 100; ++i) {
    const AlignedBox3d region = RandomBox(&random, 2.0, 0.5);
    const auto region_shape =
        MakeConvexShape(BoxCorners(region.min(), region.max()));
    const auto found = obstacles.Find(region);
    size_t next = 0;
    for (size_t k = 0; k < places.size(); ++k)
      for (int part = 0; part < 1000; ++part) {
        std::vector<Vector3d> corners;
        for (int c = 0; c < 3; ++c)
          corners.push_back(places[k] * points[triangles[3 * part + c]]);
        const bool is_next = next < found.size() &&
                             found[next].obstacle == numbers[k] &&
                             found[next].part == part;
        Separation separation;
        if (!FindSeparation(MakeConvexShape(corners), region_shape,
                            Vector3d::UnitX(), &separation)) {
          EXPECT_TRUE(is_next);
          ++count;
        }
        if (is_next) {
          EXPECT_EQ(found[next].shape.points, corners);
          EXPECT_EQ(found[next].shape.faces.size(), 2u);
          ++next;
        }
      }
    EXPECT_EQ(next, found.size());
  }
  EXPECT_GT(count, 500);
}

// So that their corners don't take away the digits that a contact needs
TEST(Obstacles, ReturnsOnlyThePartNearbyOfHugeOnes) {
  Obstacles obstacles;
  obstacles.Add("Ground", BoxCorners({-2e4, -2e4, -1}, {2e4, 2e4, 9}));
  const int mesh = obstacles.AddMesh(
      {{-2e4, -2e4, -2}, {2e4, -2e4, -2}, {0, 2e4, -2}}, {0, 1, 2});
  obstacles.Place("Triangle", mesh, Eigen::Affine3d::Identity());

  const Vector3d center(1000, 2000, -1), half(2, 2, 2);
  const auto near = obstacles.Find({center - half, center + half});
  ASSERT_EQ(near.size(), 2u);
  for (const auto& piece : near) {
    for (const Vector3d& side : {Vector3d(1, 0, 0), Vector3d(0, 1, 0)}) {
      // Its edges must not be where the vehicle can be
      const double low = piece.shape.FindLowest(side) - side.dot(center);
      const double high = piece.shape.FindHighest(side) - side.dot(center);
      EXPECT_LT(low, -3.0);
      EXPECT_GT(low, -50.0);
      EXPECT_GT(high, 3.0);
      EXPECT_LT(high, 50.0);
    }
  }
  EXPECT_NEAR(near[0].shape.FindLowest(Vector3d::UnitZ()), -1, 1e-9);
  EXPECT_NEAR(near[1].shape.FindLowest(Vector3d::UnitZ()), -2, 1e-9);
  EXPECT_NEAR(near[1].shape.FindHighest(Vector3d::UnitZ()), -2, 1e-9);
}

TEST(Obstacles, TellsWhatLiesBelow) {
  Obstacles obstacles;
  EXPECT_TRUE(obstacles.IsEmpty());
  Ground ground;
  EXPECT_FALSE(obstacles.FindGround({0, 0, 0}, &ground));

  obstacles.Add("Floor", BoxCorners({-9000, -9000, 0}, {9000, 9000, 9}));
  obstacles.Add("Table", BoxCorners({-1, -1, -1}, {1, 1, -0.9}));
  obstacles.Add("Ball", {Vector3d(5, 0, -2)}, 0.5);
  // A roof that rises by one metre per metre to the north
  const int roof = obstacles.AddMesh(
      {{0, 0, 0}, {4, 0, -4}, {4, 4, -4}, {0, 4, 0}}, {0, 1, 2, 0, 2, 3});
  obstacles.Place("Roof", roof,
                  Eigen::Affine3d(Eigen::Translation3d(-20, 0, -3)));
  EXPECT_FALSE(obstacles.IsEmpty());

  const Vector3d up(0, 0, -1);
  const auto check = [&](const Vector3d& place, double depth,
                         const Vector3d& normal) {
    SCOPED_TRACE(place.transpose());
    ASSERT_TRUE(obstacles.FindGround(place, &ground));
    EXPECT_NEAR(ground.depth, depth, 1e-6);
    EXPECT_LT((ground.normal - normal).norm(), 1e-3);
  };
  check({0, 0, -9}, 8.0, up);     // on the table
  check({0, 0, -0.5}, 0.5, up);   // under it
  check({1.01, 0, -9}, 9.0, up);  // beside it
  check({100, 100, -5000}, 5000, up);
  check({5, 0, -9}, 6.5, up);
  const double half = std::sqrt(0.5);
  check({5.5 - 0.5 * (1 - half), 0, -9}, 7 - 0.5 * half, {half, 0, -half});
  for (double x : {0.5, 1.0, 3.9})
    for (double y : {0.1, 2.0, 3.9})
      check({x - 20, y, -9}, 6 - x, {-half, 0, -half});
  EXPECT_FALSE(obstacles.FindGround({0, 0, 1}, &ground)) << "Inside the floor";
}

TEST(Obstacles, RefusesWhatMakesNoSense) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  Obstacles obstacles;
  EXPECT_LT(obstacles.Add("Nothing", {}), 0);
  EXPECT_LT(obstacles.Add("Nowhere", {{0, nan, 0}}, 1.0), 0);
  EXPECT_LT(obstacles.Add("Negative", {{0, 0, 0}}, -1.0), 0);
  EXPECT_LT(obstacles.AddMesh({{0, 0, 0}, {1, 0, 0}}, {0, 1, 2}), 0);
  EXPECT_LT(obstacles.AddMesh({{0, 0, 0}, {1, 0, 0}, {0, nan, 0}}, {0, 1, 2}),
            0);
  EXPECT_LT(obstacles.Place("Unknown", 7, Eigen::Affine3d::Identity()), 0);
  EXPECT_LT(obstacles.Place("Unknown", -1, Eigen::Affine3d::Identity()), 0);
  EXPECT_TRUE(
      obstacles.Find({Vector3d(-9, -9, -9), Vector3d(9, 9, 9)}).empty());
}

// The game engine changes them while the simulator looks for contacts
TEST(Obstacles, CanChangeWhileSomebodyReads) {
  Obstacles obstacles;
  const int mesh =
      obstacles.AddMesh({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {0, 1, 2});
  std::atomic<bool> stop{false};
  std::thread engine([&]() {
    std::vector<int> numbers;
    for (int i = 0; !stop; ++i) {
      numbers.push_back(
          i % 2 ? obstacles.Add("Box", BoxCorners({0, 0, 0}, {1, 1, 1}))
                : obstacles.Place("Mesh", mesh, Eigen::Affine3d::Identity()));
      if (numbers.size() > 50) {
        for (int number : numbers) obstacles.Remove(number);
        numbers.clear();
      }
    }
  });
  size_t most = 0;
  for (int i = 0; i < 3000; ++i) {
    const auto near = obstacles.Find({Vector3d(0, 0, 0), Vector3d(1, 1, 1)});
    most = std::max(most, near.size());
    for (const auto& piece : near) {
      ASSERT_FALSE(piece.shape.points.empty());
      obstacles.GetName(piece.obstacle);
    }
  }
  stop = true;
  engine.join();
  EXPECT_GT(most, 0u);
  EXPECT_LE(most, 51u);
}

}  // namespace projectairsim
}  // namespace microsoft
