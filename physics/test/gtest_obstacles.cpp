// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <ctime>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <random>
#include <string>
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

// Hills with some heights that are missing and some cells that are holes
HeightField MakeHills(std::mt19937* random, int count_x, int count_y) {
  std::uniform_real_distribution<float> number(0.0f, 1.0f);
  HeightField field;
  field.place = Eigen::Vector2d(-3.25, 7.125);
  field.step = Eigen::Vector2d(0.75, 0.25);  // no digits get lost
  field.count_x = count_x;
  field.count_y = count_y;
  for (int i = 0; i < count_x * count_y; ++i) {
    field.depths.push_back(number(*random) < 0.02f ? NAN : number(*random));
  }
  for (int i = 0; i < (count_x - 1) * (count_y - 1); ++i)
    field.holes.push_back(number(*random) < 0.05f);
  return field;
}

Vector3d GetPlace(const HeightField& field, int x, int y) {
  return Vector3d(field.place.x() + x * field.step.x(),
                  field.place.y() + y * field.step.y(),
                  field.depths[x * field.count_y + y]);
}

bool IsHole(const HeightField& field, int x, int y) {
  return (!field.holes.empty() && field.holes[x * (field.count_y - 1) + y]) ||
         std::isnan(field.depths[x * field.count_y + y]) ||
         std::isnan(field.depths[x * field.count_y + y + 1]) ||
         std::isnan(field.depths[(x + 1) * field.count_y + y]) ||
         std::isnan(field.depths[(x + 1) * field.count_y + y + 1]);
}

// Some of them end exactly where cells do
std::vector<AlignedBox3d> MakeRegions(std::mt19937* random,
                                      const HeightField& field) {
  std::vector<AlignedBox3d> regions;
  Vector3d center = GetPlace(field, field.count_x / 2, field.count_y / 2);
  center.z() = 0.5;
  for (int i = 0; i < 300; ++i) {
    AlignedBox3d region = RandomBox(random, i % 2 ? 1.0 : 12.0, 1.5);
    region.translate(center);
    if (i % 3 == 0) region.min().head<2>() = GetPlace(field, 9, 8).head<2>();
    if (i % 5 == 0) region.max().head<2>() = GetPlace(field, 11, 9).head<2>();
    if (i % 7 == 0) region.max().z() = region.min().z();
    if (!region.isEmpty()) regions.push_back(region);
  }
  return regions;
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

// Vehicles ask it in many steps, and a city has a lot of triangles
TEST(BoxTree, DoesNotLookAtAllBoxes) {
  std::vector<AlignedBox3d> boxes;
  for (int i = 0; i < 400; ++i) {
    for (int k = 0; k < 400; ++k)
      boxes.emplace_back(Vector3d(i, k, 0), Vector3d(i + 1, k + 1, 1));
  }
  const BoxTree tree(boxes);
  const std::clock_t start = std::clock();
  for (int i = 0; i < 2000; ++i) {
    const Vector3d place(0.17 * i + 0.5, 200.5, 0.5);
    ASSERT_FALSE(tree.Find(AlignedBox3d(place, place)).empty());
  }
  EXPECT_LT(static_cast<double>(std::clock() - start) / CLOCKS_PER_SEC, 0.1);
}

TEST(Obstacles, FindsWhatIsNear) {
  Obstacles obstacles;
  const int house = obstacles.Add("House", BoxCorners({0, 0, -5}, {9, 9, 0}));
  const int ball = obstacles.Add("Ball", {{20, 0, -1}}, 1.0);
  const int pole = obstacles.Add("Pole", {{30, 0, 0}, {30, 0, -9}}, 0.1);

  auto near = obstacles.Find({Vector3d(8, 8, -1), Vector3d(10, 10, 0)});
  ASSERT_EQ(Numbers(near), std::vector<int>{house});
  EXPECT_EQ(near[0].GetShape().faces.size(), 6u);
  EXPECT_EQ(obstacles.GetName(house), "House");

  // The radius belongs to it
  near = obstacles.Find({Vector3d(18, 0, -1), Vector3d(19.1, 1, 0)});
  ASSERT_EQ(Numbers(near), std::vector<int>{ball});
  EXPECT_EQ(near[0].GetShape().radius, 1.0);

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

TEST(Obstacles, KeepAMeshUntilItsLastUserGoes) {
  Obstacles obstacles;
  const AlignedBox3d all(Vector3d(-9, -9, -9), Vector3d(9, 9, 9));
  const auto place = Eigen::Affine3d::Identity();
  const int mesh =
      obstacles.AddMesh({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {0, 1, 2});
  const int first = obstacles.Place("First", mesh, place);
  const int second = obstacles.Place("Second", mesh, place);
  Eigen::Affine3d nowhere = place;
  nowhere.translation().x() = NAN;
  EXPECT_LT(obstacles.Place("Nowhere", mesh, nowhere), 0);
  obstacles.Remove(first);
  obstacles.Remove(first);
  EXPECT_EQ(Numbers(obstacles.Find(all)), std::vector<int>{second});
  const int third = obstacles.Place("Third", mesh, place);
  obstacles.Remove(second);
  EXPECT_EQ(Numbers(obstacles.Find(all)), std::vector<int>{third});
  obstacles.Remove(third);
  EXPECT_LT(obstacles.Place("Fourth", mesh, place), 0);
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
  EXPECT_EQ(obstacles.GetName(numbers[1]), "Mesh");

  int count = 0;
  for (int i = 0; i < 100; ++i) {
    const AlignedBox3d region = RandomBox(&random, 2.0, 0.5);
    const auto region_shape =
        MakeConvexShape(BoxCorners(region.min(), region.max()));
    auto found = obstacles.Find(region);
    std::stable_sort(found.begin(), found.end(),
                     [](const ObstaclePiece& a, const ObstaclePiece& b) {
                       return a.obstacle < b.obstacle;
                     });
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
          EXPECT_EQ(found[next].GetShape().points, corners);
          EXPECT_EQ(found[next].GetShape().faces.size(), 2u);
          ++next;
        }
      }
    EXPECT_EQ(next, found.size());
  }
  EXPECT_GT(count, 500);
}

// A height field has the same triangles as a mesh, but without a list of them
TEST(Obstacles, HaveTheSameTrianglesForHeightsAsForAMesh) {
  std::mt19937 random{1};
  const HeightField field = MakeHills(&random, 40, 60);
  std::vector<Vector3d> points;
  std::vector<int> triangles, parts;
  for (int x = 0; x < 39; ++x)
    for (int y = 0; y < 59; ++y) {
      if (IsHole(field, x, y)) continue;
      const int first = static_cast<int>(points.size());
      points.push_back(GetPlace(field, x, y));
      points.push_back(GetPlace(field, x, y + 1));
      points.push_back(GetPlace(field, x + 1, y + 1));
      points.push_back(GetPlace(field, x + 1, y));
      for (int corner : {0, 1, 2, 0, 2, 3}) triangles.push_back(first + corner);
      for (int k : {0, 1}) parts.push_back(2 * (59 * x + y) + k);
    }
  Obstacles heights, meshes;
  const int number = heights.AddHeightField("Hills", field);
  ASSERT_GE(number, 0);
  meshes.Place("Hills", meshes.AddMesh(points, triangles),
               Eigen::Affine3d::Identity());

  const auto regions = MakeRegions(&random, field);
  size_t count = 0;
  for (const AlignedBox3d& region : regions) {
    const auto found = heights.Find(region), same = meshes.Find(region);
    ASSERT_EQ(found.size(), same.size());
    for (size_t i = 0; i < found.size(); ++i) {
      EXPECT_EQ(found[i].obstacle, number);
      EXPECT_EQ(found[i].part, parts[same[i].part]);
      EXPECT_EQ(found[i].GetShape().points, same[i].GetShape().points);
      EXPECT_EQ(found[i].GetShape().faces.size(), 2u);
      EXPECT_LT(found[i].GetShape().faces[0].normal.z(), 0.0)
          << "Should be the top";
    }
    count += found.size();
  }
  EXPECT_GT(count, 1000u);

  // The answer does not depend on what somebody has asked before
  std::vector<std::vector<int>> answers[2];
  for (auto& answer : answers) {
    answer.resize(regions.size());
    std::vector<int> order(regions.size());
    std::iota(order.begin(), order.end(), 0);
    std::shuffle(order.begin(), order.end(), random);
    for (int i : order)
      for (const auto& piece : heights.Find(regions[i]))
        answer[i].push_back(piece.part);
  }
  EXPECT_EQ(answers[0], answers[1]);
}

// Also at the borders of cells whose places need more digits than there are
TEST(Obstacles, FindTheSameHeightsAsLookingAtAll) {
  std::mt19937 random{1};
  std::uniform_real_distribution<double> number(0.1, 2.0);
  for (int i = 0; i < 10; ++i) {
    HeightField field = MakeHills(&random, 40, 60);
    field.place = Eigen::Vector2d(1e4 * number(random), -1e3 * number(random));
    field.step = Eigen::Vector2d(number(random), number(random));
    Obstacles obstacles;
    obstacles.AddHeightField("Hills", field);
    const Vector3d far = Vector3d::Constant(1e6);
    const auto all = obstacles.Find({-far, far});
    for (const AlignedBox3d& region : MakeRegions(&random, field)) {
      std::vector<int> parts, expected;
      for (const auto& piece : obstacles.Find(region))
        parts.push_back(piece.part);
      for (const auto& piece : all) {
        AlignedBox3d box;
        for (const Vector3d& corner : piece.GetShape().points)
          box.extend(corner);
        if (region.intersects(box)) expected.push_back(piece.part);
      }
      ASSERT_EQ(parts, expected);
    }
  }
}

TEST(Obstacles, HaveHolesInTheGround) {
  HeightField field;
  field.count_x = field.count_y = 5;
  field.depths.assign(25, 2.0f);
  Obstacles obstacles;
  const AlignedBox3d all(Vector3d(-9, -9, -9), Vector3d(9, 9, 9));
  const int whole = obstacles.AddHeightField("Whole", field);
  EXPECT_EQ(obstacles.Find(all).size(), 32u);
  obstacles.Remove(whole);

  // One height that is not known leaves out the four cells around it
  field.depths[2 * 5 + 1] = std::numeric_limits<float>::quiet_NaN();
  const int unknown = obstacles.AddHeightField("Unknown", field);
  EXPECT_EQ(obstacles.Find(all).size(), 24u);
  const auto is_ground_at = [&](double x, double y) {
    return !obstacles.Find({Vector3d(x, y, -9), Vector3d(x, y, 9)}).empty();
  };
  EXPECT_FALSE(is_ground_at(1.5, 0.5));
  EXPECT_FALSE(is_ground_at(2.5, 1.5));
  EXPECT_TRUE(is_ground_at(0.5, 0.5));
  EXPECT_TRUE(is_ground_at(2.5, 2.5));
  obstacles.Remove(unknown);

  // A single cell can be a hole too
  field.depths.assign(25, 2.0f);
  field.holes.assign(16, false);
  field.holes[3 * 4 + 1] = true;
  obstacles.AddHeightField("Hole", field);
  EXPECT_EQ(obstacles.Find(all).size(), 30u);
  EXPECT_FALSE(is_ground_at(3.5, 1.5));
  EXPECT_TRUE(is_ground_at(3.5, 0.5));
  EXPECT_TRUE(is_ground_at(3.5, 2.5));
  EXPECT_TRUE(is_ground_at(2.5, 1.5));
}

// So that their corners don't take away the digits that a contact needs
TEST(Obstacles, ReturnsOnlyThePartNearbyOfHugeOnes) {
  Obstacles obstacles;
  obstacles.Add("Ground", BoxCorners({-2e4, -2e4, -1}, {2e4, 2e4, 9}));
  const int mesh = obstacles.AddMesh({{-2e4, -2e4, -2},
                                      {2e4, -2e4, -2},
                                      {0, 2e4, -2},
                                      {0, 2e4, 9e4},
                                      {1, 2e4, 9e4},
                                      {0, 3e4, 9e4}},
                                     {3, 4, 5, 0, 1, 2});
  obstacles.Place("Triangle", mesh, Eigen::Affine3d::Identity());

  const Vector3d center(1000, 2000, -1), half(2, 2, 2);
  const auto near = obstacles.Find({center - half, center + half});
  ASSERT_EQ(near.size(), 2u);
  for (const auto& piece : near) {
    for (const Vector3d& side : {Vector3d(1, 0, 0), Vector3d(0, 1, 0)}) {
      // Its edges must not be where the vehicle can be
      const double low = piece.GetShape().FindLowest(side) - side.dot(center);
      const double high = piece.GetShape().FindHighest(side) - side.dot(center);
      EXPECT_LT(low, -3.0);
      EXPECT_GT(low, -50.0);
      EXPECT_GT(high, 3.0);
      EXPECT_LT(high, 50.0);
    }
  }
  EXPECT_EQ(near[0].part, 1);
  EXPECT_EQ(near[1].part, 0);
  // The triangle is above the ground
  EXPECT_NEAR(near[0].GetShape().FindLowest(Vector3d::UnitZ()), -2, 1e-9);
  EXPECT_NEAR(near[0].GetShape().FindHighest(Vector3d::UnitZ()), -2, 1e-9);
  EXPECT_NEAR(near[1].GetShape().FindLowest(Vector3d::UnitZ()), -1, 1e-9);
}

// Also with cells that are huge
TEST(Obstacles, KnowThatHeightsAreTheGround) {
  HeightField field;
  field.count_x = field.count_y = 11;
  field.depths.assign(121, -3.0f);
  for (double step : {1.0, 10.0, 1e4}) {
    SCOPED_TRACE(step);
    Obstacles obstacles;
    field.step = Eigen::Vector2d(step, step);
    obstacles.AddHeightField("Ground", field);
    const Vector3d center(5.2 * step, 5.3 * step, -3), half(2, 2, 2);
    const auto near = obstacles.Find({center - half, center + half});
    ASSERT_FALSE(near.empty());
    for (const auto& piece : near) {
      EXPECT_TRUE(piece.is_ground);
      EXPECT_EQ(piece.GetShape().FindHighest(Vector3d::UnitZ()), -3.0);
      const auto far = piece.GetShape().FindHighest(Vector3d::UnitX());
      EXPECT_LT(far, center.x() + 50.0) << "Should be only the part nearby";
    }
  }
}

// The ground lifts whoever is inside, but nobody wants to be put on a wall
TEST(Obstacles, KnowWhatIsTheGround) {
  struct Thing {
    std::string name;
    std::vector<Vector3d> points;
    double radius;
    bool is_ground;
  };
  Eigen::Affine3d turned = Eigen::Affine3d::Identity();
  turned.rotate(Eigen::AngleAxisd(0.7, Vector3d::UnitZ()));
  Eigen::Affine3d leaning = turned;
  leaning.rotate(Eigen::AngleAxisd(0.3, Vector3d::UnitX()));
  for (const Thing& thing :
       {Thing{"Field", BoxCorners({-30, -30, 0}, {30, 30, 1}), 0.0, true},
        Thing{"Street", BoxCorners({-500, -4, 0}, {500, 4, 1}), 0.0, false},
        Thing{"Wall", BoxCorners({-200, -0.2, -9}, {200, 0.2, 9}), 0.0, false},
        Thing{"Sail", {{20, -99, 0}, {20, 99, 0}, {-25, 0, 0}}, 0.0, false},
        Thing{"Power line", {{-100, 0, 0}, {100, 0, 0}}, 0.02, false},
        Thing{"Tower", {{0, 0, -300}, {0, 0, 300}}, 5.0, false},
        Thing{"Dome", {{0, 0, 0}}, 30.0, true},
        Thing{"Rock", {{0, 0, 0}}, 5.0, false}}) {
    for (const auto& place : {Eigen::Affine3d::Identity(), turned, leaning}) {
      SCOPED_TRACE(testing::Message() << thing.name << "\n" << place.linear());
      Obstacles obstacles;
      obstacles.Add(thing.name, thing.points, thing.radius, place);
      const auto near =
          obstacles.Find({Vector3d(-1, -1, -1), Vector3d(1, 1, 1)});
      ASSERT_EQ(near.size(), 1u);
      EXPECT_EQ(near[0].is_ground, thing.is_ground);
    }
  }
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
  // A hill that rises by half a metre per metre to the north
  HeightField hill;
  hill.place << 40, 40;
  hill.count_x = hill.count_y = 21;
  for (int i = 0; i < 21 * 21; ++i)
    hill.depths.push_back(-1.0f - 0.5f * static_cast<float>(i / 21));
  obstacles.AddHeightField("Hill", hill);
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
  check({-1, -1, -9}, 8.0, up);   // on its corner
  check({0, 0, -0.5}, 0.5, up);   // under it
  check({1.01, 0, -9}, 9.0, up);  // beside it
  check({100, 100, -5000}, 5000, up);
  check({5, 0, -9}, 6.5, up);
  check({5, 0, -2.2}, 2.2, up);  // inside the ball
  const double half = std::sqrt(0.5);
  check({5.5 - 0.5 * (1 - half), 0, -9}, 7 - 0.5 * half, {half, 0, -half});
  for (double x : {0.5, 1.0, 3.9})
    for (double y : {0.1, 2.0, 3.9})
      check({x - 20, y, -9}, 6 - x, {-half, 0, -half});
  for (double x : {0.3, 7.0, 11.5, 19.9})  // also over edges and corners
    for (double y : {0.2, 11.0, 11.5})
      check({40 + x, 40 + y, -99}, 98 - 0.5 * x,
            Vector3d(-0.5, 0, -1).normalized());
  EXPECT_FALSE(obstacles.FindGround({0, 0, 1}, &ground)) << "Inside the floor";
}

TEST(Obstacles, CanShareAShape) {
  std::mt19937 random(7);
  std::vector<Vector3d> points;
  for (int i = 0; i < 9; ++i) points.push_back(RandomPoint(&random, 1.0));
  const double radius = 0.1;
  const auto shape =
      std::make_shared<const ConvexShape>(MakeConvexShape(points, radius));

  for (double size : {0.4, 1.0, 2.5}) {
    const Eigen::Affine3d place =
        Eigen::Translation3d(5.0, -2.0, 30.0) *
        Eigen::AngleAxisd(0.7, Vector3d(1.0, 2.0, 3.0).normalized());
    Obstacles shared, own;
    ASSERT_GE(shared.Add("Rock", shape, size, place), 0);
    std::vector<Vector3d> larger = points;
    for (Vector3d& point : larger) point *= size;
    ASSERT_GE(own.Add("Rock", larger, size * radius, place), 0);

    const AlignedBox3d everywhere(Vector3d(-99, -99, -99),
                                  Vector3d(99, 99, 99));
    const auto pieces = shared.Find(everywhere), others = own.Find(everywhere);
    ASSERT_EQ(pieces.size(), 1);
    ASSERT_EQ(others.size(), 1);
    EXPECT_TRUE(pieces[0].box.isApprox(others[0].box, 1e-12));
    const ConvexShape &a = pieces[0].GetShape(), &b = others[0].GetShape();
    EXPECT_NEAR(a.radius, b.radius, 1e-12);
    ASSERT_EQ(a.points.size(), b.points.size());
    for (size_t i = 0; i < a.points.size(); ++i)
      EXPECT_LT((a.points[i] - b.points[i]).norm(), 1e-12);
    ASSERT_EQ(a.faces.size(), b.faces.size());
    for (size_t i = 0; i < a.faces.size(); ++i)
      EXPECT_LT((a.faces[i].normal - b.faces[i].normal).norm(), 1e-12);

    // It is found where it is, and nowhere else
    const Vector3d highest = b.points[0];
    const Vector3d little(1e-3, 1e-3, 1e-3);
    EXPECT_EQ(shared.Find({highest - little, highest + little}).size(), 1);
    const Vector3d beside = others[0].box.max() + 2.0 * little;
    EXPECT_TRUE(shared.Find({beside - little, beside + little}).empty());
  }
}

TEST(Obstacles, RefusesWhatMakesNoSense) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  Obstacles obstacles;
  EXPECT_LT(obstacles.Add("Nothing", {}), 0);
  EXPECT_LT(obstacles.Add("Nowhere", {{0, nan, 0}}, 1.0), 0);
  EXPECT_LT(obstacles.Add("Negative", {{0, 0, 0}}, -1.0), 0);
  EXPECT_LT(obstacles.Add("Endless", {{0, 0, 0}}, INFINITY), 0);
  EXPECT_LT(obstacles.Add("Too large", {{0, 0, 0}}, 1e300), 0);
  const auto here = Eigen::Affine3d::Identity();
  const auto ball =
      std::make_shared<const ConvexShape>(MakeConvexShape({{0, 0, 0}}, 1.0));
  for (double size : {0.0, -1.0, nan, double{INFINITY}, 1e300})
    EXPECT_LT(obstacles.Add("Wrong size", ball, size, here), 0) << size;
  EXPECT_LT(obstacles.Add("No shape", nullptr, 1.0, here), 0);
  EXPECT_LT(
      obstacles.Add("Nothing", std::make_shared<ConvexShape>(), 1.0, here), 0);
  EXPECT_LT(obstacles.AddMesh({{0, 0, 0}, {1, 0, 0}}, {0, 1, 2}), 0);
  EXPECT_LT(obstacles.AddMesh({{0, 0, 0}, {1, 0, 0}, {0, nan, 0}}, {0, 1, 2}),
            0);
  EXPECT_LT(obstacles.Place("Unknown", 7, Eigen::Affine3d::Identity()), 0);
  EXPECT_LT(obstacles.Place("Unknown", -1, Eigen::Affine3d::Identity()), 0);
  EXPECT_TRUE(
      obstacles.Find({Vector3d(-9, -9, -9), Vector3d(9, 9, 9)}).empty());
}

TEST(Obstacles, RefuseHeightsThatMakeNoSense) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  HeightField good;
  good.count_x = 3;
  good.count_y = 2;
  good.depths.assign(6, 1.0f);
  Obstacles obstacles;
  int version = obstacles.GetVersion();
  const auto is_refused = [&](const std::function<void(HeightField*)>& spoil) {
    HeightField field = good;
    spoil(&field);
    return obstacles.AddHeightField("Heights", field) == -1 &&
           obstacles.GetVersion() == version;
  };
  for (int count : {-3, 0, 1, 4}) {
    EXPECT_TRUE(is_refused([&](HeightField* f) { f->count_x = count; }));
    EXPECT_TRUE(is_refused([&](HeightField* f) { f->count_y = count; }));
  }
  // One row of heights has no cells
  EXPECT_TRUE(is_refused([&](HeightField* f) {
    f->count_x = 1;
    f->depths.resize(2);
  }));
  EXPECT_TRUE(is_refused([&](HeightField* f) {
    f->count_y = 1;
    f->depths.resize(3);
  }));
  // So many that a multiplication would overflow
  EXPECT_TRUE(is_refused([&](HeightField* f) {
    f->count_x = f->count_y = 1 << 16;
    f->depths.clear();
  }));
  EXPECT_TRUE(
      is_refused([&](HeightField* f) { f->count_x = f->count_y = -2; }));
  for (double step : {0.0, -1.0, nan, infinity, 1e300}) {
    EXPECT_TRUE(is_refused([&](HeightField* f) { f->step.x() = step; }));
    EXPECT_TRUE(is_refused([&](HeightField* f) { f->step.y() = step; }));
  }
  EXPECT_TRUE(is_refused([&](HeightField* f) { f->place.y() = nan; }));
  EXPECT_TRUE(is_refused([&](HeightField* f) { f->place.x() = -infinity; }));
  EXPECT_TRUE(is_refused([&](HeightField* f) { f->depths[4] = -INFINITY; }));
  EXPECT_TRUE(is_refused([&](HeightField* f) { f->depths.pop_back(); }));
  EXPECT_TRUE(is_refused([&](HeightField* f) { f->holes.assign(3, false); }));

  // This makes sense, even if nothing is there
  const AlignedBox3d all(Vector3d(-9, -9, -9), Vector3d(9, 9, 9));
  const int number = obstacles.AddHeightField("Heights", good);
  EXPECT_GE(number, 0);
  EXPECT_NE(obstacles.GetVersion(), version);
  EXPECT_EQ(obstacles.GetName(number), "Heights");
  EXPECT_EQ(obstacles.Find(all).size(), 4u);
  obstacles.Clear();
  EXPECT_TRUE(obstacles.Find(all).empty());
  good.depths.assign(6, NAN);
  for (int i = 0; i < 9; ++i)
    EXPECT_GE(obstacles.AddHeightField("Nothing", good), 0);
  EXPECT_TRUE(obstacles.Find(all).empty());
  obstacles.Add("Ball", {{5, 0, 0}}, 1.0);
  EXPECT_EQ(obstacles.Find(all).size(), 1u);
}

// The place of a vehicle can be nonsense too
TEST(Obstacles, FindHeightsInAnyRegion) {
  HeightField field;
  field.count_x = field.count_y = 3;
  field.depths.assign(9, 0.0f);
  Obstacles obstacles;
  obstacles.AddHeightField("Heights", field);
  const auto count = [&](double low, double high) {
    return obstacles.Find({Vector3d::Constant(low), Vector3d::Constant(high)})
        .size();
  };
  EXPECT_EQ(count(-1e300, 1e300), 8u);
  EXPECT_EQ(count(-INFINITY, INFINITY), 8u);
  EXPECT_EQ(count(NAN, NAN), 0u);
  EXPECT_EQ(count(1.0, -1.0), 0u);
  EXPECT_EQ(count(-1e300, -1.0), 0u);
}

TEST(Obstacles, CanMove) {
  Obstacles obstacles;
  const int mesh =
      obstacles.AddMesh({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {0, 1, 2});
  const Eigen::Affine3d origin = Eigen::Affine3d::Identity();
  const int box = obstacles.Add("Box", BoxCorners({0, 0, 0}, {4, 2, 1}));
  const int ball = obstacles.Add("Ball", {{0, 0, 0}}, 1.0, origin);
  const int sail = obstacles.Place("Sail", mesh, origin);

  // A quarter turn to the right brings the front to the right side
  Eigen::Affine3d place = origin;
  place.translate(Vector3d(100, 50, -10));
  place.rotate(Eigen::AngleAxisd(0.5 * EIGEN_PI, Vector3d::UnitZ()));
  for (int number : {box, ball, sail}) {
    const int version = obstacles.GetVersion();
    EXPECT_TRUE(obstacles.Move(number, place));
    EXPECT_NE(obstacles.GetVersion(), version);
  }
  EXPECT_TRUE(
      obstacles.Find({Vector3d(-9, -9, -9), Vector3d(9, 9, 9)}).empty());
  const auto found =
      obstacles.Find({Vector3d(90, 40, -20), Vector3d(110, 60, 0)});
  ASSERT_EQ(Numbers(found), (std::vector<int>{box, ball, sail}));
  EXPECT_NEAR(found[0].GetShape().FindLowest(Vector3d::UnitX()), 98, 1e-9);
  EXPECT_NEAR(found[0].GetShape().FindHighest(Vector3d::UnitX()), 100, 1e-9);
  EXPECT_NEAR(found[0].GetShape().FindHighest(Vector3d::UnitY()), 54, 1e-9);
  EXPECT_NEAR(found[1].GetShape().points[0].x(), 100, 1e-9);
  EXPECT_EQ(found[1].GetShape().radius, 1.0);
  EXPECT_NEAR(found[2].GetShape().FindLowest(Vector3d::UnitX()), 99, 1e-9);
  EXPECT_EQ(obstacles.GetName(box), "Box");

  // It moves from where it was made, not from where it was
  for (int i = 0; i < 3; ++i) EXPECT_TRUE(obstacles.Move(box, place));
  EXPECT_NEAR(obstacles.Find({Vector3d(90, 40, -20), Vector3d(110, 60, 0)})[0]
                  .GetShape()
                  .FindHighest(Vector3d::UnitY()),
              54, 1e-9);
}

// Whoever stands on something wants to know whether it is still the same
TEST(Obstacles, TellWhetherSomethingIsNew) {
  Obstacles obstacles;
  const int block =
      obstacles.Add("Block", BoxCorners({-30, -30, -20}, {30, 30, 20}));
  const int mesh =
      obstacles.AddMesh({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {0, 1, 2});
  const int sail = obstacles.Place("Sail", mesh, Eigen::Affine3d::Identity());
  const auto find = [&] {
    return obstacles.Find({Vector3d(-1, -1, -1), Vector3d(1, 1, 1)});
  };
  const auto before = find();
  ASSERT_EQ(before.size(), 2u);
  EXPECT_TRUE(before == find());

  EXPECT_TRUE(obstacles.Move(
      sail, Eigen::Affine3d(Eigen::Translation3d(0.1, 0.0, 0.0))));
  EXPECT_TRUE(before[0] == find()[0]);
  EXPECT_FALSE(before[1] == find()[1]);

  // On its side the block is not the ground any more. So it does not lift
  // whoever is inside, even if everything around still belongs to it.
  EXPECT_TRUE(before[0].is_ground);
  EXPECT_TRUE(obstacles.Move(block, Eigen::Affine3d(Eigen::AngleAxisd(
                                        0.5 * EIGEN_PI, Vector3d::UnitX()))));
  EXPECT_EQ(before[0].GetShape().points, find()[0].GetShape().points);
  EXPECT_FALSE(before[0] == find()[0]);
}

TEST(Obstacles, TellOnlyWhatHasChanged) {
  Obstacles obstacles;
  const int box = obstacles.Add("Box", BoxCorners({-1, -1, -1}, {1, 1, 1}));
  const int post = obstacles.Add("Post", BoxCorners({5, 0, -2}, {6, 1, 0}));
  auto changes = obstacles.GetChanges(0);
  EXPECT_EQ(changes.version, obstacles.GetVersion());
  EXPECT_EQ(changes.numbers, (std::vector<int>{box, post}));
  EXPECT_EQ(changes.views.size(), 2u);
  EXPECT_TRUE(obstacles.GetChanges(changes.version).views.empty());

  EXPECT_TRUE(obstacles.Move(
      post, Eigen::Affine3d(Eigen::Translation3d(3.0, 0.0, 0.0))));
  changes = obstacles.GetChanges(changes.version);
  EXPECT_EQ(changes.numbers, (std::vector<int>{box, post}));
  ASSERT_EQ(changes.views.size(), 1u);
  EXPECT_EQ(changes.views[0].number, post);
  EXPECT_EQ(changes.views[0].name, "Post");

  obstacles.Remove(box);
  changes = obstacles.GetChanges(changes.version);
  EXPECT_EQ(changes.numbers, std::vector<int>{post});
  EXPECT_TRUE(changes.views.empty());
}

TEST(Obstacles, RefusesToMoveWhatMakesNoSense) {
  Obstacles obstacles;
  const int mesh =
      obstacles.AddMesh({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {0, 1, 2});
  const Eigen::Affine3d origin = Eigen::Affine3d::Identity();
  const int box = obstacles.Add("Box", BoxCorners({0, 0, 0}, {1, 1, 1}));
  const int sail = obstacles.Place("Sail", mesh, origin);
  const int version = obstacles.GetVersion();

  Eigen::Affine3d nowhere = origin, larger = origin, mirrored = origin;
  nowhere.translation().x() = std::numeric_limits<double>::quiet_NaN();
  larger.scale(2.0);
  mirrored.scale(Vector3d(1, 1, -1));
  EXPECT_FALSE(obstacles.Move(box, nowhere));
  EXPECT_FALSE(obstacles.Move(sail, nowhere));
  EXPECT_FALSE(obstacles.Move(mesh, origin));
  EXPECT_FALSE(obstacles.Move(99, origin));
  // The radius of a solid cannot be stretched
  EXPECT_FALSE(obstacles.Move(box, larger));
  EXPECT_FALSE(obstacles.Move(box, mirrored));
  EXPECT_LT(obstacles.Add("Larger", {{0, 0, 0}}, 1.0, larger), 0);
  EXPECT_EQ(obstacles.GetVersion(), version);

  EXPECT_TRUE(obstacles.Move(sail, larger));
  const auto found = obstacles.Find({Vector3d(-9, -9, -9), Vector3d(9, 9, 9)});
  ASSERT_EQ(Numbers(found), (std::vector<int>{box, sail}));
  EXPECT_NEAR(found[0].GetShape().FindHighest(Vector3d::UnitX()), 1, 1e-9);
  EXPECT_NEAR(found[1].GetShape().FindHighest(Vector3d::UnitX()), 2, 1e-9);
}

TEST(Obstacles, FindsTheSameAfterManyChanges) {
  std::mt19937 random{1};
  Obstacles obstacles;
  std::map<int, AlignedBox3d> made;   // where they were made
  std::map<int, AlignedBox3d> boxes;  // where they are now
  for (int i = 0; i < 6000; ++i) {
    const int what = random() % 8;  // they get more at first, then fewer
    if (made.empty() || what < (i < 4000 ? 3 : 1)) {
      const AlignedBox3d box = RandomBox(&random, 10.0, 0.5);
      const int number = obstacles.Add("Box", BoxCorners(box.min(), box.max()));
      made[number] = boxes[number] = box;
    } else {
      const int number = std::next(made.begin(), random() % made.size())->first;
      if (what < 4) {
        obstacles.Remove(number);
        made.erase(number);
        boxes.erase(number);
      } else {
        Eigen::Affine3d place = Eigen::Affine3d::Identity();
        place.translation() = RandomPoint(&random, 5.0);
        ASSERT_TRUE(obstacles.Move(number, place));
        boxes[number] = made[number].translated(place.translation());
      }
    }
    const AlignedBox3d region = RandomBox(&random, 11.0, 2.0);
    std::vector<int> all;
    for (const auto& [other, box] : boxes)
      if (region.intersects(box)) all.push_back(other);
    if (i % 3 != 0) continue;
    auto found = Numbers(obstacles.Find(region));
    std::sort(found.begin(), found.end());
    ASSERT_EQ(found, all);
  }
}

// The world adds and moves things whenever it draws, but a simulation has to be
// the same every time
TEST(Obstacles, HaveTheSameOrderWheneverTheyCame) {
  const AlignedBox3d all(Vector3d(-9, -9, -9), Vector3d(9, 9, 9));
  std::vector<int> kinds{0, 1, 2, 3, 4, 5, 6, 7};
  std::mt19937 random{1};
  std::vector<std::string> expected;
  for (int i = 0; i < 20; ++i) {
    Obstacles obstacles;
    std::map<int, int> numbers;
    const auto add = [&](int kind) {
      // Some differ only in their name
      const double x = kind / 3, size = kind % 2;
      numbers[kind] = obstacles.Add("Kind " + std::to_string(kind),
                                    BoxCorners({x, 0, 0}, {x + 1, 1, size}));
    };
    std::shuffle(kinds.begin(), kinds.end(), random);
    for (int kind : kinds) add(kind);
    // One goes away for some time and another one takes a detour
    obstacles.Remove(numbers[kinds[0]]);
    add(kinds[0]);
    Eigen::Affine3d place = Eigen::Affine3d::Identity();
    place.translation().x() = 5;
    ASSERT_TRUE(obstacles.Move(numbers[kinds[1]], place));
    ASSERT_TRUE(obstacles.Move(numbers[kinds[1]], Eigen::Affine3d::Identity()));

    std::vector<std::string> names;
    for (int number : Numbers(obstacles.Find(all)))
      names.push_back(obstacles.GetName(number));
    if (i == 0) expected = names;
    EXPECT_EQ(names, expected);
    EXPECT_EQ(names.size(), kinds.size());
  }
}

// The game engine changes them while the simulator looks for contacts
TEST(Obstacles, CanChangeWhileSomebodyReads) {
  Obstacles obstacles;
  const int mesh =
      obstacles.AddMesh({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {0, 1, 2});
  // A mesh is forgotten with its last obstacle, so one stays
  ASSERT_GE(obstacles.Place("Stays", mesh, Eigen::Affine3d::Identity()), 0);
  const auto version = obstacles.GetVersion();
  HeightField field;
  field.count_x = field.count_y = 2;
  field.depths.assign(4, 0.5f);
  std::atomic<bool> stop{false};
  std::thread engine([&]() {
    std::vector<int> numbers;
    for (int i = 0; !stop; ++i) {
      numbers.push_back(
          i % 3 == 0 ? obstacles.Add("Box", BoxCorners({0, 0, 0}, {1, 1, 1}))
          : i % 3 == 1
              ? obstacles.AddHeightField("Heights", field)
              : obstacles.Place("Mesh", mesh, Eigen::Affine3d::Identity()));
      EXPECT_GE(numbers.back(), 0);
      if (numbers.size() > 50) {
        for (int number : numbers) obstacles.Remove(number);
        numbers.clear();
      }
    }
  });
  while (obstacles.GetVersion() == version) std::this_thread::yield();
  size_t most = 0;
  // The other thread may need some time to start
  for (int i = 0; i < 3000 || (most <= 1 && i < 100000000); ++i) {
    const auto near = obstacles.Find({Vector3d(0, 0, 0), Vector3d(1, 1, 1)});
    most = std::max(most, near.size());
    for (const auto& piece : near) {
      ASSERT_FALSE(piece.GetShape().points.empty());
      obstacles.GetName(piece.obstacle);
    }
  }
  stop = true;
  engine.join();
  EXPECT_GT(most, 1u);
  EXPECT_LE(most, 1u + 51u + 17u) << "Heights have two triangles";
}

}  // namespace projectairsim
}  // namespace microsoft
