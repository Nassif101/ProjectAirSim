// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Tests of what the rays of sensors get to among the obstacles

#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "core_sim/rays/surroundings.hpp"
#include "core_sim/world/generated_world.hpp"
#include "gtest/gtest.h"
#include "obstacle_surfaces.hpp"
#include "obstacles.hpp"
#include "physics_world.hpp"

namespace projectairsim = microsoft::projectairsim;

using Eigen::Affine3d;
using Eigen::AngleAxisd;
using Eigen::Translation3d;
using Eigen::Vector3d;
using Eigen::Vector3f;
using projectairsim::HeightField;
using projectairsim::HiddenThings;
using projectairsim::Obstacles;
using projectairsim::Ray;
using projectairsim::RayHit;
using projectairsim::Surroundings;

namespace {

const Vector3d kNorth = Vector3d::UnitX(), kEast = Vector3d::UnitY(),
               kDown = Vector3d::UnitZ();

std::vector<Vector3d> Box(const Vector3d& size) {
  std::vector<Vector3d> corners;
  for (double x : {-0.5, 0.5})
    for (double y : {-0.5, 0.5})
      for (double z : {-0.5, 0.5})
        corners.push_back(size.cwiseProduct(Vector3d(x, y, z)));
  return corners;
}

Affine3d At(double x, double y, double z) {
  return Affine3d(Translation3d(x, y, z));
}

class ObstacleSurfaces : public ::testing::Test {
 protected:
  void SetUp() override {
    surroundings_.Add(std::make_shared<projectairsim::ObstacleSurfaces>(
        obstacles_, movers_, &surroundings_.GetThings()));
  }

  RayHit Look(const Vector3d& from, const Vector3d& direction) {
    Ray ray;
    ray.from = from;
    ray.direction = direction.normalized();
    ray.farthest = 100.0;
    return surroundings_.Look({ray}, &hidden_)[0];
  }

  // What there is, and how far away in micrometers
  using Seen = std::pair<std::string, long>;
  static Seen MakeSeen(const std::string& name, double distance) {
    return {name, std::lround(1e6 * distance)};
  }

  Seen See(const Vector3d& from, const Vector3d& direction) {
    const RayHit hit = Look(from, direction);
    return MakeSeen(surroundings_.GetThings().GetName(hit.thing), hit.distance);
  }

  const Seen nothing_ = MakeSeen("", 100.0);

  Obstacles obstacles_;
  projectairsim::Movers movers_{&obstacles_};
  Surroundings surroundings_;
  HiddenThings hidden_;
};

}  // namespace

TEST_F(ObstacleSurfaces, AreSeenWhereTheyAre) {
  EXPECT_EQ(See({0, 0, 0}, kNorth), nothing_);
  obstacles_.Add("Wall", Box({0.2, 4, 3}), 0.0, At(10, 0, 0));
  const int ball = obstacles_.Add("Ball", {{0, 0, 0}}, 0.5, At(5, 3, 0));
  EXPECT_EQ(See({0, 0, 0}, kNorth), MakeSeen("Wall", 9.9));
  EXPECT_EQ(See({0, 3, 0}, kNorth), MakeSeen("Ball", 4.5));
  EXPECT_EQ(See({0, 1.9, 1.4}, kNorth), MakeSeen("Wall", 9.9));
  EXPECT_EQ(See({0, 2.1, 0}, kNorth), nothing_);
  EXPECT_LT((Look({0, 0, 0}, kNorth).normal + kNorth.cast<float>()).norm(),
            1e-6f);

  // It rolls in front of the wall, and later it is gone
  obstacles_.Move(ball, At(7, 0, 0));
  EXPECT_EQ(See({0, 0, 0}, kNorth), MakeSeen("Ball", 6.5));
  EXPECT_EQ(See({0, 3, 0}, kNorth), nothing_);
  const int number = Look({0, 0, 0}, kNorth).thing;
  EXPECT_EQ(surroundings_.GetThings().GetName(number), "Ball");
  obstacles_.Remove(ball);
  EXPECT_EQ(See({0, 0, 0}, kNorth), MakeSeen("Wall", 9.9));
  EXPECT_EQ(surroundings_.GetThings().GetName(number), "");
  hidden_ = HiddenThings({"Wall"});
  EXPECT_EQ(See({0, 0, 0}, kNorth), nothing_);
  obstacles_.Clear();
  obstacles_.Add("Door", Box({0.1, 1, 2}), 0.0, At(3, 0, 0));
  EXPECT_EQ(See({0, 0, 0}, kNorth), MakeSeen("Door", 2.95));
}

// A person can walk behind them, for example
TEST_F(ObstacleSurfaces, StandStillInFrontOfThingsThatMove) {
  class Walker : public projectairsim::RayTarget {
   public:
    void Find(const Ray& ray, const HiddenThings& /*hidden*/,
              RayHit* hit) const override {
      if (hit->distance > 20.0)
        *hit = {20.0, -ray.direction.cast<float>(), 0, 0.5f, {0, 0.1f, 0},
                true};
    }
  };
  projectairsim::Surroundings surroundings;
  surroundings.Add(std::make_shared<Walker>());
  surroundings.Add(std::make_shared<projectairsim::ObstacleSurfaces>(
      obstacles_, movers_, &surroundings.GetThings()));
  const auto look = [&]() {
    Ray ray;
    ray.direction = kDown;
    ray.farthest = 100.0;
    return surroundings.Look({ray}, &hidden_)[0];
  };
  EXPECT_EQ(look().movement, Vector3f(0, 0.1f, 0));
  EXPECT_TRUE(look().is_leaf);

  const int table = obstacles_.Add("Table", Box({4, 4, 1}), 0.0, At(0, 0, 10));
  EXPECT_NEAR(look().distance, 9.5, 1e-6);
  EXPECT_EQ(look().movement, Vector3f::Zero());
  EXPECT_FALSE(look().is_leaf);
  obstacles_.Remove(table);
  HeightField field;
  field.place = {-1, -1};
  field.step = {2, 2};
  field.count_x = field.count_y = 2;
  field.depths = {5, 5, 5, 5};
  obstacles_.AddHeightField("Terrain", field);
  EXPECT_NEAR(look().distance, 5.0, 1e-6);
  EXPECT_EQ(look().movement, Vector3f::Zero());
  EXPECT_FALSE(look().is_leaf);
}

TEST_F(ObstacleSurfaces, GiveBackAsMuchLightAsSomebodySays) {
  const int wall = obstacles_.Add("Wall", Box({0.2, 4, 3}), 0.0, At(10, 0, 0));
  EXPECT_FLOAT_EQ(Look({0, 0, 0}, kNorth).reflectivity, 0.5f);
  EXPECT_TRUE(obstacles_.SetReflectivity(wall, 0.9f));
  EXPECT_FLOAT_EQ(Look({0, 0, 0}, kNorth).reflectivity, 0.9f);
  obstacles_.Move(wall, At(9, 0, 0));
  EXPECT_FLOAT_EQ(Look({0, 0, 0}, kNorth).reflectivity, 0.9f);

  // Something else shows it, so sensors must not see it twice
  EXPECT_TRUE(obstacles_.SetReflectivity(wall, 0.0f));
  EXPECT_EQ(See({0, 0, 0}, kNorth), nothing_);
  EXPECT_TRUE(obstacles_.SetReflectivity(wall, 0.2f));
  EXPECT_EQ(See({0, 0, 0}, kNorth), MakeSeen("Wall", 8.9));

  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (float wrong : {-0.1f, 1.1f, nan})
    EXPECT_FALSE(obstacles_.SetReflectivity(wall, wrong));
  EXPECT_FALSE(obstacles_.SetReflectivity(wall + 1, 0.5f));
  EXPECT_FLOAT_EQ(Look({0, 0, 0}, kNorth).reflectivity, 0.2f);
}

TEST_F(ObstacleSurfaces, CanShareAShapeOfAnotherSize) {
  const auto shape = std::make_shared<const projectairsim::ConvexShape>(
      projectairsim::MakeConvexShape(Box({1, 1, 1}), 0.1));
  obstacles_.Add("Small", shape, 0.5, At(5, 0, 0));
  Affine3d turned = At(5, 20, 0);
  turned.linear() = AngleAxisd(M_PI / 4, kDown).toRotationMatrix();
  obstacles_.Add("Large", shape, 2.0, turned);
  EXPECT_EQ(See({0, 0, 0}, kNorth), MakeSeen("Small", 5 - 0.5 * 0.6));
  // On its edge, which is round
  const double edge = 5 - 2.0 * (std::sqrt(0.5) + 0.1);
  EXPECT_NEAR(Look({0, 20, 0}, kNorth).distance, edge, 1e-9);
}

// Any program can stretch its meshes as it likes
TEST_F(ObstacleSurfaces, CanBeMadeOfTriangles) {
  // A roof of two sides with its ridge to the north
  const int mesh = obstacles_.AddMesh(
      {{-1, -1, 0}, {1, -1, 0}, {-1, 0, -1}, {1, 0, -1}, {-1, 1, 0}, {1, 1, 0}},
      {0, 1, 2, 2, 1, 3, 2, 3, 4, 4, 3, 5});
  obstacles_.Place("Roof", mesh, At(0, 0, 0));
  Affine3d flat = At(30, 0, 0);
  flat.linear() = Vector3d(1.0, 4.0, 2.0).asDiagonal();
  const int other = obstacles_.Place("Flat", mesh, flat);
  EXPECT_EQ(See({0.3, 0.25, -5}, kDown), MakeSeen("Roof", 4.25));
  const Vector3f normal(0, std::sqrt(0.5f), -std::sqrt(0.5f));
  EXPECT_LT((Look({0.3, 0.25, -5}, kDown).normal - normal).norm(), 1e-6f);
  // Also from below, because vehicles hit it from there too
  EXPECT_EQ(See({0.3, 0.25, 5}, -kDown), MakeSeen("Roof", 5.75));
  EXPECT_LT((Look({0.3, 0.25, 5}, -kDown).normal + normal).norm(), 1e-6f);

  EXPECT_EQ(See({30.5, 2, -5}, kDown), MakeSeen("Flat", 4.0));
  const Vector3f less_steep = Vector3f(0, 2, -4).normalized();
  EXPECT_LT((Look({30.5, 2, -5}, kDown).normal - less_steep).norm(), 1e-6f);
  obstacles_.Remove(other);
  EXPECT_EQ(See({30.5, 2, -5}, kDown), nothing_);
  EXPECT_EQ(See({0.3, 0.25, -5}, kDown), MakeSeen("Roof", 4.25));
}

TEST_F(ObstacleSurfaces, HaveTheGround) {
  HeightField field;
  field.place = {-2, -3};
  field.step = {1, 2};
  field.count_x = 5;
  field.count_y = 4;
  for (int i = 0; i < 20; ++i) field.depths.push_back(0.1f * (i / 4));
  field.holes.assign(12, false);
  field.holes[7] = true;  // from x = 0 to 1, and from y = -1 to 1
  obstacles_.AddHeightField("Terrain", field);
  EXPECT_EQ(See({-1.5, 0, -2}, kDown), MakeSeen("Terrain", 2.05));
  EXPECT_EQ(See({0.5, 0, -2}, kDown), nothing_);
  EXPECT_EQ(See({0.5, 1.5, -2}, kDown), MakeSeen("Terrain", 2.25));

  // A huge box is as exact as a small one
  obstacles_.Clear();
  obstacles_.Add("Ground", Box({2e6, 2e6, 1000}), 0.0, At(0, 0, 500));
  EXPECT_EQ(See({1234.5, -999, -1.234567}, kDown),
            MakeSeen("Ground", 1.234567));
  obstacles_.Add("Coin", Box({0.02, 0.02, 0.002}), 0.0, At(1234.5, -999, 0));
  EXPECT_EQ(See({1234.5, -999, -1.234567}, kDown), MakeSeen("Coin", 1.233567));
}

// With thousands of them, only a few are looked at more closely
TEST_F(ObstacleSurfaces, FindTheFirstOneOfMany) {
  std::mt19937 dice(3);
  std::uniform_real_distribution<double> any(-1.0, 1.0);
  std::vector<projectairsim::ConvexShape> shapes;
  const auto add = [&]() {
    Affine3d place = At(12 * any(dice), 12 * any(dice), 12 * any(dice));
    place.linear() = AngleAxisd(3 * any(dice),
                                Vector3d(any(dice), any(dice), 1).normalized())
                         .toRotationMatrix();
    const double radius = any(dice) > 0.5 ? 0.3 : 0.0;
    const auto corners = Box({0.2 + std::abs(any(dice)), 1.0, 1.5});
    shapes.emplace_back();
    MoveShape(projectairsim::MakeConvexShape(corners, radius), place.linear(),
              place.translation(), &shapes.back());
    return obstacles_.Add("Box", corners, radius, place);
  };
  const auto check = [&]() {
    int seen = 0;
    for (int i = 0; i < 300; ++i) {
      const Vector3d from(12 * any(dice), 12 * any(dice), 12 * any(dice));
      const Vector3d way =
          Vector3d(any(dice), any(dice), any(dice)).normalized();
      double distance = 100.0;
      Vector3d normal;
      for (const auto& shape : shapes)
        FindEntry(shape, from, way, &distance, &normal);
      const RayHit hit = Look(from, way);
      ASSERT_NEAR(hit.distance, distance, 1e-9);
      ASSERT_EQ(hit.thing >= 0, distance < 100.0);
      if (distance == 100.0) continue;
      ++seen;
      ASSERT_LT((hit.normal - normal.cast<float>()).norm(), 1e-6f);
    }
    EXPECT_GT(seen, 100);
  };
  for (int i = 0; i < 500; ++i) add();
  check();
  for (int i = 0; i < 20; ++i) add();
  check();
}
