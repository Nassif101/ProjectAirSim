// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Tests of the parts from which the simulator makes worlds

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../src/world/floor_plan.hpp"
#include "../src/world/model_builder.hpp"
#include "../src/world/world_ground.hpp"
#include "../src/world/world_map.hpp"
#include "../src/world/world_random.hpp"
#include "core_sim/math_utils.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

using Eigen::Vector2d;
using Eigen::Vector3d;
using projectairsim::FloorPlan;
using projectairsim::GeneratedWorld;
using projectairsim::ModelBuilder;
using projectairsim::WorldMap;
using projectairsim::WorldMesh;
using projectairsim::WorldModel;
using projectairsim::WorldNoise;
using projectairsim::WorldRandom;

namespace {

// Of the space inside of all meshes. It is only right if they are closed and
// all triangles show outwards.
double GetVolume(const WorldModel& model) {
  double volume = 0.0;
  for (const WorldMesh& mesh : model.looks[0]) {
    for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
      const Vector3d a = mesh.points[mesh.triangles[i]].cast<double>();
      const Vector3d b = mesh.points[mesh.triangles[i + 1]].cast<double>();
      const Vector3d c = mesh.points[mesh.triangles[i + 2]].cast<double>();
      volume += a.dot(b.cross(c)) / 6.0;
    }
  }
  return volume;
}

void ExpectNormalsShowOutwards(const WorldModel& model) {
  for (const WorldMesh& mesh : model.looks[0]) {
    ASSERT_EQ(mesh.points.size(), mesh.normals.size());
    ASSERT_EQ(mesh.points.size(), mesh.picture_places.size());
    for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
      const int* corners = &mesh.triangles[i];
      const Eigen::Vector3f across =
          (mesh.points[corners[1]] - mesh.points[corners[0]])
              .cross(mesh.points[corners[2]] - mesh.points[corners[0]]);
      for (int j = 0; j < 3; ++j) {
        EXPECT_NEAR(mesh.normals[corners[j]].norm(), 1.0f, 1e-4f);
        EXPECT_GT(mesh.normals[corners[j]].dot(across), 0.0f);
      }
    }
  }
}

// A flat world of 20 x 20 m with these boxes from the ground to 3 m
GeneratedWorld MakeWorldWithBoxes(
    const std::vector<Eigen::AlignedBox2d>& boxes) {
  GeneratedWorld world;
  world.area.min() << -10.0, -10.0, -5.0;
  world.area.max() << 10.0, 10.0, 0.0;
  ModelBuilder builder("Box");
  for (const auto& box : boxes) {
    builder.AddSolidBox(Vector3d(box.center().x(), box.center().y(), -1.5),
                        Vector3d(box.sizes().x(), box.sizes().y(), 3.0));
  }
  world.models.push_back(builder.Take());
  world.things.emplace_back();
  return world;
}

}  // namespace

// Worked out by another program, so every computer has to get these
TEST(WorldRandom, GivesTheSameNumbersEverywhere) {
  WorldRandom trees(1, "trees"), hills(1, "hills"), others(2, "trees");
  EXPECT_EQ(trees.GetNumber(), 0x927cb199ff3cb26u);
  EXPECT_EQ(trees.GetNumber(), 0x6a64ff7fb59e6068u);
  EXPECT_EQ(hills.GetNumber(), 0xf55dd70980d73ed1u);
  EXPECT_EQ(others.GetNumber(), 0x4c92630378451bb5u);
  WorldRandom again(1, "trees");
  EXPECT_DOUBLE_EQ(again.Get(0.0, 1.0), 0.03576344848256874);
}

TEST(WorldRandom, StaysBetweenItsLimits) {
  WorldRandom random(3, "limits");
  double sum = 0.0, sum_normal = 0.0, squares = 0.0;
  std::map<int, int> counts;
  constexpr int kCount = 20000;
  for (int i = 0; i < kCount; ++i) {
    const double value = random.Get(-2.0, 4.0);
    ASSERT_GE(value, -2.0);
    ASSERT_LT(value, 4.0);
    sum += value;
    ++counts[random.GetInt(1, 4)];
    const double normal = random.GetNormal(5.0, 2.0);
    sum_normal += normal;
    squares += (normal - 5.0) * (normal - 5.0);
  }
  EXPECT_NEAR(sum / kCount, 1.0, 0.05);
  EXPECT_NEAR(sum_normal / kCount, 5.0, 0.06);
  EXPECT_NEAR(std::sqrt(squares / kCount), 2.0, 0.05);
  ASSERT_EQ(counts.size(), 4u);
  for (const auto& [number, count] : counts) {
    EXPECT_GE(number, 1);
    EXPECT_LE(number, 4);
    EXPECT_NEAR(count, kCount / 4, 300);
  }
}

TEST(WorldNoise, IsSmoothAndNotTooHigh) {
  const WorldNoise noise(5, "hills");
  double highest = 0.0;
  for (int i = 0; i < 4000; ++i) {
    const double x = 0.037 * i - 60.0, y = 0.021 * i - 30.0;
    const double here = noise.Get(x, y);
    highest = std::max(highest, std::abs(here));
    EXPECT_NEAR(noise.Get(x + 0.001, y), here, 0.006);
    EXPECT_NEAR(noise.Get(x, y + 0.001), here, 0.006);
  }
  EXPECT_LT(highest, 1.0001);
  EXPECT_GT(highest, 0.5);
}

TEST(ModelBuilder, MakesClosedShapes) {
  {
    ModelBuilder builder("Box");
    builder.AddBox(Vector3d(3, 4, 5), Vector3d(1, 2, 3), "wood");
    const WorldModel box = builder.Take();
    EXPECT_NEAR(GetVolume(box), 6.0, 1e-5);
    ExpectNormalsShowOutwards(box);
    ASSERT_EQ(box.solids.size(), 1u);
    EXPECT_EQ(box.solids[0].points.size(), 8u);
  }
  for (double way : {-2.0, 2.0}) {
    ModelBuilder builder("Prism");
    builder.AddPrism({Vector3d(0, 0, 0), Vector3d(0, 3, 0), Vector3d(0, 0, 1)},
                     Vector3d(way, 0, 0), "brick");
    const WorldModel prism = builder.Take();
    EXPECT_NEAR(GetVolume(prism), 3.0, 1e-5);
    ExpectNormalsShowOutwards(prism);
  }
  {
    constexpr int kSides = 24;
    ModelBuilder builder("Tube");
    builder.AddTube({Vector3d(1, 1, 1), Vector3d(1, 1, -1), Vector3d(2, 1, -3)},
                    {0.5, 0.5, 0.3}, kSides, "metal", "metal");
    builder.AddBall(Vector3d(5, 0, 0), Vector3d(1.0, 0.5, 2.0), kSides, "rock");
    const WorldModel model = builder.Take();
    ExpectNormalsShowOutwards(model);
    double volumes[2];
    for (int i = 0; i < 2; ++i) {
      WorldModel part = model;
      part.looks[0] = {model.looks[0][i]};
      volumes[i] = GetVolume(part);
    }
    const double tube =
        M_PI * 0.25 * 2.0 + M_PI * std::sqrt(5.0) / 3.0 * (0.25 + 0.15 + 0.09);
    EXPECT_NEAR(volumes[0], tube, 0.06 * tube);
    EXPECT_NEAR(volumes[1], 4.0 / 3.0 * M_PI, 0.04 * 4.0 / 3.0 * M_PI);
  }
}

TEST(ModelBuilder, DividesLargeSides) {
  const auto build = [](double largest) {
    ModelBuilder builder("Wall");
    if (largest > 0.0) builder.SetLargestPiece(largest);
    builder.AddThinBox(Vector3d(0, 0, -1), Vector3d(0.2, 4, 2), "brick");
    return builder.Take();
  };
  const WorldModel whole = build(0.0), divided = build(0.7);
  EXPECT_NEAR(GetVolume(divided), 1.6, 1e-5);
  EXPECT_GT(divided.looks[0][0].triangles.size(),
            2 * whole.looks[0][0].triangles.size());
  const WorldMesh& mesh = divided.looks[0][0];
  for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
    for (int side = 0; side < 3; ++side) {
      const size_t from = mesh.triangles[i + side];
      const size_t to = mesh.triangles[i + (side + 1) % 3];
      const double length = (mesh.points[from] - mesh.points[to]).norm();
      EXPECT_LE(length, 0.7 * std::sqrt(2.0) + 1e-5);
      // The picture goes on over all pieces
      EXPECT_NEAR((mesh.picture_places[from] - mesh.picture_places[to]).norm(),
                  length, 1e-5);
    }
  }
}

TEST(ModelBuilder, PutsPicturesTheRightWayUp) {
  ModelBuilder builder("Wall");
  builder.AddThinBox(Vector3d(0, 0, -1), Vector3d(0.2, 4, 2), "brick");
  const WorldModel wall = builder.Take();
  const WorldMesh& mesh = wall.looks[0][0];
  for (size_t i = 0; i < mesh.points.size(); ++i) {
    if (std::abs(mesh.normals[i].z()) > 0.5f) continue;
    // 1 m up on the wall is 1 m up on the picture
    EXPECT_NEAR(mesh.picture_places[i].y(), -mesh.points[i].z(), 1e-5f);
    // Whoever looks north at the southern side has the east to the right
    if (mesh.normals[i].x() < -0.5f)
      EXPECT_NEAR(mesh.picture_places[i].x(), mesh.points[i].y(), 1e-5f);
    if (mesh.normals[i].x() > 0.5f)
      EXPECT_NEAR(mesh.picture_places[i].x(), -mesh.points[i].y(), 1e-5f);
  }
}

TEST(WorldGround, IsExactAtItsPointsAndFlatInBetween) {
  const auto ground = projectairsim::MakeGround(
      Eigen::AlignedBox2d(Vector2d(-10, -20), Vector2d(50, 20)), 10.0, 65,
      [](double north, double east) { return 0.1 * north - 0.2 * east; },
      {"a", "b", "c"},
      [](double, double) { return std::vector<double>{1.0, 1.0, 1.0}; });
  for (double north : {-19.9, 0.0, 3.3, 59.0})
    for (double east : {-29.0, 0.0, 7.7, 29.5})
      EXPECT_NEAR(ground.GetDepth(north, east), 0.2 * east - 0.1 * north, 1e-5);
  EXPECT_LE(ground.place.x(), -20.0);
  EXPECT_LE(ground.place.y(), -30.0);
  EXPECT_GE(ground.place.x() + 64 * ground.step, 60.0);
  EXPECT_GE(ground.place.y() + 64 * ground.step, 30.0);
  ASSERT_EQ(ground.shares.size(), 65u * 65u * 3u);
  for (size_t i = 0; i < ground.shares.size(); i += 3) {
    EXPECT_EQ(ground.shares[i] + ground.shares[i + 1] + ground.shares[i + 2],
              255);
  }
}

TEST(WorldMap, MeasuresGapsAndFindsWaysThroughThem) {
  // A wall from west to east with a gap of 1.3 m that is not on the grid
  const Eigen::AlignedBox2d left(Vector2d(0.0, -10.0), Vector2d(0.3, 2.17));
  const Eigen::AlignedBox2d right(Vector2d(0.0, 3.47), Vector2d(0.3, 10.0));
  const WorldMap map(MakeWorldWithBoxes({left, right}), 1.0, 1.5, 0.1, 3.0);
  EXPECT_NEAR(map.GetRoom({0.15, 2.8}), 0.65, 0.06);
  EXPECT_NEAR(map.GetRoom({-1.5, 0.0}), 1.5, 0.06);
  EXPECT_EQ(map.GetRoom({0.15, 0.0}), 0.0);
  double narrowest = 0.0;
  const auto way = map.FindWay({-5.0, -5.0}, {5.0, -5.0}, &narrowest);
  EXPECT_NEAR(narrowest, 1.3, 1e-6);
  ASSERT_GE(way.size(), 3u);
  EXPECT_EQ(way.front(), Vector2d(-5.0, -5.0));
  EXPECT_EQ(way.back(), Vector2d(5.0, -5.0));
  for (size_t i = 1; i < way.size(); ++i) {
    for (double part = 0.0; part <= 1.0; part += 0.02) {
      const Vector2d place = way[i - 1] + part * (way[i] - way[i - 1]);
      EXPECT_GT(left.exteriorDistance(place), 0.4);
      EXPECT_GT(right.exteriorDistance(place), 0.4);
    }
  }
}

TEST(WorldMap, SeesOnlyWhatIsAtThisHeight) {
  const Eigen::AlignedBox2d wall(Vector2d(0.0, -10.0), Vector2d(0.3, 10.0));
  const GeneratedWorld world = MakeWorldWithBoxes({wall});  // 3 m high
  double narrowest = 0.0;
  EXPECT_TRUE(WorldMap(world, 2.5, 2.9, 0.1, 3.0)
                  .FindWay({-5, 0}, {5, 0}, &narrowest)
                  .empty());
  EXPECT_EQ(WorldMap(world, 3.1, 3.5, 0.1, 3.0)
                .FindWay({-5, 0}, {5, 0}, &narrowest)
                .size(),
            2u);
  EXPECT_NEAR(narrowest, 6.0, 1e-6);  // as far as it measures
}

TEST(WorldMap, KnowsHowFarSomethingGetsStraightOn) {
  // Without obstacles, the average of the ways from any place in a square of
  // 20 m to its edge. Worked out with random places by another program.
  const WorldMap empty(MakeWorldWithBoxes({}), 1.0, 1.5, 0.1, 3.0);
  EXPECT_NEAR(empty.GetFreeDistance(1.0, {0.0, 0.0}), 9.46, 0.3);
  std::vector<Eigen::AlignedBox2d> posts;
  for (double north = -9.0; north < 10.0; north += 2.0)
    for (double east = -9.0; east < 10.0; east += 2.0)
      posts.emplace_back(Vector2d(north - 0.1, east - 0.1),
                         Vector2d(north + 0.1, east + 0.1));
  const WorldMap full(MakeWorldWithBoxes(posts), 1.0, 1.5, 0.05, 3.0);
  const double small = full.GetFreeDistance(0.2, {0.0, 0.0});
  const double large = full.GetFreeDistance(1.0, {0.0, 0.0});
  EXPECT_LT(large, 0.7 * small);
  EXPECT_LT(small, 0.7 * empty.GetFreeDistance(0.2, {0.0, 0.0}));

  // Behind a thin pane of glass from one edge to the other, nothing counts
  const Eigen::AlignedBox2d pane(Vector2d(-5.03, -10.0), Vector2d(-5.01, 10.0));
  const WorldMap halves(MakeWorldWithBoxes({pane}), 1.0, 1.5, 0.1, 3.0);
  EXPECT_NEAR(halves.GetFreeDistance(0.2, {-7.0, 0.0}), 4.2, 0.3);
  EXPECT_NEAR(halves.GetFreeDistance(0.2, {5.0, 0.0}), 8.1, 0.3);
}

// Everything on the plan is where it should be, whatever the seed is
TEST(FloorPlan, HasClosedRoomsBesideOneCorridor) {
  projectairsim::PlanSizes sizes{1.65, 7.0, 10.0, 3.0, 5.6, 3.2, 5};
  int drawn = 0;
  for (int seed = 0; seed < 60; ++seed) {
    WorldRandom random(seed, "plan");
    FloorPlan plan;
    if (!plan.Draw(sizes, &random)) continue;
    ++drawn;
    const auto& areas = plan.GetAreas();
    int legs = 0;
    std::set<int> rooms;
    for (size_t i = 0; i < areas.size(); ++i) {
      if (areas[i].number == projectairsim::kCorridor) {
        ++legs;
      } else {
        EXPECT_TRUE(rooms.insert(areas[i].number).second);
      }
      for (size_t j = 0; j < i; ++j) {
        const auto& a = areas[i].block;
        const auto& b = areas[j].block;
        EXPECT_FALSE((a.min().array() < b.max().array()).all() &&
                     (b.min().array() < a.max().array()).all())
            << "areas " << i << " and " << j << " with seed " << seed;
      }
    }
    EXPECT_EQ(legs, 6);
    EXPECT_GE(rooms.size(), 6u);
    EXPECT_EQ(*rooms.begin(), 1);
    EXPECT_EQ(*rooms.rbegin(), static_cast<int>(rooms.size()));

    // The walls around a room are as long as its edges, and one of them is at
    // the corridor and long enough for a door
    std::map<int, int> lengths, at_corridor;
    for (const auto& wall : plan.FindWalls()) {
      ASSERT_NE(wall.before, wall.after);
      ASSERT_LT(wall.from, wall.to);
      lengths[wall.before] += wall.to - wall.from;
      lengths[wall.after] += wall.to - wall.from;
      if (std::min(wall.before, wall.after) == projectairsim::kCorridor) {
        int& longest = at_corridor[std::max(wall.before, wall.after)];
        longest = std::max(longest, wall.to - wall.from);
      }
    }
    for (const auto& area : areas) {
      if (area.number == projectairsim::kCorridor) continue;
      EXPECT_EQ(lengths[area.number], 2 * area.block.sizes().sum())
          << "room " << area.number << " with seed " << seed;
      EXPECT_GE(at_corridor[area.number] * projectairsim::kPlanUnit,
                area.number <= 2 ? 1.65 : 3.2)
          << "room " << area.number << " with seed " << seed;
    }
  }
  EXPECT_GE(drawn, 50);
}
