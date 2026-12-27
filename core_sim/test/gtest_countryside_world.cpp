// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Tests for the countryside with a landing strip. What it has in common with
// the field is in the tests of FarmLand.

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include "core_sim/world/world_generator.hpp"
#include "farm_land_test.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

using Eigen::AlignedBox2d;
using Eigen::AlignedBox3d;
using Eigen::Vector2d;
using Eigen::Vector3d;
using farm_land_test::GetDistanceToSegment;
using farm_land_test::GetHeightOver;
using farm_land_test::GetKind;
using farm_land_test::GetPoints;
using farm_land_test::GetShare;
using farm_land_test::IsBuilding;
using nlohmann::json;
using projectairsim::GeneratedWorld;
using projectairsim::WorldThing;

namespace {

constexpr double kStripStart = -20.0;  // m to the north of the start

GeneratedWorld Make(json settings, const std::vector<Vector3d>& robots = {}) {
  settings["type"] = "countryside";
  return projectairsim::MakeWorld(settings, robots, 0.9);
}

// As small as it can be, which takes less time
GeneratedWorld MakeSmall(json settings,
                         const std::vector<Vector3d>& robots = {}) {
  settings["length"] = settings["width"] = 1200.0;
  return Make(settings, robots);
}

double GetStripEnd(const GeneratedWorld& world) {
  return kStripStart + world.settings["strip-length"].get<double>();
}

// The land at the strip and in front of both ends, up to `side` m beside it
AlignedBox2d GetApproach(const GeneratedWorld& world, double side) {
  const double half = 0.5 * world.settings["strip-width"].get<double>() + side;
  const double ahead = 0.07 * world.settings["length"].get<double>();
  return {Vector2d(kStripStart - ahead, -half),
          Vector2d(GetStripEnd(world) + ahead, half)};
}

// Everything that somebody sees of a thing
AlignedBox3d GetSeenBox(const GeneratedWorld& world, const WorldThing& thing) {
  AlignedBox3d box;
  for (const auto& mesh : world.models[thing.model].looks[0])
    for (const auto& point : mesh.points)
      box.extend(thing.place +
                 thing.turn * (thing.size * point.cast<double>()));
  return box;
}

std::vector<WorldThing> GetThings(const GeneratedWorld& world,
                                  const std::string& kind) {
  std::vector<WorldThing> things;
  for (const WorldThing& thing : world.things)
    if (GetKind(thing.name) == kind) things.push_back(thing);
  return things;
}

// The rows of trees that are in the way behind the northern end
std::vector<WorldThing> GetEndTrees(const GeneratedWorld& world) {
  const double end = GetStripEnd(world);
  std::vector<WorldThing> trees;
  for (const WorldThing& tree : GetThings(world, "Tree"))
    if (tree.place.x() > end + 50.0 && tree.place.x() < end + 80.0 &&
        std::abs(tree.place.y()) < 62.0)
      trees.push_back(tree);
  return trees;
}

// Nothing is on the strip or over it, nor in front of its ends. Beside it is a
// lot of room, except at the hangar. Only the trees behind it are in the way.
void ExpectFreeApproach(const GeneratedWorld& world) {
  for (const WorldThing& thing : world.things) {
    const std::string kind = GetKind(thing.name);
    const AlignedBox3d box = GetSeenBox(world, thing);
    if (kind == "Runway" ||
        (kind == "Tree" && box.min().x() > GetStripEnd(world) + 50.0))
      continue;
    EXPECT_FALSE(
        GetApproach(world, kind == "Hangar" ? 9.0 : 40.0)
            .intersects(AlignedBox2d(box.min().head<2>(), box.max().head<2>())))
        << thing.name;
  }
}

}  // namespace

TEST(CountrysideWorld, HasAFlatStripWithNothingOnIt) {
  for (const json& settings : {json{{"seed", 1}, {"difficulty", 0.0}},
                               json{{"seed", 2}, {"difficulty", 1.0}},
                               json{{"seed", 3},
                                    {"difficulty", 1.0},
                                    {"hill-height", 60},
                                    {"trees", 50},
                                    {"strip-length", 400},
                                    {"strip-width", 30}}}) {
    const GeneratedWorld world = Make(settings);
    SCOPED_TRACE(world.settings.dump());
    const AlignedBox2d approach = GetApproach(world, 40.0);
    for (double x = approach.min().x(); x <= approach.max().x(); x += 2.5)
      for (double y = approach.min().y(); y <= approach.max().y(); y += 2.5)
        ASSERT_NEAR(world.ground.GetDepth(x, y), 0.0, 0.005) << x << " " << y;

    const auto strips = GetThings(world, "Runway");
    ASSERT_EQ(strips.size(), 1u);
    EXPECT_TRUE(world.models[strips[0].model].solids.empty());
    const AlignedBox3d strip = GetSeenBox(world, strips[0]);
    const double half = 0.5 * world.settings["strip-width"].get<double>();
    EXPECT_LT((strip.min().head<2>() - Vector2d(kStripStart, -half)).norm(),
              0.01);
    EXPECT_LT(
        (strip.max().head<2>() - Vector2d(GetStripEnd(world), half)).norm(),
        0.01);
    EXPECT_GT(strip.min().z(), -0.03) << "Nobody trips over it";
    EXPECT_LT(strip.max().z(), 0.0) << "It lies on the grass";
    const auto& meshes = world.models[strips[0].model].looks[0];
    std::map<std::string, AlignedBox3d> parts;
    for (const auto& mesh : meshes)
      for (const auto& point : mesh.points)
        parts[mesh.material].extend(point.cast<double>());
    EXPECT_LT(parts["paint_white"].max().z(),
              parts["asphalt"].min().z() - 0.003)
        << "The paint lies on the asphalt";

    ExpectFreeApproach(world);
  }
}

TEST(CountrysideWorld, HasTreesBehindTheStrip) {
  for (double height : {0.0, 4.0, 18.0, 30.0}) {
    const GeneratedWorld world =
        MakeSmall({{"seed", 4}, {"end-tree-height", height}, {"woods", 0}});
    SCOPED_TRACE(height);
    const auto trees = GetEndTrees(world);
    if (height == 0.0) {
      const AlignedBox2d approach = GetApproach(world, 10.0);
      for (const WorldThing& tree : trees)
        EXPECT_FALSE(approach.contains(tree.place.head<2>())) << tree.name;
      continue;
    }
    double highest = 0.0;
    std::vector<double> sides;
    for (const WorldThing& tree : trees) {
      const double top = tree.place.z() - GetSeenBox(world, tree).min().z();
      highest = std::max(highest, top);
      if (std::abs(tree.place.y()) > 20.0) continue;  // could be another one
      EXPECT_GT(top, 0.84 * height) << tree.name;
      EXPECT_NEAR(GetHeightOver(world, tree.place), 0.0, 0.01);
    }
    EXPECT_LT(highest, 1.001 * height);
    EXPECT_GT(highest, 0.97 * height);
    // Nobody gets through between them
    for (double side = -58.0; side <= 58.0; side += 1.0)
      EXPECT_TRUE(std::any_of(trees.begin(), trees.end(),
                              [&](const WorldThing& tree) {
                                return std::abs(tree.place.y() - side) < 2.5;
                              }))
          << side;
  }
}

TEST(CountrysideWorld, HasAHangarBesideTheStrip) {
  int on_the_right = 0;
  constexpr int kSeeds = 8;
  for (int seed = 0; seed < kSeeds; ++seed) {
    const GeneratedWorld world = MakeSmall({{"seed", seed},
                                            {"trees", 0},
                                            {"woods", 0},
                                            {"buildings", 0},
                                            {"hill-height", 60}});
    SCOPED_TRACE(seed);
    const auto hangars = GetThings(world, "Hangar");
    ASSERT_EQ(hangars.size(), 1u);
    const WorldThing& hangar = hangars[0];
    const double side = hangar.place.y() > 0.0 ? 1.0 : -1.0;
    on_the_right += side > 0.0;
    const double half = 0.5 * world.settings["strip-width"].get<double>();
    AlignedBox3d box;
    for (const Vector3d& point : GetPoints(world, hangar)) box.extend(point);
    const double nearest =
        std::min(std::abs(box.min().y()), std::abs(box.max().y())) - half;
    EXPECT_GT(nearest, 9.0);
    EXPECT_LT(nearest, 12.0);
    EXPECT_GT(box.min().x(), kStripStart);
    EXPECT_LT(box.max().x(), 40.0);
    for (double x : {box.min().x(), box.center().x(), box.max().x()})
      for (double y : {box.min().y(), box.center().y(), box.max().y()})
        EXPECT_NEAR(world.ground.GetDepth(x, y), 0.0, 0.05) << x << " " << y;
    // Its gate opens to the strip
    const Vector3d front = hangar.turn * Vector3d::UnitX();
    EXPECT_NEAR(front.y(), -side, 1e-6);
  }
  EXPECT_GT(on_the_right, 0);
  EXPECT_LT(on_the_right, kSeeds);
}

TEST(CountrysideWorld, KeepsRoadAndFarmsAwayFromTheStrip) {
  // Also with the largest strip in the smallest world
  for (int seed = 1; seed <= 6; ++seed) {
    const GeneratedWorld world = MakeSmall({{"seed", seed},
                                            {"strip-length", 0.4 * 1200},
                                            {"strip-width", 40},
                                            {"trees", 0},
                                            {"woods", 0},
                                            {"buildings", 60}});
    SCOPED_TRACE(seed);
    const AlignedBox2d approach = GetApproach(world, 15.0);
    for (double x = approach.min().x(); x <= approach.max().x(); x += 1.0)
      for (double y = approach.min().y(); y <= approach.max().y(); y += 1.0)
        ASSERT_EQ(GetShare(world, "asphalt", x, y), 0.0) << x << " " << y;
    int buildings = 0;
    for (const WorldThing& thing : world.things) {
      if (!IsBuilding(thing.name)) continue;
      ++buildings;
      EXPECT_GT(approach.exteriorDistance(Vector2d(thing.place.head<2>())),
                85.0)
          << thing.name;
    }
    EXPECT_GT(buildings, 25);
    ExpectFreeApproach(world);
  }
}

TEST(CountrysideWorld, HasFarmsFarFromEachOther) {
  int buildings = 0, alone = 0, farms = 0;
  for (int seed = 1; seed <= 3; ++seed) {
    const GeneratedWorld world =
        Make({{"seed", seed}, {"trees", 0}, {"woods", 0}, {"buildings", 20}});
    std::vector<Vector2d> places;
    for (const WorldThing& thing : world.things)
      if (IsBuilding(thing.name)) places.push_back(thing.place.head<2>());
    buildings += static_cast<int>(places.size());
    std::vector<Vector2d> middles;
    for (const Vector2d& place : places) {
      alone +=
          std::none_of(places.begin(), places.end(), [&](const auto& other) {
            return other != place && (other - place).norm() < 60.0;
          });
      if (std::all_of(middles.begin(), middles.end(), [&](const auto& other) {
            return (other - place).norm() > 150.0;
          }))
        middles.push_back(place);
    }
    farms += static_cast<int>(middles.size());
  }
  EXPECT_GT(buildings, 50);
  EXPECT_LT(alone, 0.15 * buildings);
  EXPECT_GE(farms, 3 * 4);
  EXPECT_LE(farms, 3 * 6);
}

TEST(CountrysideWorld, HasWoods) {
  const auto get_trees = [](double woods, GeneratedWorld* world) {
    *world = Make(
        {{"seed", 5}, {"trees", 0}, {"woods", woods}, {"end-tree-height", 0}});
    // Without the forest around everything
    AlignedBox2d inside(world->area.min().head<2>(),
                        world->area.max().head<2>());
    inside.min().array() += 30.0;
    inside.max().array() -= 30.0;
    std::vector<Vector2d> trees;
    for (const WorldThing& tree : GetThings(*world, "Tree"))
      if (inside.contains(tree.place.head<2>()))
        trees.push_back(tree.place.head<2>());
    return trees;
  };
  GeneratedWorld world;
  EXPECT_TRUE(get_trees(0.0, &world).empty());
  const auto trees = get_trees(0.25, &world);
  // One for every 64 m^2 of wood
  const double hectares = world.area.sizes().head<2>().prod() / 1e4;
  EXPECT_GT(trees.size(), 0.15 * hectares * 156);
  EXPECT_LT(trees.size(), 0.35 * hectares * 156);
  int alone = 0, on_meadow = 0;
  for (size_t i = 0; i < trees.size(); i += 7) {
    int others = 0;
    for (const Vector2d& other : trees)
      others += (other - trees[i]).norm() < 20.0;
    alone += others < 4;
    on_meadow += GetShare(world, "soil", trees[i].x(), trees[i].y()) < 0.05;
  }
  EXPECT_LT(alone, 0.02 * trees.size() / 7);
  EXPECT_LT(on_meadow, 0.05 * trees.size() / 7) << "There is no lawn in them";
}

TEST(CountrysideWorld, LeadsAroundEverythingInALargeBow) {
  for (int seed = 1; seed <= 4; ++seed) {
    const GeneratedWorld world =
        Make({{"seed", seed}, {"difficulty", seed % 2}});
    double nearest = std::numeric_limits<double>::infinity();
    for (const WorldThing& thing : world.things) {
      double to_route = std::numeric_limits<double>::infinity();
      for (size_t i = 1; i < world.route.size(); ++i)
        to_route = std::min(to_route,
                            GetDistanceToSegment(thing.place.head<2>(),
                                                 world.route[i - 1].head<2>(),
                                                 world.route[i].head<2>()));
      if (to_route > 20.0) continue;
      double highest = 0.0;
      for (const Vector3d& point : GetPoints(world, thing))
        highest = std::max(highest, GetHeightOver(world, point));
      if (highest > 10.0) nearest = std::min(nearest, to_route);
    }
    EXPECT_GT(nearest, 8.0) << seed;
    EXPECT_GT(world.measures.narrowest_gap, 20.0) << seed;
  }
}

TEST(CountrysideWorld, HasAShorterStripAndHigherTreesIfItIsHarder) {
  const GeneratedWorld easy = Make({{"seed", 6}, {"difficulty", 0.0}});
  const GeneratedWorld hard = Make({{"seed", 6}, {"difficulty", 1.0}});
  const auto get_top = [](const GeneratedWorld& world) {
    double top = 0.0;
    for (const WorldThing& tree : GetEndTrees(world))
      if (std::abs(tree.place.y()) < 20.0)
        top = std::max(top, -GetSeenBox(world, tree).min().z());
    return top;
  };
  const auto get_hills = [](const GeneratedWorld& world) {
    const auto [low, high] = std::minmax_element(world.ground.depths.begin(),
                                                 world.ground.depths.end());
    return *high - *low;
  };
  EXPECT_NEAR(GetStripEnd(easy), 280.0, 0.1);
  EXPECT_NEAR(GetStripEnd(hard), 100.0, 0.1);
  EXPECT_NEAR(get_top(easy), 4.0, 0.2);
  EXPECT_NEAR(get_top(hard), 18.0, 0.6);
  EXPECT_GT(get_hills(hard), 1.8 * get_hills(easy));
  EXPECT_GT(GetThings(hard, "Tree").size(), GetThings(easy, "Tree").size());
  EXPECT_LT(hard.measures.free_distance, 0.8 * easy.measures.free_distance);
  EXPECT_TRUE(easy.movers.empty());
}

TEST(CountrysideWorld, HasPeopleWhoCrossTheStrip) {
  const GeneratedWorld world =
      MakeSmall({{"seed", 7}, {"people", 6}, {"trees", 2}});
  int people = 0, crossings = 0;
  for (const auto& mover : world.movers) {
    if (mover.name.find("Person") != 0) continue;
    ++people;
    bool was_on_it = false;
    for (const Vector3d& place : mover.places) {
      EXPECT_GT(place.x(), -45.0);
      EXPECT_LT(place.x(), 105.0);
      EXPECT_LT(std::abs(place.y()), 55.0);
      const bool is_on_it = std::abs(place.y()) < 6.0;
      crossings += is_on_it && !was_on_it;
      was_on_it = is_on_it;
    }
  }
  EXPECT_EQ(people, 6);
  EXPECT_GT(crossings, 3);
}

TEST(CountrysideWorld, HasOtherDronesOnLongRounds) {
  const GeneratedWorld world = MakeSmall(
      {{"seed", 7}, {"other-drones", 8}, {"other-drones-speed", 3.0}});
  int drones = 0;
  for (const auto& mover : world.movers) {
    if (mover.name.find("OtherDrone") != 0) continue;
    ++drones;
    double length = 0.0;
    for (size_t i = 1; i < mover.places.size(); ++i)
      length += (mover.places[i] - mover.places[i - 1]).norm();
    EXPECT_GT(length, 35.0) << mover.name;
    EXPECT_GT(length / mover.times.back(), 2.0) << "It rarely slows down";
  }
  EXPECT_EQ(drones, 8);
}

TEST(CountrysideWorld, HasRoomForRobotsOnTheStrip) {
  const std::vector<Vector3d> robots = {
      Vector3d::Zero(), {60.0, 0.0, 0.0}, {15.0, 18.0, 0.0}, {0.0, -18.0, 0.0}};
  for (int seed = 0; seed < 4; ++seed) {
    const GeneratedWorld world =
        MakeSmall({{"seed", seed}, {"difficulty", 1.0}}, robots);
    EXPECT_EQ(GetThings(world, "Runway").size(), 1u);
    for (const Vector3d& robot : robots) {
      EXPECT_NEAR(world.ground.GetDepth(robot.x(), robot.y()), 0.0, 0.05);
      for (const WorldThing& thing : world.things)
        for (const Vector3d& point : GetPoints(world, thing))
          ASSERT_GT((point - robot).head<2>().norm(), 1.5) << thing.name;
      for (const auto& mover : world.movers)
        for (const Vector3d& place : mover.places)
          ASSERT_GT((place - robot).head<2>().norm(), 1.5) << mover.name;
    }
  }
}

TEST(CountrysideWorld, CanBeSmallLargeOrEmpty) {
  const GeneratedWorld small = MakeSmall({{"seed", 8}, {"difficulty", 1.0}});
  const GeneratedWorld large = Make(
      {{"seed", 8}, {"length", 3000}, {"width", 3000}, {"difficulty", 0.5}});
  const GeneratedWorld empty = MakeSmall({{"seed", 8},
                                          {"trees", 0},
                                          {"woods", 0},
                                          {"buildings", 0},
                                          {"end-tree-height", 0},
                                          {"hill-height", 0}});
  for (const GeneratedWorld* world : {&small, &large, &empty}) {
    EXPECT_FALSE(world->route.empty());
    const double length = world->settings["length"].get<double>();
    EXPECT_NEAR(world->goal.x(), 0.75 * length, 1.0);
    // The ground goes on around the area
    const double end = world->ground.place.x() +
                       (world->ground.count - 1) * world->ground.step;
    EXPECT_GT(end, world->area.max().x() + 50.0);
  }
  for (const WorldThing& thing : empty.things)
    EXPECT_FALSE(IsBuilding(thing.name)) << thing.name;
  const auto [low, high] = std::minmax_element(empty.ground.depths.begin(),
                                               empty.ground.depths.end());
  EXPECT_LT(*high - *low, 0.5);
}
