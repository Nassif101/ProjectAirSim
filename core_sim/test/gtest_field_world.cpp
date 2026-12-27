// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.
// Tests for worlds with fields, farms and a road

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "core_sim/transforms/transform_utils.hpp"
#include "core_sim/world/world_generator.hpp"
#include "farm_land_test.hpp"
#include "gtest/gtest.h"
#include "world/building_models.hpp"
#include "world/landscape.hpp"
#include "world/world_random.hpp"

namespace projectairsim = microsoft::projectairsim;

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
using projectairsim::Landscape;
using projectairsim::LandscapeSettings;
using projectairsim::Parcels;
using projectairsim::RingRoad;
using projectairsim::WorldRandom;
using projectairsim::WorldThing;

namespace {

GeneratedWorld MakeField(int seed, double difficulty) {
  return projectairsim::MakeWorld(
      {{"type", "field"}, {"seed", seed}, {"difficulty", difficulty}}, {}, 0.9);
}

}  // namespace

// All worlds with farms, and as difficult as they get
class FarmLand : public testing::TestWithParam<std::string> {
 protected:
  static GeneratedWorld Make(int seed,
                             const std::vector<Vector3d>& robots = {}) {
    return projectairsim::MakeWorld(
        {{"type", GetParam()}, {"seed", seed}, {"difficulty", 1.0}}, robots,
        0.9);
  }
  static bool IsLarge() { return GetParam() == "countryside"; }
  static int GetSeeds() { return IsLarge() ? 2 : 4; }
};

INSTANTIATE_TEST_SUITE_P(Types, FarmLand,
                         testing::Values("field", "countryside"),
                         [](const auto& type) { return type.param; });

TEST(RingRoad, TellsHowFarAPlaceIsAway) {
  int near_ones = 0;
  for (int seed = 0; seed < 6; ++seed) {
    WorldRandom random(seed, "test");
    const Vector2d middle(100.0, -20.0);
    const Vector2d radii(66.0, seed % 2 == 0 ? 60.0 : 20.0);
    const RingRoad road(middle, radii, 1.0, &random);
    const std::vector<Vector2d>& places = road.GetPlaces();
    const size_t count = places.size();
    for (size_t i = 0; i < count; ++i) {
      const double step = (places[(i + 1) % count] - places[i]).norm();
      ASSERT_NEAR(step, 2.0, 0.1);
      const Vector2d inside = middle - places[i];
      if (seed % 2 == 0)
        ASSERT_GT(road.GetRight(i).dot(inside), 0.0) << "It goes clockwise";
    }
    for (int i = 0; i < 2000; ++i) {
      const double north = random.Get(-20.0, 220.0);
      const Vector2d place(north, random.Get(-140.0, 100.0));
      double nearest = RingRoad::kFar;
      for (size_t k = 0; k < count; ++k) {
        nearest = std::min(
            nearest,
            GetDistanceToSegment(place, places[k], places[(k + 1) % count]));
      }
      double along = -1.0;
      ASSERT_NEAR(road.GetDistance(place, &along), nearest, 1e-9);
      if (nearest == RingRoad::kFar) continue;
      ++near_ones;
      const size_t number = static_cast<size_t>(along) % count;
      const Vector2d on_road =
          places[number] + (along - std::floor(along)) *
                               (places[(number + 1) % count] - places[number]);
      ASSERT_NEAR((on_road - place).norm(), nearest, 1e-9);
    }
  }
  EXPECT_GT(near_ones, 3000);
}

TEST(Parcels, KnowTheirBorders) {
  WorldRandom random(3, "test");
  const Vector2d middle(50.0, 10.0);
  const Parcels parcels(middle, 200.0, 50.0, 0.0, &random);
  const auto borders = parcels.GetBorders();
  std::map<int, int> kinds;
  for (int i = 0; i < 4000; ++i) {
    const double angle = random.Get(-M_PI, M_PI), far_away = random.Get(0, 200);
    const Vector2d place =
        middle + far_away * Vector2d(std::cos(angle), std::sin(angle));
    double nearest = std::numeric_limits<double>::infinity();
    for (const Parcels::Border& border : borders)
      nearest = std::min(nearest,
                         GetDistanceToSegment(place, border.from, border.to));
    double to_border = -1.0;
    ++kinds[parcels.GetKind(place, &to_border)];
    ASSERT_NEAR(to_border, nearest, 1e-9) << place;
  }
  EXPECT_EQ(kinds.size(), 3u);
  for (const auto& [kind, count] : kinds) EXPECT_GT(count, 400) << kind;
}

TEST(Landscape, HasARoadWithoutSteepPlaces) {
  LandscapeSettings settings;
  settings.area.min() << -5.0, -100.0;
  settings.area.max() << 205.0, 100.0;
  settings.hill_height = 12.0;
  settings.goal << 200.0, 0.0;
  settings.road_middle << 100.0, 0.0;
  settings.road_radii << 66.0, 66.0;
  settings.line_place << 100.0, 0.0;
  settings.line_heading = 1.5;
  settings.buildings = 14;
  for (int seed = 1; seed <= 5; ++seed) {
    const Landscape landscape(settings, seed, {});
    const auto& places = landscape.GetRoad().GetPlaces();
    double lowest = 1e9, highest = -1e9;
    for (size_t i = 0; i < places.size(); ++i) {
      const Vector2d right = landscape.GetRoad().GetRight(i);
      const double height = landscape.GetHeight(places[i]);
      for (double side : {-2.7, 2.7})
        EXPECT_NEAR(landscape.GetHeight(places[i] + side * right), height,
                    0.06);
      const double next = landscape.GetHeight(places[(i + 1) % places.size()]);
      EXPECT_LT(std::abs(next - height) / 2.0, 0.15) << "It climbs too much";
      lowest = std::min(lowest, height);
      highest = std::max(highest, height);
    }
    EXPECT_GT(highest - lowest, 2.0) << "But it goes over the hills";
  }
}

TEST(Buildings, HaveNoWindowWhereTheDoorIs) {
  int windows = 0;
  for (int seed = 1; seed <= 40; ++seed) {
    WorldRandom random(seed, "test");
    const auto house = projectairsim::MakeHouse(&random);
    AlignedBox3d door;
    std::vector<AlignedBox3d> panes;
    for (const auto& mesh : house.model.looks[0]) {
      for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
        AlignedBox3d box;
        for (size_t k = i; k < i + 3; ++k)
          box.extend(mesh.points[mesh.triangles[k]].cast<double>());
        if (mesh.material == "wood_dark") door.extend(box);
        if (mesh.material == "window") panes.push_back(box);
      }
    }
    EXPECT_NEAR(door.sizes().y(), 1.0, 0.2);
    for (AlignedBox3d& pane : panes) {
      if (pane.max().x() < door.min().x() - 0.2) continue;  // another wall
      ++windows;
      pane.min() -= Vector3d(1.0, 0.1, 0.1);
      pane.max() += Vector3d(1.0, 0.1, 0.1);
      EXPECT_FALSE(pane.intersects(door)) << seed;
    }
  }
  EXPECT_GT(windows, 100);
}

TEST(Buildings, HaveAWideGateInAHangar) {
  const auto hangar = projectairsim::MakeHangar();
  AlignedBox3d gate, all;
  for (const auto& mesh : hangar.model.looks[0]) {
    for (const auto& point : mesh.points) {
      all.extend(point.cast<double>());
      if (mesh.material == "sheet_green") gate.extend(point.cast<double>());
    }
  }
  EXPECT_GT(gate.sizes().y(), 10.0);
  EXPECT_GT(gate.sizes().z(), 3.5);
  EXPECT_LT(gate.sizes().x(), 0.2);
  EXPECT_GT(gate.min().x(), all.max().x() - 0.6) << "It is in front";
  EXPECT_NEAR(gate.max().z(), 0.0, 0.1) << "It reaches the ground";
}

TEST(FieldWorld, HasNoCliffs) {
  for (double hill_height : {12.0, 40.0}) {
    for (int seed = 1; seed <= 6; ++seed) {
      const GeneratedWorld world =
          projectairsim::MakeWorld({{"type", "field"},
                                    {"seed", seed},
                                    {"hill-height", hill_height},
                                    {"buildings", hill_height > 20.0 ? 60 : 14},
                                    {"trees", 0}},
                                   {}, 0.9);
      const auto& ground = world.ground;
      const auto get_depth = [&](int row, int column) {
        return ground.depths.at(row * ground.count + column);
      };
      double steepest = 0.0;
      for (int row = 0; row + 1 < ground.count; ++row) {
        for (int column = 0; column + 1 < ground.count; ++column) {
          const double depth = get_depth(row, column);
          const Vector2d climb(get_depth(row + 1, column) - depth,
                               get_depth(row, column + 1) - depth);
          steepest = std::max(steepest, climb.norm() / ground.step);
        }
      }
      EXPECT_LT(steepest, hill_height > 20.0 ? 1.9 : 1.5) << seed;
      // It lies in a plain
      const int last = ground.count - 1;
      for (int i = 0; i <= last; ++i)
        for (float depth : {get_depth(0, i), get_depth(last, i),
                            get_depth(i, 0), get_depth(i, last)})
          ASSERT_NEAR(depth, ground.depths[0], 0.001);
    }
  }
}

TEST_P(FarmLand, KeepsTheRoadFree) {
  std::set<std::string> kinds;
  for (int seed = 1; seed <= GetSeeds(); ++seed) {
    const GeneratedWorld world = Make(seed);
    for (const WorldThing& thing : world.things) {
      kinds.insert(GetKind(thing.name));
      for (const Vector3d& point : GetPoints(world, thing)) {
        // A van and what is on its roof fits below the trees
        if (GetHeightOver(world, point) > 3.0) continue;
        ASSERT_LT(GetShare(world, "asphalt", point.x(), point.y()), 0.3)
            << thing.name << " in " << seed;
      }
      if (GetKind(thing.name) != "Tree") continue;
      for (double angle = 0.0; angle < 6.0; angle += 0.25 * M_PI) {
        const Vector2d next = thing.place.head<2>() +
                              3.0 * Vector2d(std::cos(angle), std::sin(angle));
        ASSERT_LT(GetShare(world, "asphalt", next.x(), next.y()), 0.3)
            << thing.name << " hangs over the road in " << seed;
      }
    }
  }
  for (const char* kind :
       {"House", "Barn", "Garage", "Silo", "Fence", "Mast", "Cable", "Tree",
        "Bush", "Car", "Van", "Tractor", "Strawbale"})
    EXPECT_EQ(kinds.count(kind), 1u) << kind;
}

TEST_P(FarmLand, HasAForestAroundEverything) {
  const GeneratedWorld world = Make(1);
  std::vector<Vector2d> trees;
  for (const WorldThing& thing : world.things)
    if (GetKind(thing.name) == "Tree") trees.push_back(thing.place.head<2>());
  // Along all four sides of what there is to fly in
  for (int axis : {0, 1}) {
    const int along = 1 - axis;
    for (const double out : {-1.0, 1.0}) {
      const double border =
          out > 0.0 ? world.area.max()[axis] : -world.area.min()[axis];
      for (double from = world.area.min()[along];
           from + 40.0 < world.area.max()[along]; from += 40.0) {
        EXPECT_GE(std::count_if(trees.begin(), trees.end(),
                                [&](const Vector2d& tree) {
                                  return out * tree[axis] > border &&
                                         tree[along] > from &&
                                         tree[along] < from + 40.0;
                                }),
                  4)
            << axis << " " << out << " " << from;
      }
    }
  }
}

TEST_P(FarmLand, HasBuildingsOnLevelGroundNextToTheRoad) {
  int count = 0;
  for (int seed = 1; seed <= GetSeeds(); ++seed) {
    const GeneratedWorld world = Make(seed);
    for (const WorldThing& thing : world.things) {
      if (!IsBuilding(thing.name)) continue;
      ++count;
      SCOPED_TRACE(thing.name + " in " + std::to_string(seed));
      AlignedBox3d box;
      for (const auto& solid : world.models[thing.model].solids)
        for (const Vector3d& point : solid.points) box.extend(point);
      const Vector3d half = 0.5 * box.sizes();
      for (double ahead : {-1.0, -0.5, 0.0, 0.5, 1.0}) {
        for (double side : {-1.0, -0.5, 0.0, 0.5, 1.0}) {
          const Vector3d foot =
              thing.place +
              thing.turn * Vector3d(ahead * half.x(), side * half.y(), 0.0);
          EXPECT_NEAR(GetHeightOver(world, foot), 0.0, 0.03);
        }
      }
      // Its front looks at the road, and nothing is in between
      double to_road = half.x();
      while (to_road < 30.0) {
        const Vector3d ahead =
            thing.place + thing.turn * (to_road * Vector3d::UnitX());
        const double asphalt = GetShare(world, "asphalt", ahead.x(), ahead.y());
        if (asphalt > 0.5) break;
        EXPECT_GT(asphalt + GetShare(world, "soil", ahead.x(), ahead.y()), 0.6)
            << "No grass on the way to it";
        to_road += 0.25;
      }
      EXPECT_GT(to_road - half.x(), 3.0);
      EXPECT_LT(to_road - half.x(), 11.0);
    }
  }
  EXPECT_GT(count, IsLarge() ? 32 : 45) << "There is room for most of them";
}

TEST_P(FarmLand, HasNothingInsideOfABuilding) {
  for (int seed = 1; seed <= GetSeeds(); ++seed) {
    const GeneratedWorld world = Make(seed);
    for (const WorldThing& building : world.things) {
      if (!IsBuilding(building.name)) continue;
      AlignedBox3d box;
      for (const auto& solid : world.models[building.model].solids)
        for (const Vector3d& point : solid.points) box.extend(point);
      box.min() -= Vector3d(0.1, 0.1, 0.0);
      box.max() += Vector3d(0.1, 0.1, 0.0);
      for (const WorldThing& thing : world.things) {
        if (thing.name == building.name ||
            (thing.place - building.place).norm() > 60.0)
          continue;
        for (const Vector3d& point : GetPoints(world, thing))
          ASSERT_FALSE(box.contains(building.turn.conjugate() *
                                    (point - building.place)))
              << thing.name << " in " << building.name << " of " << seed;
      }
    }
  }
}

TEST_P(FarmLand, HasCablesFromMastToMast) {
  for (int seed = 1; seed <= GetSeeds(); ++seed) {
    const GeneratedWorld world = Make(seed);
    std::vector<Vector3d> hooks;  // the middle of the upper end of each one
    int cables = 0, masts = 0;
    for (const WorldThing& thing : world.things) {
      if (GetKind(thing.name) != "Mast") continue;
      ++masts;
      std::map<long, AlignedBox3d> parts;
      for (const auto& mesh : world.models[thing.model].looks[0]) {
        if (mesh.material != "ceramic") continue;
        for (const auto& point : mesh.points)
          parts[std::lround(point.y())].extend(point.cast<double>());
      }
      EXPECT_EQ(parts.size(), 3u);
      for (const auto& [side, box] : parts) {
        Vector3d top = box.center();
        top.z() = box.min().z();
        hooks.push_back(thing.place + thing.turn * top);
      }
    }
    const auto expect_hook = [&](const WorldThing& thing, const Vector3d& end) {
      double nearest = std::numeric_limits<double>::infinity();
      for (const Vector3d& hook : hooks)
        nearest =
            std::min(nearest, (thing.place + thing.turn * end - hook).norm());
      EXPECT_LT(nearest, 0.03) << thing.name << " in " << seed;
    };
    for (const WorldThing& thing : world.things) {
      if (GetKind(thing.name) != "Cable") continue;
      ++cables;
      const auto& solids = world.models[thing.model].solids;
      ASSERT_EQ(solids.size() % 3, 0u);
      const size_t pieces = solids.size() / 3;
      for (size_t i = 0; i < 3; ++i) {
        expect_hook(thing, solids[i * pieces].points.front());
        expect_hook(thing, solids[(i + 1) * pieces - 1].points.back());
      }
      const Vector3d hangs = solids[pieces / 2].points.front();
      EXPECT_GT(hangs.z(), 0.2 + 0.5 * (solids[0].points.front().z() +
                                        solids[pieces - 1].points.back().z()));
      for (const Vector3d& point : GetPoints(world, thing))
        EXPECT_GT(GetHeightOver(world, point), 5.0) << "Vans fit below it";
    }
    EXPECT_EQ(cables, masts - 1);
    EXPECT_GE(masts, 6);
  }
}

TEST(FieldWorld, HasMoreMastsOnSteepHills) {
  int masts = 0;
  for (int seed = 1; seed <= 12; ++seed) {
    const GeneratedWorld world = projectairsim::MakeWorld(
        {{"type", "field"}, {"seed", seed}, {"hill-height", 30}, {"trees", 0}},
        {}, 0.9);
    for (const WorldThing& thing : world.things) {
      masts += GetKind(thing.name) == "Mast";
      if (GetKind(thing.name) != "Cable") continue;
      for (const Vector3d& point : GetPoints(world, thing))
        EXPECT_GT(GetHeightOver(world, point), 4.5) << seed;
    }
  }
  EXPECT_GT(masts, 12 * 8.5);
}

TEST_P(FarmLand, HasVehiclesThatStayOnTheirSideOfTheRoad) {
  int count = 0;
  double over_ground = 0.0;  // m, the farthest wheel
  for (int seed = 1; seed <= GetSeeds(); ++seed) {
    const GeneratedWorld world = Make(seed);
    for (const auto& mover : world.movers) {
      if (mover.name[0] != 'C' && mover.name[0] != 'V') continue;
      ++count;
      double fastest = 0.0;
      for (size_t i = 0; i < mover.places.size(); ++i) {
        const Vector3d& place = mover.places[i];
        const Vector2d ahead(std::cos(mover.headings[i]),
                             std::sin(mover.headings[i]));
        const Vector2d right(-ahead.y(), ahead.x());
        const Eigen::Quaterniond turn =
            projectairsim::TransformUtils::ToQuaternion(
                static_cast<float>(mover.rolls[i]),
                static_cast<float>(mover.pitches[i]),
                static_cast<float>(mover.headings[i]))
                .cast<double>();
        for (double front : {-1.35, 1.35}) {
          for (double side : {-0.83, 0.83}) {
            const Vector3d wheel = place + turn * Vector3d(front, side, 0.0);
            ASSERT_GT(GetShare(world, "asphalt", wheel.x(), wheel.y()), 0.5)
                << mover.name << " in " << seed;
            over_ground =
                std::max(over_ground, std::abs(GetHeightOver(world, wheel)));
          }
        }
        // There is more road on the left than on the right
        const Vector2d left = place.head<2>() - 3.2 * right;
        const Vector2d other = place.head<2>() + 3.2 * right;
        ASSERT_GT(GetShare(world, "asphalt", left.x(), left.y()), 0.5);
        ASSERT_LT(GetShare(world, "asphalt", other.x(), other.y()), 0.5);
        if (i == 0) continue;
        fastest = std::max(fastest, (place - mover.places[i - 1]).norm() /
                                        (mover.times[i] - mover.times[i - 1]));
      }
      EXPECT_NEAR(fastest, 12.0, 0.5);
    }
  }
  EXPECT_EQ(count, 3 * GetSeeds());
  EXPECT_LT(over_ground, 0.005);
}

TEST(FieldWorld, LeadsAroundTreesAndNotBelowThem) {
  for (int seed = 1; seed <= 10; ++seed) {
    const GeneratedWorld world = MakeField(seed, seed % 2);
    double nearest = std::numeric_limits<double>::infinity();
    for (const WorldThing& thing : world.things) {
      if (std::abs(thing.place.y()) > 30.0) continue;  // far from the route
      for (const auto& solid : world.models[thing.model].solids) {
        for (size_t i = 0; i < solid.points.size(); ++i) {
          for (size_t j = 0; j <= i; ++j) {
            for (double part : {0.25, 0.5, 1.0}) {
              const Vector3d point =
                  thing.place +
                  thing.turn * (thing.size *
                                (solid.points[i] +
                                 part * (solid.points[j] - solid.points[i])));
              const double height = GetHeightOver(world, point);
              if (height < 2.0 || height > 5.0) continue;
              for (size_t k = 1; k < world.route.size(); ++k)
                nearest = std::min(
                    nearest, GetDistanceToSegment(point.head<2>(),
                                                  world.route[k - 1].head<2>(),
                                                  world.route[k].head<2>()) -
                                 thing.size * solid.radius);
            }
          }
        }
      }
    }
    EXPECT_GT(nearest, 0.8) << seed;
  }
}

TEST(FieldWorld, IsHillierAndFullerIfItIsHarder) {
  int buildings[2] = {}, trees[2] = {};
  double hills[2] = {};
  for (int seed = 1; seed <= 3; ++seed) {
    for (int hard : {0, 1}) {
      const GeneratedWorld world = MakeField(seed, hard);
      for (const WorldThing& thing : world.things) {
        buildings[hard] += IsBuilding(thing.name);
        trees[hard] +=
            GetKind(thing.name) == "Tree" &&
            world.area.contains(thing.place - 5.0 * Vector3d::UnitZ());
      }
      const auto& depths = world.ground.depths;
      const auto [low, high] =
          std::minmax_element(depths.begin(), depths.end());
      hills[hard] += *high - *low;
    }
  }
  EXPECT_EQ(buildings[0], 12);
  EXPECT_GT(buildings[1], 36);
  EXPECT_GT(trees[1], 2 * trees[0]);
  EXPECT_GT(hills[1], 3.0 * hills[0]);
}

TEST_P(FarmLand, KeepsAwayFromRobots) {
  for (int seed = 1; seed <= GetSeeds(); ++seed) {
    // They start where there is something as long as they are not there
    const GeneratedWorld before = Make(seed);
    std::vector<Vector3d> robots = {Vector3d::Zero(),
                                    before.movers[0].places[0]};
    std::set<std::string> kinds;
    for (const WorldThing& thing : before.things)
      if (before.area.contains(thing.place - Vector3d::UnitZ()) &&
          kinds.insert(GetKind(thing.name)).second)
        robots.push_back(thing.place);
    EXPECT_GE(kinds.size(), 9u);

    const GeneratedWorld world = Make(seed, robots);
    for (const Vector3d& robot : robots) {
      for (const WorldThing& thing : world.things) {
        for (const Vector3d& point : GetPoints(world, thing)) {
          if (GetHeightOver(world, point) > 2.0) continue;
          ASSERT_GT((point - robot).head<2>().norm(), 1.5)
              << thing.name << " in " << seed;
        }
      }
      for (const auto& mover : world.movers)
        for (const Vector3d& place : mover.places)
          ASSERT_GT((place - robot).head<2>().norm(), 1.5)
              << mover.name << " in " << seed;
    }
  }
}

TEST(FieldWorld, CanBeSmallLargeOrEmpty) {
  const auto make = [](double length, double width, double trees,
                       int buildings) {
    return projectairsim::MakeWorld({{"type", "field"},
                                     {"seed", 5},
                                     {"length", length},
                                     {"width", width},
                                     {"trees", trees},
                                     {"buildings", buildings}},
                                    {}, 0.9);
  };
  const GeneratedWorld small = make(80.0, 80.0, 10.0, 4);
  const GeneratedWorld large = make(600.0, 300.0, 10.0, 40);
  const GeneratedWorld empty = make(200.0, 200.0, 0.0, 0);
  const auto count = [](const GeneratedWorld& world, const std::string& kind) {
    return std::count_if(
        world.things.begin(), world.things.end(), [&](const WorldThing& thing) {
          return kind == "Building" ? IsBuilding(thing.name)
                                    : GetKind(thing.name) == kind;
        });
  };
  EXPECT_GE(count(small, "Building"), 1);
  EXPECT_GE(count(large, "Building"), 38);
  EXPECT_EQ(count(empty, "Building"), 0);
  EXPECT_EQ(count(empty, "Tree"), 0);
  for (const GeneratedWorld* world : {&small, &large, &empty}) {
    EXPECT_FALSE(world->route.empty());
    // The ground goes on around the area
    const double end = world->ground.place.x() +
                       (world->ground.count - 1) * world->ground.step;
    EXPECT_GT(end, world->area.max().x() + 50.0);
  }
}
