// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Tests of the worlds that the simulator makes itself. Those that need to know
// what a drone hits are in physics/test/gtest_world_obstacles.cpp.

#include <cmath>
#include <set>
#include <string>
#include <vector>

#include "core_sim/error.hpp"
#include "core_sim/world/world_generator.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

using Eigen::Vector3d;
using nlohmann::json;
using projectairsim::GeneratedWorld;
using projectairsim::WorldMesh;

namespace {

GeneratedWorld Make(const json& settings,
                    const std::vector<Vector3d>& robots = {}) {
  return projectairsim::MakeWorld(settings, robots, 0.9);
}

// What an error says, or "" if there is none
std::string GetError(const json& settings) {
  try {
    Make(settings);
  } catch (const projectairsim::Error& error) {
    return error.what();
  }
  return "";
}

bool Contains(const std::string& text, const std::string& part) {
  return text.find(part) != std::string::npos;
}

// How many things with such a name there are in the area for the flight
int Count(const GeneratedWorld& world, const std::string& name) {
  int count = 0;
  for (const auto& thing : world.things) {
    Vector3d place = thing.place;
    place.z() = world.area.center().z();
    if (thing.name.compare(0, name.size(), name) == 0 &&
        world.area.contains(place)) {
      ++count;
    }
  }
  return count;
}

}  // namespace

class EveryWorld : public testing::TestWithParam<std::string> {};

INSTANTIATE_TEST_SUITE_P(Types, EveryWorld,
                         testing::ValuesIn(projectairsim::GetWorldTypes()),
                         [](const auto& info) { return info.param; });

TEST_P(EveryWorld, IsTheSameForTheSameSeed) {
  const json settings = {{"type", GetParam()}, {"seed", 12}};
  const GeneratedWorld a = Make(settings), b = Make(settings);
  EXPECT_EQ(a.Describe(), b.Describe());
  EXPECT_EQ(a.ground.depths, b.ground.depths);
  EXPECT_EQ(a.ground.shares, b.ground.shares);
  ASSERT_EQ(a.models.size(), b.models.size());
  for (size_t i = 0; i < a.models.size(); ++i) {
    ASSERT_EQ(a.models[i].looks.size(), b.models[i].looks.size());
    for (size_t look = 0; look < a.models[i].looks.size(); ++look) {
      const auto& meshes = a.models[i].looks[look];
      const auto& others = b.models[i].looks[look];
      ASSERT_EQ(meshes.size(), others.size());
      for (size_t mesh = 0; mesh < meshes.size(); ++mesh) {
        EXPECT_EQ(meshes[mesh].material, others[mesh].material);
        EXPECT_EQ(meshes[mesh].points, others[mesh].points);
        EXPECT_EQ(meshes[mesh].normals, others[mesh].normals);
        EXPECT_EQ(meshes[mesh].triangles, others[mesh].triangles);
      }
    }
    ASSERT_EQ(a.models[i].solids.size(), b.models[i].solids.size());
    for (size_t solid = 0; solid < a.models[i].solids.size(); ++solid) {
      EXPECT_EQ(a.models[i].solids[solid].points,
                b.models[i].solids[solid].points);
    }
  }
}

TEST_P(EveryWorld, IsAnotherOneForAnotherSeed) {
  const GeneratedWorld a = Make({{"type", GetParam()}, {"seed", 1}});
  const GeneratedWorld b = Make({{"type", GetParam()}, {"seed", 2}});
  EXPECT_NE(a.Describe()["things"], b.Describe()["things"]);
  EXPECT_NE(a.route, b.route);
}

TEST_P(EveryWorld, HasAWayFromTheStartToTheGoal) {
  for (int seed = 0; seed < 12; ++seed) {
    for (double difficulty : {0.0, 0.5, 1.0}) {
      const GeneratedWorld world = Make(
          {{"type", GetParam()}, {"seed", seed}, {"difficulty", difficulty}});
      ASSERT_GE(world.route.size(), 2u);
      EXPECT_LT((world.route.front() - world.start).head<2>().norm(), 0.01);
      EXPECT_LT((world.route.back() - world.goal).norm(), 0.01);
      EXPECT_GT(world.measures.narrowest_gap, 0.9);
      EXPECT_GT(world.measures.free_distance, 0.5);
      double length = 0.0;
      for (size_t i = 0; i < world.route.size(); ++i) {
        EXPECT_TRUE(world.area.contains(world.route[i]));
        EXPECT_LT(world.route[i].z(),
                  0.0 + world.ground.GetDepth(world.route[i].x(),
                                              world.route[i].y()));
        if (i > 0) length += (world.route[i] - world.route[i - 1]).norm();
      }
      EXPECT_NEAR(world.measures.route_length, length, 0.1 * length);
      // At the start the ground is where every scene expects it
      EXPECT_NEAR(world.ground.GetDepth(0.0, 0.0), 0.0, 0.1);
    }
  }
}

TEST_P(EveryWorld, GivesEverythingItsOwnName) {
  const GeneratedWorld world = Make({{"type", GetParam()}, {"seed", 3}});
  std::set<std::string> names;
  for (const auto& thing : world.things) {
    EXPECT_TRUE(names.insert(thing.name).second) << thing.name;
    ASSERT_GE(thing.model, 0);
    ASSERT_LT(thing.model, static_cast<int>(world.models.size()));
  }
  EXPECT_GT(names.size(), 20u);
}

TEST_P(EveryWorld, HasOnlyMeshesThatCanBeShown) {
  const GeneratedWorld world = Make({{"type", GetParam()}, {"seed", 4}});
  for (const auto& model : world.models) {
    ASSERT_FALSE(model.looks.empty()) << model.name;
    for (const auto& look : model.looks) {
      EXPECT_FALSE(look.empty()) << model.name;
      for (const WorldMesh& mesh : look) {
        EXPECT_FALSE(mesh.material.empty());
        EXPECT_FALSE(mesh.triangles.empty());
        EXPECT_EQ(mesh.triangles.size() % 3, 0u);
        ASSERT_EQ(mesh.points.size(), mesh.normals.size());
        ASSERT_EQ(mesh.points.size(), mesh.picture_places.size());
        for (int point : mesh.triangles) {
          ASSERT_GE(point, 0);
          ASSERT_LT(point, static_cast<int>(mesh.points.size()));
        }
        for (size_t i = 0; i < mesh.points.size(); ++i) {
          ASSERT_TRUE(mesh.points[i].allFinite()) << model.name;
          ASSERT_NEAR(mesh.normals[i].norm(), 1.0f, 1e-3f) << model.name;
          ASSERT_TRUE(mesh.picture_places[i].allFinite()) << model.name;
        }
      }
    }
  }
}

TEST_P(EveryWorld, TellsWhichSettingsItUsed) {
  const json given = {{"type", GetParam()}, {"seed", 5}, {"difficulty", 0.25}};
  const GeneratedWorld world = Make(given);
  for (const auto& setting : given.items())
    EXPECT_EQ(world.settings[setting.key()], setting.value());
  EXPECT_GT(world.settings.size(), given.size());
  // With the same numbers, everything stays as it is
  const GeneratedWorld again = Make(world.settings);
  EXPECT_EQ(again.Describe(), world.Describe());
}

TEST_P(EveryWorld, RefusesWhatItDoesNotKnow) {
  const std::string error =
      GetError({{"type", GetParam()}, {"dificulty", 0.5}});
  EXPECT_TRUE(Contains(error, "'dificulty'")) << error;
  EXPECT_TRUE(Contains(error, "difficulty, ")) << error;
}

TEST(WorldGenerator, ExplainsWhatIsWrong) {
  EXPECT_TRUE(Contains(GetError({{"type", "jungle"}}), "forest, gap, rooms"));
  EXPECT_TRUE(Contains(GetError({{"seed", 1}}), "needs a 'type'"));
  EXPECT_TRUE(Contains(GetError(json::array()), "group of settings"));
  EXPECT_TRUE(Contains(GetError({{"type", "forest"}, {"difficulty", 1.5}}),
                       "between 0 and 1, not 1.5"));
  EXPECT_TRUE(Contains(GetError({{"type", "forest"}, {"seed", -1}}), "'seed'"));
  EXPECT_TRUE(
      Contains(GetError({{"type", "forest"}, {"seed", 1.5}}), "whole number"));
  EXPECT_TRUE(Contains(GetError({{"type", "forest"}, {"seed", "one"}}),
                       "has to be a number"));
  EXPECT_TRUE(
      Contains(GetError({{"type", "gap"}, {"walls", 1.5}}), "whole number"));
  EXPECT_TRUE(Contains(
      GetError(
          {{"type", "rooms"}, {"corridor-width", 1.5}, {"door-width", 1.4}}),
      "at least 0.2 m more than the door-width"));
  EXPECT_EQ(GetError({{"type", "forest"}, {"seed", 9007199254740992}}), "");
}

// One tree on 49 m² is easy, one on 25 m² is hard
TEST(ForestWorld, HasMoreTreesIfItIsHarder) {
  for (double difficulty : {0.0, 0.5, 1.0}) {
    const double spacing = 7.0 - 2.0 * difficulty;
    double trees = 0.0, size = 0.0;
    for (int seed = 0; seed < 10; ++seed) {
      const GeneratedWorld world = Make(
          {{"type", "forest"}, {"seed", seed}, {"difficulty", difficulty}});
      EXPECT_NEAR(world.settings["tree-spacing"].get<double>(), spacing, 1e-9);
      trees += Count(world, "Tree_");
      size += world.area.sizes().head<2>().prod();
    }
    EXPECT_NEAR(trees * spacing * spacing / size, 1.0, 0.06);
  }
}

TEST(ForestWorld, KeepsAwayFromRobots) {
  const std::vector<Vector3d> robots = {{0, 0, -1}, {20, 13, -2}, {31, -7, -4}};
  for (int seed = 0; seed < 5; ++seed) {
    const GeneratedWorld world =
        Make({{"type", "forest"}, {"seed", seed}, {"difficulty", 1.0}}, robots);
    for (const auto& thing : world.things)
      for (const Vector3d& robot : robots)
        EXPECT_GT((thing.place - robot).head<2>().norm(), 2.0) << thing.name;
  }
}

TEST(ForestWorld, HasHillsButAFlatStart) {
  const GeneratedWorld world =
      Make({{"type", "forest"}, {"seed", 2}, {"hill-height", 8.0}});
  double highest = 1e9, lowest = -1e9;
  for (float depth : world.ground.depths) {
    highest = std::min<double>(highest, depth);
    lowest = std::max<double>(lowest, depth);
  }
  EXPECT_GT(lowest - highest, 5.0);
  EXPECT_LT(lowest - highest, 12.0);
  for (double angle = 0.0; angle < 6.0; angle += 0.5) {
    const double north = 3.0 * std::cos(angle), east = 3.0 * std::sin(angle);
    EXPECT_NEAR(world.ground.GetDepth(north, east), 0.0, 0.02);
  }
}

TEST(RoomsWorld, HasDoorsForEveryRoomAndLampsInTheLightOnes) {
  const GeneratedWorld world = Make({{"type", "rooms"}, {"seed", 6}});
  EXPECT_TRUE(world.is_indoors);
  EXPECT_GE(world.lamps.size(), 6u);
  for (const auto& lamp : world.lamps)
    EXPECT_TRUE(world.area.contains(lamp.place));
  const GeneratedWorld dark =
      Make({{"type", "rooms"}, {"seed", 6}, {"dark-rooms", 1.0}});
  EXPECT_LT(dark.lamps.size(), world.lamps.size());
}

// Whatever stands in the building, the doors are the narrowest places
TEST(RoomsWorld, LeavesAsMuchRoomAsADoorEverywhere) {
  const struct {
    double corridor, door;
    int turns;
  } kSizes[] = {{0.8, 0.6, 6}, {2.0, 1.2, 9}, {3.0, 2.2, 3}, {4.0, 3.0, 2}};
  for (int seed = 0; seed < 30; ++seed) {
    for (const auto& size : kSizes) {
      const GeneratedWorld world = Make({{"type", "rooms"},
                                         {"seed", seed},
                                         {"corridor-width", size.corridor},
                                         {"door-width", size.door},
                                         {"clutter", 1.0},
                                         {"turns", size.turns}});
      EXPECT_LT(world.measures.narrowest_gap, size.door + 0.001) << seed;
      EXPECT_GT(world.measures.narrowest_gap, size.door - 0.08) << seed;
    }
  }
}

TEST(RoomsWorld, IsNarrowerAndLongerIfItIsHarder) {
  double free_distance[2] = {0.0, 0.0}, length[2] = {0.0, 0.0};
  for (int seed = 0; seed < 8; ++seed) {
    for (int hard = 0; hard < 2; ++hard) {
      const GeneratedWorld world =
          Make({{"type", "rooms"}, {"seed", seed}, {"difficulty", 1.0 * hard}});
      EXPECT_NEAR(world.measures.narrowest_gap, hard ? 1.05 : 1.4, 0.08);
      free_distance[hard] += world.measures.free_distance;
      length[hard] += world.measures.route_length;
    }
  }
  EXPECT_LT(free_distance[1], 0.85 * free_distance[0]);
  EXPECT_GT(length[1], 1.5 * length[0]);
}
