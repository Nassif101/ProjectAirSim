// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Tests of the worlds that the simulator makes itself. Those that need to know
// what a drone hits are in physics/test/gtest_world_obstacles.cpp.

#include <algorithm>
#include <cctype>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "core_sim/error.hpp"
#include "core_sim/world/world_generator.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

using Eigen::AlignedBox3d;
using Eigen::Vector2d;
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

// A triangle of a mesh, where it is in the world
struct Face {
  std::string name;  // of its thing
  std::string material;
  Vector3d normal;
  AlignedBox3d box;
};

// Those of all things with such a name
std::vector<Face> GetFaces(const GeneratedWorld& world,
                           const std::string& name) {
  std::vector<Face> faces;
  for (const auto& thing : world.things) {
    if (thing.name.compare(0, name.size(), name) != 0) continue;
    for (const WorldMesh& mesh : world.models[thing.model].looks[0]) {
      for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
        Face face{thing.name, mesh.material, Vector3d::Zero(), {}};
        for (size_t k = i; k < i + 3; ++k) {
          const int point = mesh.triangles[k];
          face.box.extend(thing.place +
                          thing.turn * mesh.points[point].cast<double>());
          face.normal = thing.turn * mesh.normals[point].cast<double>();
        }
        faces.push_back(face);
      }
    }
  }
  return faces;
}

std::map<std::string, AlignedBox3d> GetBoxes(const GeneratedWorld& world,
                                             const std::string& name) {
  std::map<std::string, AlignedBox3d> boxes;
  for (const Face& face : GetFaces(world, name))
    boxes[face.name].extend(face.box);
  return boxes;
}

// The space over each floor, without the walls around it
std::vector<AlignedBox3d> GetInsides(const GeneratedWorld& world) {
  const Vector3d edge(0.08, 0.08, 0.0), high(0.0, 0.0, 2.8);
  std::vector<AlignedBox3d> insides;
  for (const auto& [name, floor] : GetBoxes(world, "Floor"))
    insides.emplace_back(floor.min() + edge - high, floor.max() - edge);
  return insides;
}

// Around all solids of things with such a name
std::vector<AlignedBox3d> GetSolids(const GeneratedWorld& world,
                                    const std::string& name) {
  std::vector<AlignedBox3d> boxes;
  for (const auto& thing : world.things) {
    if (thing.name.compare(0, name.size(), name) != 0) continue;
    for (const auto& solid : world.models[thing.model].solids) {
      boxes.emplace_back();
      for (const Vector3d& point : solid.points)
        boxes.back().extend(thing.place + thing.turn * point);
    }
  }
  return boxes;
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
  ASSERT_EQ(a.movers.size(), b.movers.size());
  for (size_t i = 0; i < a.movers.size(); ++i) {
    EXPECT_EQ(a.movers[i].times, b.movers[i].times);
    EXPECT_EQ(a.movers[i].places, b.movers[i].places);
    EXPECT_EQ(a.movers[i].headings, b.movers[i].headings);
  }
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
  EXPECT_FALSE(world.movers.empty());
  for (const auto& mover : world.movers) {
    EXPECT_TRUE(names.insert(mover.name).second) << mover.name;
    ASSERT_GE(mover.model, 0);
    ASSERT_LT(mover.model, static_cast<int>(world.models.size()));
  }
}

TEST_P(EveryWorld, HasOnlyMeshesThatCanBeShown) {
  const GeneratedWorld world = Make({{"type", GetParam()}, {"seed", 4}});
  for (const auto& model : world.models) {
    ASSERT_FALSE(model.looks.empty()) << model.name;
    auto looks = model.looks;
    for (const auto& part : model.parts) looks.push_back(part.look);
    for (const auto& look : looks) {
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

TEST_P(EveryWorld, HasPeopleAndOtherDronesIfItIsHarder) {
  const auto count = [](const GeneratedWorld& world, const std::string& name) {
    return std::count_if(world.movers.begin(), world.movers.end(),
                         [&](const auto& mover) {
                           return mover.name.compare(0, name.size(), name) == 0;
                         });
  };
  for (const int seed : {1, 2, 3}) {
    SCOPED_TRACE(seed);
    json settings = {{"type", GetParam()}, {"seed", seed}, {"difficulty", 0}};
    const GeneratedWorld easy = Make(settings);
    EXPECT_TRUE(easy.movers.empty());
    EXPECT_EQ(easy.settings["people"], 0);
    EXPECT_EQ(easy.settings["other-drones"], 0);

    settings["people"] = 3;
    settings["people-speed"] = 1.2;
    settings["other-drones"] = 1;
    settings["other-drones-speed"] = 2.5;
    const GeneratedWorld world = Make(settings);
    EXPECT_EQ(count(world, "Person"), 3);
    EXPECT_EQ(count(world, "OtherDrone"), 1);
    EXPECT_EQ(world.things.size(), easy.things.size());
    EXPECT_EQ(world.route, easy.route) << "Nothing else changes";
    EXPECT_NE(world.movers[0].model, world.movers[1].model)
        << "Everybody looks different";
    for (const auto& mover : world.movers) {
      const bool is_drone = mover.name[0] == 'O';
      double fastest = 0.0;
      for (size_t i = 1; i < mover.times.size(); ++i) {
        fastest =
            std::max(fastest, (mover.places[i] - mover.places[i - 1]).norm() /
                                  (mover.times[i] - mover.times[i - 1]));
        const Vector3d& place = mover.places[i];
        const double height =
            world.ground.GetDepth(place.x(), place.y()) - place.z();
        EXPECT_NEAR(height, is_drone ? -world.route[0].z() : 0.0, 1e-6);
      }
      EXPECT_LT(fastest, (is_drone ? 2.5 : 1.2) + 1e-6);
      EXPECT_GT(fastest, (is_drone ? 1.5 : 1.0));
      EXPECT_EQ(world.models[mover.model].name,
                mover.name.substr(0, mover.name.size() - 1));
      for (const auto& solid : world.models[mover.model].solids)
        for (const Vector3d& point : solid.points)
          EXPECT_LE(point.head<2>().norm() + solid.radius, mover.radius);
    }

    const json movers = world.Describe()["movers"];
    ASSERT_EQ(movers.size(), 4u);
    const json& person = movers[0];
    EXPECT_EQ(person["name"], "Person1");
    EXPECT_NEAR(person["position"][0], world.movers[0].places[0].x(), 1e-3);
    EXPECT_NEAR(person["duration"], world.movers[0].times.back(), 1e-3);
    EXPECT_NEAR(person["radius"], world.movers[0].radius, 1e-3);
    EXPECT_NEAR(person["speed"], 1.2, 0.2);
    EXPECT_GT(person["path-length"], 5.0);
    EXPECT_LT(person["min"][2], -1.4) << "As high as it is";
    Eigen::AlignedBox3d path;
    for (const Vector3d& place : world.movers[0].places) path.extend(place);
    for (int i : {0, 1}) {
      EXPECT_NEAR(person["min"][i], path.min()[i] - 0.3, 2e-3);
      EXPECT_NEAR(person["max"][i], path.max()[i] + 0.3, 2e-3);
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
// The label of a thing in pictures only comes from the letters of its name, see
// docs/sensors/segmentation.md
TEST(WorldGenerator, HasNoTwoNamesWithTheSameLabel) {
  std::map<int, std::set<std::string>> names;
  const auto add = [&](std::string name) {
    name = name.substr(0, name.find_first_of("_0123456789"));
    int sum = 5;
    for (const char letter : name) sum += std::tolower(letter);
    names[sum % 256].insert(name);
  };
  add("Ground");
  add("Drone");
  for (const std::string& type : projectairsim::GetWorldTypes()) {
    for (const int seed : {1, 2, 3}) {
      const auto world =
          Make({{"type", type}, {"seed", seed}, {"difficulty", 1}});
      for (const auto& thing : world.things) add(thing.name);
      for (const auto& mover : world.movers) add(mover.name);
    }
  }
  EXPECT_GT(names.size(), 15u);
  for (const auto& [label, same] : names)
    EXPECT_EQ(same.size(), 1u) << *same.begin() << " and " << *same.rbegin();
}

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

TEST(RoomsWorld, HasPeopleWhoGetAround) {
  double length = 0.0;
  int count = 0;
  for (int seed = 1; seed <= 8; ++seed) {
    const GeneratedWorld world =
        Make({{"type", "rooms"}, {"seed", seed}, {"difficulty", 1.0}});
    for (const auto& mover : world.movers) {
      ++count;
      for (size_t i = 1; i < mover.places.size(); ++i)
        length += (mover.places[i] - mover.places[i - 1]).norm();
    }
  }
  EXPECT_EQ(count, 8 * 5);
  EXPECT_GT(length / count, 17.0) << "They do not stay in one room";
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

// Walls of brick are only bricks on the outside
TEST(RoomsWorld, ShowsNoBricksInside) {
  int bricks = 0;
  for (int seed = 0; seed < 10; ++seed) {
    const GeneratedWorld world =
        Make({{"type", "rooms"}, {"seed", seed}, {"difficulty", 0.1 * seed}});
    const auto insides = GetInsides(world);
    for (const Face& face : GetFaces(world, "Brickwall")) {
      if (face.material != "brick") continue;
      ++bricks;
      for (const AlignedBox3d& inside : insides) {
        ASSERT_FALSE(inside.intersects(face.box))
            << face.name << " at " << face.box.center().transpose()
            << " with seed " << seed;
      }
    }
  }
  EXPECT_GT(bricks, 1000);
}

// Two surfaces in the same place would flicker
TEST(RoomsWorld, HasWallsThatMeetWithoutOverlapping) {
  for (int seed = 0; seed < 5; ++seed) {
    const GeneratedWorld world =
        Make({{"type", "rooms"}, {"seed", seed}, {"difficulty", 0.25 * seed}});
    const auto insides = GetInsides(world);
    const auto faces = GetFaces(world, "Brickwall");
    for (size_t i = 0; i < faces.size(); ++i) {
      const Face& face = faces[i];
      for (size_t j = 0; j < i; ++j) {
        if (face.name == faces[j].name || face.normal != faces[j].normal)
          continue;
        const AlignedBox3d both = face.box.intersection(faces[j].box);
        if (both.isEmpty() || (both.sizes().array() > 0.001).count() < 2)
          continue;
        const Vector3d before = both.center() + 0.01 * face.normal;
        for (const AlignedBox3d& inside : insides) {
          ASSERT_FALSE(inside.contains(before))
              << face.name << " and " << faces[j].name << " at "
              << before.transpose() << " with seed " << seed;
        }
      }
    }
  }
}

// Above the doors, there is no way out of a room and so no gap in a corner
TEST(RoomsWorld, HasClosedWalls) {
  constexpr double kHeight = 2.5;  // m
  for (int seed = 0; seed < 5; ++seed) {
    const GeneratedWorld world =
        Make({{"type", "rooms"}, {"seed", seed}, {"difficulty", 0.25 * seed}});
    std::vector<Eigen::AlignedBox2d> walls;
    for (const AlignedBox3d& box : GetSolids(world, "Brickwall")) {
      if (box.min().z() < -kHeight && box.max().z() > -kHeight)
        walls.emplace_back(box.min().head<2>(), box.max().head<2>());
    }
    for (const auto& [name, floor] : GetBoxes(world, "Floor")) {
      const Vector2d middle = floor.center().head<2>();
      int ways_out = 0;
      for (int i = 0; i < 7200; ++i) {
        const double angle = M_PI / 3600.0 * (i + 0.37);
        const Vector2d way(std::cos(angle), std::sin(angle));
        const bool is_stopped =
            std::any_of(walls.begin(), walls.end(), [&](const auto& wall) {
              const Vector2d a = (wall.min() - middle).cwiseQuotient(way);
              const Vector2d b = (wall.max() - middle).cwiseQuotient(way);
              const double entry = a.cwiseMin(b).maxCoeff();
              return entry > 0.0 && entry <= a.cwiseMax(b).minCoeff();
            });
        if (!is_stopped) ++ways_out;
      }
      EXPECT_EQ(ways_out, 0) << name << " with seed " << seed;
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
