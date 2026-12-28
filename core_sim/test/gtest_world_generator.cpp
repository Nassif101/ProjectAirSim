// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Tests of the worlds that the simulator makes itself. Those that need to know
// what a drone hits are in physics/test/gtest_world_obstacles.cpp.

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <map>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "core_sim/error.hpp"
#include "core_sim/math_utils.hpp"
#include "core_sim/world/world_generator.hpp"
#include "gtest/gtest.h"
#include "world/world_random.hpp"
#include "world/world_settings.hpp"

namespace projectairsim = microsoft::projectairsim;

using Eigen::AlignedBox3d;
using Eigen::Vector2d;
using Eigen::Vector3d;
using nlohmann::json;
using projectairsim::GeneratedWorld;
using projectairsim::WorldMesh;
using projectairsim::WorldRandom;
using projectairsim::WorldSettings;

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

// How deep somebody stands there: on a floor, or else on the ground
double GetStand(const GeneratedWorld& world, const Vector3d& place) {
  for (const auto& thing : world.things) {
    if (thing.name.compare(0, 5, "Floor") != 0) continue;
    AlignedBox3d floor;
    for (const auto& solid : world.models[thing.model].solids)
      for (const Vector3d& point : solid.points)
        floor.extend(thing.place + point);
    const Vector3d inside(place.x(), place.y(), floor.center().z());
    if (floor.contains(inside)) return floor.min().z();
  }
  return world.ground.GetDepth(place.x(), place.y());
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

// Something that is upright, seen from above
struct Shape {
  std::string name;  // of its thing
  std::vector<Vector3d> points;
  Vector3d ahead;  // along one of its sides
  AlignedBox3d box;

  void Add(const Vector3d& point) {
    points.push_back(point);
    box.extend(point);
  }
};

std::vector<Shape> GetShapes(const GeneratedWorld& world,
                             const std::set<std::string>& names) {
  std::vector<Shape> shapes;
  for (const auto& thing : world.things) {
    if (names.count(thing.name.substr(0, thing.name.find('_'))) == 0) continue;
    for (const auto& solid : world.models[thing.model].solids) {
      shapes.push_back({thing.name, {}, thing.turn * Vector3d::UnitX(), {}});
      for (const Vector3d& point : solid.points)
        shapes.back().Add(thing.place + thing.turn * point);
    }
  }
  return shapes;
}

// How far one shape gets into another one, 0 if they are apart
double GetOverlap(const Shape& a, const Shape& b) {
  double overlap = std::min(a.box.max().z(), b.box.max().z()) -
                   std::max(a.box.min().z(), b.box.min().z());
  if (overlap <= 0.0 || !a.box.intersects(b.box)) return 0.0;
  for (const Shape* shape : {&a, &b}) {
    const Vector3d side(-shape->ahead.y(), shape->ahead.x(), 0.0);
    for (const Vector3d& direction : {shape->ahead, side}) {
      Eigen::AlignedBox1d ways[2];
      for (const Vector3d& point : a.points)
        ways[0].extend(Eigen::Matrix<double, 1, 1>(direction.dot(point)));
      for (const Vector3d& point : b.points)
        ways[1].extend(Eigen::Matrix<double, 1, 1>(direction.dot(point)));
      overlap =
          std::min(overlap, std::min(ways[0].max()[0], ways[1].max()[0]) -
                                std::max(ways[0].min()[0], ways[1].min()[0]));
    }
  }
  return std::max(0.0, overlap);
}

// A piece of a surface
struct Triangle {
  std::string name;  // of its thing or model, with its material
  Vector3d corners[3];
  Vector3d normal;
  AlignedBox3d box;
};

// Leaves out the ones that are smaller than this, in m^2
void AddTriangles(const std::string& name, const std::vector<WorldMesh>& look,
                  const Eigen::Affine3d& place, double smallest,
                  std::vector<Triangle>* triangles) {
  for (const WorldMesh& mesh : look) {
    for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
      Triangle triangle;
      for (int k = 0; k < 3; ++k) {
        triangle.corners[k] =
            place * mesh.points[mesh.triangles[i + k]].cast<double>();
      }
      triangle.normal = (triangle.corners[1] - triangle.corners[0])
                            .cross(triangle.corners[2] - triangle.corners[0]);
      if (0.5 * triangle.normal.norm() < smallest) continue;
      triangle.normal.normalize();
      triangle.name = name + " " + mesh.material;
      const Vector3d little = Vector3d::Constant(1e-4);  // m
      for (const Vector3d& corner : triangle.corners) {
        triangle.box.extend(corner - little);
        triangle.box.extend(corner + little);
      }
      triangles->push_back(triangle);
    }
  }
}

// The part of a triangle that is in the same place as another one and looks to
// the same side, or nothing
std::vector<Vector3d> GetShared(const Triangle& a, const Triangle& b) {
  constexpr double kSame = 2e-4;  // m
  if (!a.box.intersects(b.box) || a.normal.dot(b.normal) < 0.9999) return {};
  std::vector<Vector3d> shared(b.corners, b.corners + 3);
  for (int i = 0; i < 3; ++i) {
    // Cuts off what is outside of this edge
    const Vector3d inside =
        a.normal.cross(a.corners[(i + 1) % 3] - a.corners[i]);
    std::vector<Vector3d> left;
    for (size_t k = 0; k < shared.size(); ++k) {
      const Vector3d &from = shared[k], &to = shared[(k + 1) % shared.size()];
      const double at_from = inside.dot(from - a.corners[i]);
      const double at_to = inside.dot(to - a.corners[i]);
      if (at_from >= 0.0) left.push_back(from);
      if ((at_from >= 0.0) != (at_to >= 0.0))
        left.push_back(from + at_from / (at_from - at_to) * (to - from));
    }
    shared = left;
  }
  for (const Vector3d& corner : shared) {
    if (std::abs(a.normal.dot(corner - a.corners[0])) > kSame) return {};
  }
  return shared;
}

// If a place is inside of something: a line from there leaves more things than
// it gets into. Two of three lines have to say so, as models do not have all of
// the sides that nobody can see.
bool IsInside(const Vector3d& place, const std::vector<Triangle>& triangles) {
  const Vector3d lines[] = {
      {0.0123, 0.0077, -1.0}, {-0.0091, 0.0133, 1.0}, {1.0, 0.0211, 0.0057}};
  int inside = 0;
  for (const Vector3d& line : lines) {
    int count = 0;
    for (const Triangle& triangle : triangles) {
      Vector3d corners[3];
      for (int i = 0; i < 3; ++i) corners[i] = triangle.corners[i] - place;
      // The line gets through the triangle if it passes all edges on one side
      const double a = line.dot(corners[0].cross(corners[1]));
      const double b = line.dot(corners[1].cross(corners[2]));
      const double c = line.dot(corners[2].cross(corners[0]));
      if (std::min({a, b, c}) < 0.0 && std::max({a, b, c}) > 0.0) continue;
      const double across = triangle.normal.dot(line);
      if (triangle.normal.dot(corners[0]) * across > 0.0)
        count += across > 0.0 ? 1 : -1;
    }
    inside += count > 0;
  }
  return inside >= 2;
}

// Surfaces that are in the same place, and on how many m^2. A camera cannot
// tell which one is in front, so that it shows a mix of both.
std::map<std::string, double> GetSharedAreas(
    const std::vector<Triangle>& triangles) {
  constexpr double kStep = 0.01, kCell = 10.0;  // m
  // Sorted by where their plane is and by the cells to the north
  std::map<std::tuple<int, long, int>, std::vector<int>> planes;
  std::map<std::string, double> areas;
  for (size_t i = 0; i < triangles.size(); ++i) {
    const Triangle& triangle = triangles[i];
    int side = 0;
    triangle.normal.cwiseAbs().maxCoeff(&side);
    if (triangle.normal[side] < 0.0) side += 3;
    const long at =
        std::lround(triangle.normal.dot(triangle.corners[0]) / kStep);
    const int first = std::floor(triangle.box.min().x() / kCell);
    const int last = std::floor(triangle.box.max().x() / kCell);
    std::set<int> others;
    for (long k = at - 1; k <= at + 1; ++k) {
      for (int cell = first; cell <= last; ++cell) {
        const auto found = planes.find({side, k, cell});
        if (found != planes.end())
          others.insert(found->second.begin(), found->second.end());
      }
    }
    for (int number : others) {
      const Triangle& other = triangles[number];
      const std::vector<Vector3d> shared = GetShared(other, triangle);
      Vector3d across = Vector3d::Zero(), middle = Vector3d::Zero();
      for (size_t j = 0; j < shared.size(); ++j) {
        across += 0.5 * shared[j].cross(shared[(j + 1) % shared.size()]);
        middle += shared[j] / shared.size();
      }
      const double area = std::abs(across.dot(triangle.normal));
      // Nobody sees it if something else is right in front
      if (area < 1e-4 || IsInside(middle + 1e-3 * triangle.normal, triangles))
        continue;
      areas[std::min(other.name, triangle.name) + " and " +
            std::max(other.name, triangle.name)] += area;
    }
    for (int cell = first; cell <= last; ++cell)
      planes[{side, at, cell}].push_back(static_cast<int>(i));
  }
  return areas;
}

// How often a camera above the ground sees a side from behind, where it would
// look through a hole. Leaves can be seen from both sides.
double GetShareFromBehind(const std::vector<Triangle>& triangles) {
  constexpr int kLines = 400;
  WorldRandom random(1, "lines");
  int seen = 0, behind = 0;
  for (int i = 0; i < kLines && !triangles.empty(); ++i) {
    const Triangle& target =
        triangles[random.GetInt(0, static_cast<int>(triangles.size()) - 1)];
    const double a = random.Get(0.1, 0.8), b = random.Get(0.1, 0.9 - a);
    const Vector3d place = a * target.corners[0] + b * target.corners[1] +
                           (1.0 - a - b) * target.corners[2];
    const double angle = random.Get(-M_PI, M_PI), up = random.Get(0.05, 1.4);
    const Vector3d back(std::cos(up) * std::cos(angle),
                        std::cos(up) * std::sin(angle), -std::sin(up));
    double farthest = 0.0;
    bool is_behind = false;
    for (const Triangle& triangle : triangles) {
      const double across = triangle.normal.dot(back);
      const double away =
          triangle.normal.dot(triangle.corners[0] - place) / across;
      if (std::abs(across) < 1e-9 || away < farthest - 1e-6) continue;
      Vector3d corners[3];
      for (int k = 0; k < 3; ++k) corners[k] = triangle.corners[k] - place;
      const double u = back.dot(corners[0].cross(corners[1]));
      const double v = back.dot(corners[1].cross(corners[2]));
      const double w = back.dot(corners[2].cross(corners[0]));
      if (std::min({u, v, w}) < 0.0 && std::max({u, v, w}) > 0.0) continue;
      // Where two sides meet, the one that looks to the camera counts
      is_behind = across < 0.0 && (is_behind || away > farthest + 1e-6);
      farthest = std::max(farthest, away);
    }
    ++seen;
    behind += is_behind;
  }
  return seen > 0 ? static_cast<double>(behind) / seen : 0.0;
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

// How far the route is from its height over the ground where it is the worst
double GetMostOffHeight(const GeneratedWorld& world) {
  const auto get_height = [&](const Vector3d& place) {
    return world.GetFloor(place.x(), place.y()) - place.z();
  };
  const double height = get_height(world.goal);
  double most = 0.0;
  for (size_t i = 1; i < world.route.size(); ++i) {
    const Vector3d way = world.route[i] - world.route[i - 1];
    const int parts = 1 + static_cast<int>(way.norm() / 0.1);
    for (int part = 0; part <= parts; ++part) {
      const Vector3d place =
          world.route[i - 1] + static_cast<double>(part) / parts * way;
      most = std::max(most, std::abs(get_height(place) - height));
    }
  }
  return most;
}

TEST_P(EveryWorld, HasAWayFromTheStartToTheGoal) {
  const int seeds = GetParam() == "countryside" ? 4 : 12;  // it is large
  for (int seed = 0; seed < seeds; ++seed) {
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
      EXPECT_NEAR(world.measures.route_length, length, 1e-6 * length);
      // All the way, and not only at these places. Gaps are not all as high.
      if (GetParam() != "gap") {
        EXPECT_LT(GetMostOffHeight(world), 0.2 + 1e-6)
            << GetParam() << " with seed " << seed;
      }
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

TEST_P(EveryWorld, TellsWhereEverythingIs) {
  const GeneratedWorld world = Make({{"type", GetParam()}, {"seed", 4}});
  const json description = world.Describe();
  ASSERT_EQ(description["things"].size(), world.things.size());
  const double around = world.ground.place.cwiseAbs().maxCoeff() +
                        world.ground.count * world.ground.step;
  for (const json& thing : description["things"]) {
    for (int axis = 0; axis < 3; ++axis) {
      const double least = thing["min"][axis], most = thing["max"][axis];
      EXPECT_LT(least, most) << thing["name"];
      EXPECT_GT(least, -around) << thing["name"];
      EXPECT_LT(most, around) << thing["name"];
      // Its place is in it, or at least right next to it
      const double place = thing["position"][axis];
      EXPECT_GT(place, least - 0.5) << thing["name"];
      EXPECT_LT(place, most + 0.5) << thing["name"];
    }
  }
}

// A swarm can start together, also in a house
TEST_P(EveryWorld, LeavesRobotsThatStartTogetherTheirPlaces) {
  std::vector<Vector3d> robots;
  for (double north : {-2.0, 0.0, 2.0})
    for (double east : {-2.0, 0.0, 2.0}) robots.emplace_back(north, east, -0.3);
  const int seeds = GetParam() == "countryside" ? 3 : 12;
  for (int seed = 0; seed < seeds; ++seed) {
    const GeneratedWorld world = Make(
        {{"type", GetParam()}, {"seed", seed}, {"difficulty", 1.0}}, robots);
    for (const Vector3d& robot : robots) {
      EXPECT_EQ(world.FindThingAt(robot, 0.95), "")
          << robot.transpose() << ", seed " << seed;
      EXPECT_NEAR(world.GetFloor(robot.x(), robot.y()), 0.0, 0.05);
    }
  }
}

// The ground is where they expect it, not only around the origin
TEST(EveryHill, IsFlatWhereARobotStarts) {
  const std::vector<Vector3d> robots = {
      {0, 0, -0.3}, {-10, 4, -0.3}, {13, -11, -0.3}, {0, 24, -0.3}};
  for (const char* const type : {"forest", "field", "countryside"}) {
    for (int seed = 0; seed < 3; ++seed) {
      const GeneratedWorld world =
          Make({{"type", type}, {"seed", seed}, {"difficulty", 1.0}}, robots);
      for (const Vector3d& robot : robots) {
        for (double angle = 0.0; angle < 6.0; angle += 1.0) {
          EXPECT_NEAR(world.GetFloor(robot.x() + std::cos(angle),
                                     robot.y() + std::sin(angle)),
                      0.0, 0.05)
              << type << ", " << robot.transpose() << ", seed " << seed;
        }
      }
    }
  }
}

// Even if there are as many trees as possible, and if some robots start beyond
// the flat ground where nothing grows anyway
TEST(EveryHill, HasNothingWhereASwarmStarts) {
  std::vector<Vector3d> robots;
  for (int i = 0; i < 25; ++i)
    robots.emplace_back(15.0 * (i / 5) - 30.0, 15.0 * (i % 5) - 30.0, 0.0);
  for (json settings : {json{{"type", "forest"}, {"tree-spacing", 2.5}},
                        json{{"type", "field"}, {"trees", 200}},
                        json{{"type", "countryside"}, {"trees", 50}}}) {
    for (int seed = 0; seed < 3; ++seed) {
      settings["seed"] = seed;
      const GeneratedWorld world = Make(settings, robots);
      for (Vector3d robot : robots) {
        robot.z() = world.GetFloor(robot.x(), robot.y()) - 0.3;
        EXPECT_EQ(world.FindThingAt(robot, 3.5), "")
            << robot.transpose() << " in " << settings;
      }
    }
  }
}

TEST(GeneratedWorld, FindsWhatIsInTheWay) {
  const GeneratedWorld world = Make({{"type", "gap"}, {"seed", 3}});
  const Vector3d gap = 0.5 * (world.route[1] + world.route[2]);
  EXPECT_EQ(world.FindThingAt(gap, 0.9), "");
  EXPECT_EQ(world.FindThingAt(gap - 0.8 * Vector3d::UnitX(), 0.9), "");
  EXPECT_EQ(world.FindThingAt(gap - 4.0 * Vector3d::UnitZ(), 0.9), "")
      << "Above the wall";
  const Vector3d aside = gap + 3.0 * Vector3d::UnitY();
  EXPECT_EQ(world.FindThingAt(aside, 0.1), "Brickwall_1");
  EXPECT_EQ(world.FindThingAt(aside - 0.4 * Vector3d::UnitX(), 0.9),
            "Brickwall_1")
      << "It reaches into it";
  EXPECT_EQ(world.FindThingAt(aside - 0.8 * Vector3d::UnitX(), 0.9), "");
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
        // The light has to come from the side from which it can be seen. Leaves
        // have the light of their whole tree.
        if (mesh.material == "leaves") continue;
        int wrong = 0;
        for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
          const int* const corners = &mesh.triangles[i];
          const Eigen::Vector3f a = mesh.points[corners[0]];
          const Eigen::Vector3f outside =
              (mesh.points[corners[1]] - a).cross(mesh.points[corners[2]] - a);
          for (int k = 0; k < 3; ++k)
            wrong += outside.dot(mesh.normals[corners[k]]) < 0.0f;
        }
        EXPECT_EQ(wrong, 0) << model.name << " " << mesh.material << " of "
                            << mesh.triangles.size();
        for (size_t i = 0; i < mesh.points.size(); ++i) {
          ASSERT_TRUE(mesh.points[i].allFinite()) << model.name;
          ASSERT_NEAR(mesh.normals[i].norm(), 1.0f, 1e-3f) << model.name;
          ASSERT_TRUE(mesh.picture_places[i].allFinite()) << model.name;
        }
      }
    }
  }
}

// Only those who move can have parts that turn. Nobody shows them for things.
TEST_P(EveryWorld, HasThingsInOnePiece) {
  const GeneratedWorld world =
      Make({{"type", GetParam()}, {"seed", 4}, {"difficulty", 1.0}});
  for (const auto& thing : world.things)
    EXPECT_TRUE(world.models[thing.model].parts.empty()) << thing.name;
}

TEST_P(EveryWorld, HasNoTwoSurfacesInOnePlace) {
  for (double difficulty : {0.0, 1.0}) {
    const GeneratedWorld world =
        Make({{"type", GetParam()}, {"seed", 4}, {"difficulty", difficulty}});
    std::map<std::string, double> areas;
    // Each model with everything that is not tiny
    for (const auto& model : world.models) {
      std::vector<Triangle> triangles;
      const auto add = [&](const std::vector<WorldMesh>& look) {
        AddTriangles(model.name, look, Eigen::Affine3d::Identity(), 2e-4,
                     &triangles);
      };
      add(model.looks[0]);
      for (const auto& part : model.parts) add(part.look);
      for (const auto& [names, area] : GetSharedAreas(triangles))
        areas[names] = std::max(areas[names], area);
    }
    // The large surfaces of all things together. Leaves look the same
    // everywhere, and there are millions of them.
    std::vector<std::vector<WorldMesh>> looks;
    for (const auto& model : world.models) {
      looks.emplace_back();
      for (const WorldMesh& mesh : model.looks[0])
        if (mesh.material != "leaves" && mesh.material != "needles")
          looks.back().push_back(mesh);
    }
    std::vector<Triangle> triangles;
    for (const auto& thing : world.things) {
      Eigen::Affine3d place = Eigen::Affine3d::Identity();
      place.translate(thing.place).rotate(thing.turn).scale(thing.size);
      AddTriangles(thing.name, looks[thing.model], place, 0.01, &triangles);
    }
    for (const auto& [names, area] : GetSharedAreas(triangles))
      areas[names] = std::max(areas[names], area);
    for (const auto& [names, area] : areas)
      EXPECT_LT(1e4 * area, 1.0) << "cm^2 of " << names;
  }
}

TEST_P(EveryWorld, ShowsNothingFromBehind) {
  const GeneratedWorld world =
      Make({{"type", GetParam()}, {"seed", 4}, {"difficulty", 1.0}});
  std::map<std::string, double> shares;
  for (const auto& model : world.models) {
    if (model.name == "Ceiling") continue;  // nobody gets above it
    std::vector<Triangle> triangles;
    AddTriangles("", model.looks[0], Eigen::Affine3d::Identity(), 1e-6,
                 &triangles);
    for (const auto& part : model.parts)
      AddTriangles("", part.look, Eigen::Affine3d::Identity(), 1e-6,
                   &triangles);
    triangles.erase(std::remove_if(triangles.begin(), triangles.end(),
                                   [](const Triangle& triangle) {
                                     return triangle.name == " leaves" ||
                                            triangle.name == " needles";
                                   }),
                    triangles.end());
    shares[model.name] =
        std::max(shares[model.name], GetShareFromBehind(triangles));
  }
  for (const auto& [name, share] : shares) EXPECT_LT(share, 0.01) << name;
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
        const double height = GetStand(world, place) - place.z();
        ASSERT_NEAR(height, is_drone ? -world.route[0].z() : 0.0, 1e-6)
            << mover.name;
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

TEST_P(EveryWorld, TellsWhatHasNoRoom) {
  const std::map<std::string, std::set<std::string>> kinds = {
      {"people", {"Person"}},
      {"other-drones", {"OtherDrone"}},
      {"forklifts", {"Forklift"}},
      {"vehicles", {"Car", "Van"}},
      {"buildings", {"House", "Barn", "Garage", "Silo"}}};
  json settings = {{"type", GetParam()}, {"seed", 3}};
  const GeneratedWorld usual = Make(settings);
  EXPECT_EQ(usual.Describe()["remarks"], json::array());
  for (const auto& kind : kinds)
    if (usual.settings.contains(kind.first)) settings[kind.first] = 50;
  const GeneratedWorld world = Make(settings);

  std::map<std::string, int> counts;
  for (const auto& mover : world.movers)
    ++counts[mover.name.substr(0, mover.name.find_first_of("0123456789"))];
  for (const auto& thing : world.things)
    if (kinds.at("buildings")
            .count(thing.name.substr(0, thing.name.find('_'))) > 0)
      ++counts[thing.name.substr(0, thing.name.find('_'))];
  std::set<std::string> expected;
  for (const auto& kind : kinds) {
    if (!settings.contains(kind.first)) continue;
    EXPECT_EQ(world.settings[kind.first], 50) << "It stays what was asked for";
    int count = 0;
    for (const std::string& name : kind.second) count += counts[name];
    if (count == 50) continue;
    expected.insert(count == 0
                        ? "There is no room for any '" + kind.first + "'."
                        : "There is only room for " + std::to_string(count) +
                              " of 50 '" + kind.first + "'.");
  }
  if (GetParam() != "countryside") {
    EXPECT_FALSE(expected.empty()) << "Only a large world has room for so many";
  }
  const auto remarks = world.Describe()["remarks"];
  EXPECT_EQ(std::set<std::string>(remarks.begin(), remarks.end()), expected);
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
  EXPECT_TRUE(Contains(GetError({{"type", "gap"}, {"walls", 0}}),
                       "between 1 and 20, not 0"));
  EXPECT_TRUE(Contains(
      GetError(
          {{"type", "rooms"}, {"corridor-width", 1.5}, {"door-width", 1.4}}),
      "at least 0.2 m more than the door-width"));
  EXPECT_EQ(GetError({{"type", "forest"}, {"seed", 9007199254740992}}), "");
}

// Some processors multiply and add in one go, others round in between, so the
// last digit of what lies halfway between two numbers is not always the same
TEST(WorldSettings, RoundUpFromTheMiddle) {
  int halves = 0;
  for (const auto& [easy, hard] : std::vector<std::pair<int, int>>{
           {2400, 1500}, {1400, 1200}, {30, 80}, {300, 1000}, {1000, 2500}}) {
    for (int i = 0; i <= 1000; ++i) {
      WorldSettings settings({{"type", "rooms"}, {"difficulty", i / 1000.0}});
      const int exact = 1000 * easy + i * (hard - easy);
      const int rounded = (exact + 500) / 1000;
      halves += exact % 1000 == 500 ? 1 : 0;
      EXPECT_EQ(settings.Get("length", easy / 1000.0, hard / 1000.0, 0.0, 9.0),
                rounded / 1000.0);
      EXPECT_EQ(settings.GetCount("people", easy, hard, 0, 9999), rounded);
    }
  }
  EXPECT_GT(halves, 100);
}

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

// Nobody could stand on slopes of more than 100 %, and trees neither
TEST(ForestWorld, HasLongerHillsIfTheyAreHigher) {
  for (double height : {6.0, 15.0, 30.0}) {
    SCOPED_TRACE(height);
    double steepest = 0.0, most_off = 0.0;
    for (int seed = 0; seed < 10; ++seed) {
      const GeneratedWorld world =
          Make({{"type", "forest"}, {"seed", seed}, {"hill-height", height}});
      most_off = std::max(most_off, GetMostOffHeight(world));
      const auto& ground = world.ground;
      const int count = ground.count;
      for (int i = 0; i + 1 < count * count; ++i) {
        if (i % count == count - 1) continue;
        steepest = std::max<double>(
            steepest,
            std::abs(ground.depths[i + 1] - ground.depths[i]) / ground.step);
      }
    }
    EXPECT_LT(steepest, 1.0);
    EXPECT_LT(most_off, 0.2 + 1e-6);
  }
}

// Logs are long, and trees do not grow through them
TEST(ForestWorld, LaysLogsBesideTheTrees) {
  const auto get_box = [](const GeneratedWorld& world, const auto& thing) {
    AlignedBox3d box;
    for (const Vector3d& point : world.models[thing.model].solids[0].points)
      box.extend(thing.size * point);
    return box;
  };
  int logs = 0;
  for (int seed = 0; seed < 40; ++seed) {
    const GeneratedWorld world = Make({{"type", "forest"}, {"seed", seed}});
    for (const auto& log : world.things) {
      if (log.name.rfind("Log_", 0) != 0) continue;
      ++logs;
      const Vector3d half = 0.5 * get_box(world, log).sizes();
      const Vector2d along =
          (log.turn * Vector3d::UnitX()).head<2>().normalized();
      for (const auto& thing : world.things) {
        if (thing.name.rfind("Tree_", 0) != 0 &&
            thing.name.rfind("Stump_", 0) != 0)
          continue;
        const Vector2d way = (thing.place - log.place).head<2>();
        const double behind =
            std::max(0.0, std::abs(way.dot(along)) - half.x());
        const double beside =
            std::abs(way.x() * along.y() - way.y() * along.x());
        EXPECT_GT(std::hypot(behind, beside),
                  half.y() + 0.5 * get_box(world, thing).sizes().x())
            << log.name << " and " << thing.name << ", seed " << seed;
      }
    }
  }
  EXPECT_GT(logs, 100);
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

class GapSizes : public testing::TestWithParam<std::array<double, 3>> {};

// Width and height in m, and how far they are tilted in degrees
INSTANTIATE_TEST_SUITE_P(Gaps, GapSizes,
                         testing::Values(std::array<double, 3>{1.2, 1.2, 25.0},
                                         std::array<double, 3>{0.4, 1.0, 35.0},
                                         std::array<double, 3>{5.0, 1.6, 12.5},
                                         std::array<double, 3>{10.0, 0.2, 0.0},
                                         std::array<double, 3>{1.8, 4.0, 12.5},
                                         std::array<double, 3>{10.0, 4.0,
                                                               35.0}));

TEST_P(GapSizes, AreAsLargeAsTheWorldSays) {
  const auto [width, height, angle] = GetParam();
  // It looks at a part of the wall around the gap, however far that is tilted
  const double most = std::sin(angle * M_PI / 180.0);
  const Vector2d half(0.5 * (width + most * height) + 0.1,
                      0.5 * (height + most * width) + 0.1);
  const Vector2d step = 0.01 * half;
  // If a line to the north through (0, 0) is in the hull of these points
  const auto is_inside = [](const std::vector<Vector2d>& points) {
    for (const Vector2d& a : points) {
      for (const Vector2d& b : points) {
        const Vector2d side(a.y() - b.y(), b.x() - a.x());
        if (side.norm() < 1e-9 || side.dot(a) > 0.0) continue;
        // Everything is on the other side of the edge from a to b
        if (std::all_of(points.begin(), points.end(), [&](const Vector2d& c) {
              return side.dot(c) <= side.dot(a) + 1e-9;
            }))
          return false;
      }
    }
    return true;
  };
  for (uint64_t seed = 1; seed <= 4; ++seed) {
    const GeneratedWorld world = Make({{"type", "gap"},
                                       {"seed", seed},
                                       {"walls", 2},
                                       {"gap-width", width},
                                       {"gap-height", height},
                                       {"gap-angle", angle}});
    int walls = 0;
    for (const auto& thing : world.things) {
      if (thing.name.rfind("Brickwall", 0) != 0) continue;
      const auto& model = world.models[thing.model];
      const Vector2d center = world.route[2 * walls + 1].tail<2>();
      double top = 0.0;
      for (const auto& solid : model.solids)
        for (const Vector3d& point : solid.points)
          top = std::min(top, thing.place.z() + point.z());
      ++walls;
      // What stops a drone, and what it sees from the south and the north
      double open[3] = {0.0, 0.0, 0.0};  // m^2
      for (double east = -half.x(); east < half.x(); east += step.x()) {
        for (double down = -half.y(); down < half.y(); down += step.y()) {
          const Vector2d line = center + Vector2d(east, down);
          if (line.y() > 0.0 || line.y() < top) continue;  // of the wall
          const auto is_hit = [&](const std::vector<Vector3d>& points) {
            std::vector<Vector2d> seen;
            for (const Vector3d& point : points)
              seen.push_back((thing.place + point).tail<2>() - line);
            return is_inside(seen);
          };
          bool is_closed[3] = {false, false, false};
          for (const auto& solid : model.solids)
            is_closed[0] = is_closed[0] || is_hit(solid.points);
          for (const WorldMesh& mesh : model.looks[0]) {
            for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
              const int first = mesh.triangles[i];
              const float north = mesh.normals[first].x();
              if (std::abs(north) < 0.5f) continue;
              bool& is_seen = is_closed[north < 0.0f ? 1 : 2];
              if (is_seen) continue;
              std::vector<Vector3d> corners;
              for (int k = 0; k < 3; ++k)
                corners.push_back(
                    mesh.points[mesh.triangles[i + k]].cast<double>());
              is_seen = is_hit(corners);
            }
          }
          for (int i = 0; i < 3; ++i)
            open[i] += is_closed[i] ? 0.0 : step.prod();
        }
      }
      for (double area : open) {
        EXPECT_NEAR(area, width * height,
                    2.5 * (step.x() * height + step.y() * width))
            << thing.name << ", seed " << seed;
      }
    }
    EXPECT_EQ(walls, 2);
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

TEST(RoomsWorld, HasCorridorsOfAnyWidth) {
  for (int cm = 80; cm <= 500; cm += 7) {
    // The widest door that it can have, up to 3 m
    const double corridor = cm / 100.0;
    const double door = std::min(300, cm - 20) / 100.0;
    for (int seed = 0; seed < 3; ++seed) {
      const json settings = {{"type", "rooms"},    {"seed", seed},
                             {"turns", 2},         {"corridor-width", corridor},
                             {"door-width", door}, {"clutter", 0}};
      EXPECT_EQ(GetError(settings), "") << corridor << ", seed " << seed;
    }
  }
}

TEST(RoomsWorld, HasPlantsThatEndAtTheWalls) {
  int plants = 0;
  for (int seed = 0; seed < 12; ++seed) {
    const GeneratedWorld world = Make({{"type", "rooms"}, {"seed", seed}});
    std::vector<AlignedBox3d> walls;
    for (const char* name : {"Brickwall_", "Window_"})
      for (const AlignedBox3d& box : GetSolids(world, name))
        walls.push_back(box);
    for (const auto& thing : world.things) {
      if (thing.name.rfind("Plant_", 0) != 0) continue;
      ++plants;
      AlignedBox3d plant;
      for (const WorldMesh& mesh : world.models[thing.model].looks[0])
        for (const auto& point : mesh.points)
          plant.extend(thing.place + thing.turn * point.cast<double>());
      for (const AlignedBox3d& wall : walls)
        EXPECT_FALSE(plant.intersects(wall)) << thing.name << ", seed " << seed;
    }
  }
  EXPECT_GT(plants, 10);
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

// The outer walls of two rooms are in one line or clearly apart
TEST(RoomsWorld, HasNoTinyStepsInItsWalls) {
  int walls = 0;
  for (int seed = 0; seed < 10; ++seed) {
    const GeneratedWorld world =
        Make({{"type", "rooms"}, {"seed", seed}, {"difficulty", 0.1 * seed}});
    std::map<std::string, AlignedBox3d> bricks, plaster;
    for (const Face& face : GetFaces(world, "Brickwall")) {
      if (face.material == "brick") bricks[face.name].extend(face.box);
      if (face.material == "plaster") plaster[face.name].extend(face.box);
    }
    walls += static_cast<int>(bricks.size());
    for (const auto& [name, box] : bricks) {
      const int across = box.sizes().x() < box.sizes().y() ? 0 : 1;
      const Vector3d outside = box.center() - plaster[name].center();
      for (const auto& [other_name, other] : bricks) {
        const int other_across = other.sizes().x() < other.sizes().y() ? 0 : 1;
        const Vector3d other_outside =
            other.center() - plaster[other_name].center();
        if (other_across != across ||
            outside[across] * other_outside[across] < 0.0)
          continue;
        const double step =
            std::abs(box.center()[across] - other.center()[across]);
        const int along = 1 - across;
        const double between = std::max(box.min()[along] - other.max()[along],
                                        other.min()[along] - box.max()[along]);
        EXPECT_TRUE(step < 0.001 || step > 0.29 || between > 0.3)
            << step << " m from " << name << " to " << other_name << ", seed "
            << seed;
      }
    }
  }
  EXPECT_GT(walls, 200);
}

// Two surfaces in the same place would flicker
TEST(RoomsWorld, HasWallsThatMeetWithoutOverlapping) {
  for (int seed = 0; seed < 10; ++seed) {
    const GeneratedWorld world = Make(
        {{"type", "rooms"}, {"seed", seed}, {"difficulty", 0.25 * (seed % 5)}});
    std::vector<Triangle> triangles;
    for (const auto& thing : world.things) {
      if (thing.name.rfind("Brickwall", 0) != 0) continue;
      AddTriangles(thing.name, world.models[thing.model].looks[0],
                   Eigen::Affine3d(Eigen::Translation3d(thing.place)), 1e-4,
                   &triangles);
    }
    for (const auto& [names, area] : GetSharedAreas(triangles))
      ADD_FAILURE() << 1e4 * area << " cm^2 of " << names << ", seed " << seed;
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
      EXPECT_NEAR(world.measures.narrowest_gap, hard ? 1.2 : 1.4, 0.08);
      free_distance[hard] += world.measures.free_distance;
      length[hard] += world.measures.route_length;
    }
  }
  EXPECT_LT(free_distance[1], 0.85 * free_distance[0]);
  EXPECT_GT(length[1], 1.5 * length[0]);
}

TEST(WarehouseWorld, IsNarrowerAndFullerIfItIsHarder) {
  double last = 0.0;
  for (const double difficulty : {0.0, 0.5, 1.0}) {
    const double aisle = 3.2 - 1.4 * difficulty;
    double clutter = 0.0;
    for (int seed = 1; seed <= 8; ++seed) {
      const GeneratedWorld world = Make(
          {{"type", "warehouse"}, {"seed", seed}, {"difficulty", difficulty}});
      EXPECT_TRUE(world.is_indoors);
      EXPECT_NEAR(world.settings["aisle-width"].get<double>(), aisle, 1e-9);
      EXPECT_LT(world.measures.narrowest_gap, aisle + 0.05);
      EXPECT_GT(world.measures.narrowest_gap, 1.05);
      for (const char* name : {"Boxes_", "Pallet_", "Barrel_", "Crate_"})
        clutter += Count(world, name) / 8.0;
    }
    EXPECT_GT(clutter, last + 8.0);
    last = clutter;
  }
}

// The aisles behind the way in the middle are not where those before it are
TEST(WarehouseWorld, HasNoStraightWayThrough) {
  for (const double difficulty : {0.0, 1.0}) {
    const GeneratedWorld world =
        Make({{"type", "warehouse"}, {"seed", 1}, {"difficulty", difficulty}});
    const auto shapes = GetShapes(world, {"Rack", "Goods"});
    const double south = world.start.x(), north = world.goal.x();
    int blocked = 0, ways = 0;
    for (double east = world.area.min().y() + 0.45;
         east < world.area.max().y() - 0.45; east += 0.05) {
      const AlignedBox3d way(Vector3d(south, east - 0.45, -1.7),
                             Vector3d(north, east + 0.45, -1.3));
      ++ways;
      blocked += std::any_of(shapes.begin(), shapes.end(), [&](const auto& it) {
        return it.box.intersects(way);
      });
    }
    EXPECT_GT(ways, 400);
    EXPECT_EQ(blocked, ways);
  }
}

// Whole aisles and racks fit into a hall, so it is as large as it should be
// give or take half of one
TEST(WarehouseWorld, IsAboutAsLargeAsItShouldBe) {
  for (const double aisle : {1.2, 1.8, 2.7, 3.2, 4.0}) {
    for (const double size : {30.0, 33.0, 37.0, 47.0}) {
      const GeneratedWorld world = Make({{"type", "warehouse"},
                                         {"seed", 1},
                                         {"clutter", 0},
                                         {"aisle-width", aisle},
                                         {"length", size},
                                         {"width", size - 10.0}});
      EXPECT_NEAR(world.area.sizes().x(), size, 2.8);
      EXPECT_NEAR(world.area.sizes().y(), size - 10.0, 0.5 * (aisle + 2.5));
      EXPECT_TRUE(world.remarks.empty());
    }
  }
}

TEST(WarehouseWorld, TellsWhenItIsWider) {
  const GeneratedWorld world = Make({{"type", "warehouse"},
                                     {"seed", 1},
                                     {"clutter", 0},
                                     {"aisle-width", 10},
                                     {"width", 8}});
  EXPECT_NEAR(world.area.sizes().y(), 25.8, 1e-6);
  ASSERT_EQ(world.remarks.size(), 1u);
  EXPECT_EQ(world.remarks[0],
            "The hall is 25.8 m wide instead of 8 m, because it has at least "
            "two aisles.");
}

TEST(WarehouseWorld, HasRoomForItsGates) {
  for (int width = 8; width <= 16; ++width) {
    const GeneratedWorld world = Make({{"type", "warehouse"},
                                       {"seed", width},
                                       {"aisle-width", 1.2},
                                       {"width", width}});
    const auto gates = GetShapes(world, {"Rollgate"});
    EXPECT_FALSE(gates.empty());
    for (size_t i = 0; i < gates.size(); ++i) {
      EXPECT_GT(gates[i].box.min().y(), world.area.min().y()) << width;
      EXPECT_LT(gates[i].box.max().y(), world.area.max().y()) << width;
      for (size_t j = 0; j < i; ++j)
        if (gates[i].name != gates[j].name)
          EXPECT_EQ(GetOverlap(gates[i], gates[j]), 0.0)
              << gates[i].name << " and " << gates[j].name << ", " << width;
    }
  }
}

TEST(WarehouseWorld, HasNothingInsideOfSomethingElse) {
  for (int seed = 1; seed <= 6; ++seed) {
    const GeneratedWorld world =
        Make({{"type", "warehouse"}, {"seed", seed}, {"difficulty", 1}});
    const auto shapes =
        GetShapes(world, {"Rack", "Goods", "Boxes", "Pallet", "Barrel", "Crate",
                          "Column", "Brickwall", "Floor", "Rollgate"});
    EXPECT_GT(shapes.size(), 1000u);
    for (size_t i = 0; i < shapes.size(); ++i)
      for (size_t j = 0; j < i; ++j)
        if (shapes[i].name != shapes[j].name)
          EXPECT_LT(GetOverlap(shapes[i], shapes[j]), 0.011)
              << shapes[i].name << " and " << shapes[j].name << " in " << seed;
  }
}

// Sides that something else hides are left out. Whoever looks from outside must
// never see the back of another side through such a hole.
TEST(WarehouseWorld, LeavesOutOnlyWhatIsHidden) {
  const GeneratedWorld world =
      Make({{"type", "warehouse"}, {"seed", 1}, {"difficulty", 1}});
  std::mt19937 random(1);
  std::uniform_real_distribution<double> any(-1.0, 1.0);
  int seen = 0, stacks = 0;
  for (const auto& model : world.models) {
    AlignedBox3d box;
    for (const WorldMesh& mesh : model.looks[0])
      for (const auto& point : mesh.points) box.extend(point.cast<double>());
    std::set<std::string> materials;
    int holes = 0, hits = 0, dark = 0;
    for (int i = 0; i < 500; ++i) {
      Vector3d places[2];
      for (Vector3d& place : places)
        place = Vector3d(any(random), any(random), any(random));
      const Vector3d half = 0.5 * box.sizes();
      const Vector3d to = box.center() + half.cwiseProduct(places[0]);
      const Vector3d from =
          to + 2.0 * box.sizes().norm() * places[1].normalized();
      double closest = 1e9;
      bool is_back = false, is_dark = false;
      for (const WorldMesh& mesh : model.looks[0]) {
        materials.insert(mesh.material);
        for (size_t k = 0; k < mesh.triangles.size(); k += 3) {
          Eigen::Matrix3d corners;
          for (int j = 0; j < 3; ++j)
            corners.col(j) =
                mesh.points[mesh.triangles[k + j]].cast<double>() - from;
          // The line gets to the triangle if all three parts have this sign
          const Vector3d parts = corners.inverse() * (to - from);
          if (!parts.allFinite() || parts.minCoeff() < 0.0) continue;
          const double distance = 1.0 / parts.sum();
          if (distance >= closest) continue;
          closest = distance;
          const Vector3d across = (corners.col(1) - corners.col(0))
                                      .cross(corners.col(2) - corners.col(0));
          is_back = across.dot(to - from) > 0.0;
          is_dark = mesh.material == "plastic_black";
        }
      }
      hits += closest < 1e9;
      holes += is_back;
      dark += is_dark;
    }
    seen += hits > 50;
    EXPECT_LE(holes, 0.01 * hits) << model.name;
    if (model.name != "Boxes" || materials.count("wood") == 0) continue;
    ++stacks;
    EXPECT_LT(dark, 0.04 * hits) << "It is only dark between the boxes";
  }
  EXPECT_GT(seen, 40);
  EXPECT_GT(stacks, 2);
}

TEST(WarehouseWorld, HasForkliftsThatTouchNothing) {
  const auto get_shape = [](const auto& mover, const Vector3d& place,
                            double heading) {
    const bool is_forklift = mover.name[0] == 'F';
    const double length = is_forklift ? 1.3 : 0.2;
    const double width = is_forklift ? 0.6 : 0.2;
    const Vector3d ahead(std::cos(heading), std::sin(heading), 0.0);
    const Vector3d side(-ahead.y(), ahead.x(), 0.0);
    Shape shape{mover.name, {}, ahead, {}};
    for (const double front : {-length, length})
      for (const double right : {-width, width})
        for (const double height : {0.05, 2.1})
          shape.Add(place + front * ahead + right * side -
                    height * Vector3d::UnitZ());
    return shape;
  };
  int count = 0;
  for (int seed = 1; seed <= 8; ++seed) {
    const GeneratedWorld world =
        Make({{"type", "warehouse"}, {"seed", seed}, {"difficulty", 1}},
             {Vector3d::Zero()});
    const auto shapes =
        GetShapes(world, {"Rack", "Goods", "Boxes", "Pallet", "Barrel", "Crate",
                          "Column", "Brickwall", "Rollgate"});
    std::vector<std::vector<Shape>> everybody;  // at each time
    for (const auto& mover : world.movers) {
      const bool is_forklift = mover.name[0] == 'F';
      if (mover.name[0] == 'O') continue;
      count += is_forklift;
      size_t next = 1;
      everybody.resize(1200);
      for (size_t i = 0; i < everybody.size(); ++i) {
        const double time = std::fmod(0.1 * i, mover.times.back());
        if (time < mover.times[next - 1]) next = 1;
        while (mover.times[next] < time) ++next;
        const double part = (time - mover.times[next - 1]) /
                            (mover.times[next] - mover.times[next - 1]);
        const Vector3d place =
            mover.places[next - 1] +
            part * (mover.places[next] - mover.places[next - 1]);
        const double heading =
            mover.headings[next - 1] +
            part * (mover.headings[next] - mover.headings[next - 1]);
        const Shape body = get_shape(mover, place, heading);
        for (const Shape& other : everybody[i])
          ASSERT_EQ(GetOverlap(body, other), 0.0)
              << mover.name << " and " << other.name << " after " << 0.1 * i;
        everybody[i].push_back(body);
        if (!is_forklift || 0.1 * i > mover.times.back()) continue;
        for (const Shape& shape : shapes)
          ASSERT_EQ(GetOverlap(body, shape), 0.0)
              << mover.name << " and " << shape.name << " in " << seed;
        for (const Vector3d& point : body.points)
          ASSERT_GT(point.head<2>().norm(), 2.0) << "Too close to the robot";
      }
    }
  }
  EXPECT_GE(count, 12) << "Some halls only have room for one";
}

// Whether everything is blocked depends on the seed
TEST(WarehouseWorld, TellsWhenItIsTooFull) {
  for (int seed = 1; seed <= 20; ++seed) {
    const std::string error = GetError({{"type", "warehouse"},
                                        {"seed", seed},
                                        {"aisle-width", 1.2},
                                        {"clutter", 1.0},
                                        {"width", 8.0},
                                        {"length", 100.0}});
    if (error.empty()) continue;
    EXPECT_TRUE(Contains(error, "There is no way through this warehouse"));
    return;
  }
  FAIL() << "All have a way";
}
