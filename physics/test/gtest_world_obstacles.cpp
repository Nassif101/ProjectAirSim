// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Tests of what vehicles hit in the worlds that the simulator makes itself

#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "convex_shape.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/world/world_generator.hpp"
#include "gtest/gtest.h"
#include "physics_world.hpp"
#include "world_obstacles.hpp"

namespace projectairsim = microsoft::projectairsim;

using Eigen::AlignedBox3d;
using Eigen::Vector3d;
using nlohmann::json;
using projectairsim::GeneratedWorld;
using projectairsim::Obstacles;
using projectairsim::WorldMesh;
using projectairsim::WorldModel;
using projectairsim::WorldThing;

namespace {

constexpr double kAccuracy = 0.07;  // m

// Vehicles get a bit into leaves before something stops them
bool IsSoft(const std::string& material) {
  const std::set<std::string> soft = {"needles", "leaves"};
  return soft.count(material) > 0;
}

double GetDistance(const Vector3d& place, const WorldModel& model,
                   double farthest = 1e9) {
  double distance = farthest;
  for (const auto& solid : model.solids) {
    AlignedBox3d box;
    for (const Vector3d& point : solid.points) box.extend(point);
    if (box.exteriorDistance(place) - solid.radius >= distance) continue;
    projectairsim::Separation separation;
    if (!projectairsim::FindSeparation(
            projectairsim::MakeConvexShape({place}),
            projectairsim::MakeConvexShape(solid.points), Vector3d::UnitX(),
            &separation)) {
      return 0.0;
    }
    distance = std::min(distance, separation.gap - solid.radius);
  }
  return std::max(0.0, distance);
}

// To the closest solid or to the ground
double GetDistance(const Vector3d& place, const GeneratedWorld& world) {
  double distance =
      std::abs(world.ground.GetDepth(place.x(), place.y()) - place.z());
  for (const WorldThing& thing : world.things) {
    const Vector3d there =
        thing.turn.conjugate() * (place - thing.place) / thing.size;
    distance = thing.size * GetDistance(there, world.models[thing.model],
                                        distance / thing.size);
  }
  return distance;
}

// To the closest place on a triangle, see "Real-Time Collision Detection" by
// C. Ericson, 5.1.5
double GetDistance(const Vector3d& p, const Vector3d& a, const Vector3d& b,
                   const Vector3d& c) {
  const Vector3d ab = b - a, ac = c - a, ap = p - a, bp = p - b, cp = p - c;
  const double d1 = ab.dot(ap), d2 = ac.dot(ap), d3 = ab.dot(bp),
               d4 = ac.dot(bp), d5 = ab.dot(cp), d6 = ac.dot(cp);
  if (d1 <= 0 && d2 <= 0) return ap.norm();
  if (d3 >= 0 && d4 <= d3) return bp.norm();
  if (d6 >= 0 && d5 <= d6) return cp.norm();
  const double vc = d1 * d4 - d3 * d2, vb = d5 * d2 - d1 * d6,
               va = d3 * d6 - d5 * d4;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return (ap - d1 / (d1 - d3) * ab).norm();
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return (ap - d2 / (d2 - d6) * ac).norm();
  if (va <= 0 && d4 >= d3 && d5 >= d6)
    return (bp - (d4 - d3) / (d4 - d3 + d5 - d6) * (c - b)).norm();
  return std::abs(ap.dot(ab.cross(ac).normalized()));
}

double GetDistance(const Vector3d& place, const std::vector<WorldMesh>& look,
                   double farthest) {
  double distance = farthest;
  for (const WorldMesh& mesh : look) {
    for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
      Vector3d corners[3];
      AlignedBox3d box;
      for (int j = 0; j < 3; ++j) {
        corners[j] = mesh.points[mesh.triangles[i + j]].cast<double>();
        box.extend(corners[j]);
      }
      if (box.exteriorDistance(place) >= distance) continue;
      distance = std::min(
          distance, GetDistance(place, corners[0], corners[1], corners[2]));
    }
  }
  return distance;
}

GeneratedWorld Make(const std::string& type, int seed, double difficulty,
                    const nlohmann::json& more = nlohmann::json::object()) {
  nlohmann::json settings = {
      {"type", type}, {"seed", seed}, {"difficulty", difficulty}};
  settings.update(more);
  return projectairsim::MakeWorld(settings, {}, 0.94);
}

// From some points around a place to the closest solid thing
double GetRoom(const std::vector<Vector3d>& around, double radius,
               const Vector3d& place, const Obstacles& obstacles,
               bool with_ground, std::string* what) {
  std::vector<Vector3d> points;
  for (const Vector3d& point : around) points.push_back(place + point);
  const auto shape = projectairsim::MakeConvexShape(points);
  AlignedBox3d region = shape.GetBox();
  region.min().array() -= 0.5 + radius;
  region.max().array() += 0.5 + radius;
  double closest = 0.5;
  for (const auto& piece : obstacles.Find(region)) {
    const std::string name = obstacles.GetName(piece.obstacle);
    if (!with_ground && name == "Ground") continue;
    projectairsim::Separation separation;
    const double gap =
        projectairsim::FindSeparation(shape, piece.GetShape(),
                                      Vector3d::UnitX(), &separation)
            ? separation.gap - piece.GetShape().radius - radius
            : -radius;
    if (gap >= closest) continue;
    closest = gap;
    *what = name;
  }
  return closest;
}

// How much room a disc as wide as the drone has on the route
double GetRoomOnRoute(const GeneratedWorld& world, std::string* what) {
  Obstacles obstacles;
  projectairsim::AddWorld(world, &obstacles);
  std::vector<Vector3d> disc;
  for (int i = 0; i < 12; ++i) {
    const double angle = M_PI * i / 6.0;
    disc.emplace_back(0.47 * std::cos(angle), 0.47 * std::sin(angle), 0.0);
  }
  double closest = 1.0;
  for (size_t i = 1; i < world.route.size(); ++i) {
    const Vector3d from = world.route[i - 1], way = world.route[i] - from;
    const int parts = 1 + static_cast<int>(way.norm() / 0.1);
    for (int part = 0; part <= parts; ++part) {
      std::string name;
      const double room =
          GetRoom(disc, 0.0, from + static_cast<double>(part) / parts * way,
                  obstacles, true, &name);
      if (room >= closest) continue;
      closest = room;
      *what = name;
    }
  }
  return closest;
}

}  // namespace

class ObstaclesOfWorld : public testing::TestWithParam<std::string> {};

INSTANTIATE_TEST_SUITE_P(Types, ObstaclesOfWorld,
                         testing::ValuesIn(projectairsim::GetWorldTypes()),
                         [](const auto& info) { return info.param; });

// Whoever flies into something that a camera shows has to hit it, or something
// else that is there: at the corner of a house, the bricks of one wall cover
// the end of the other one
TEST_P(ObstaclesOfWorld, AreWhereSomethingIsToBeSeen) {
  const GeneratedWorld world = Make(GetParam(), 1, 1.0);
  std::vector<std::vector<Vector3d>> far_away(world.models.size());
  for (size_t i = 0; i < world.models.size(); ++i) {
    for (const WorldMesh& mesh : world.models[i].looks[0]) {
      if (IsSoft(mesh.material)) continue;
      std::vector<Vector3d> points;
      for (const auto& point : mesh.points)
        points.push_back(point.cast<double>());
      for (size_t k = 0; k < mesh.triangles.size(); k += 3) {
        Vector3d middle = Vector3d::Zero();
        for (size_t j = k; j < k + 3; ++j)
          middle += mesh.points[mesh.triangles[j]].cast<double>() / 3.0;
        points.push_back(middle);
      }
      for (const Vector3d& point : points) {
        if (GetDistance(point, world.models[i]) > kAccuracy)
          far_away[i].push_back(point);
      }
    }
  }
  for (const WorldThing& thing : world.things) {
    for (const Vector3d& point : far_away[thing.model]) {
      const Vector3d place = thing.place + thing.turn * (thing.size * point);
      EXPECT_LT(GetDistance(place, world), kAccuracy) << thing.name;
    }
  }
}

// And there must be nothing that a camera does not show
TEST_P(ObstaclesOfWorld, AreNotWhereNothingIsToBeSeen) {
  const GeneratedWorld world = Make(GetParam(), 2, 1.0);
  for (size_t i = 0; i < world.models.size(); ++i) {
    // Those of people and other drones are simpler than what is to be seen
    if (std::any_of(world.movers.begin(), world.movers.end(),
                    [&](const auto& mover) {
                      return mover.model == static_cast<int>(i);
                    }))
      continue;
    const WorldModel& model = world.models[i];
    double farthest = 0.0;
    for (const auto& solid : model.solids) {
      const auto shape =
          projectairsim::MakeConvexShape(solid.points, solid.radius);
      for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
          for (int z = -1; z <= 1; ++z) {
            const Vector3d way = Vector3d(x, y, z).normalized();
            if (!way.allFinite() || way.isZero()) continue;
            // The place of the solid that is the farthest in this direction
            const auto end =
                *std::max_element(solid.points.begin(), solid.points.end(),
                                  [&](const Vector3d& a, const Vector3d& b) {
                                    return a.dot(way) < b.dot(way);
                                  });
            const Vector3d place = end + solid.radius * way;
            // It can be inside of another one
            WorldModel others = model;
            others.solids.erase(others.solids.begin() +
                                (&solid - &model.solids[0]));
            if (!others.solids.empty() && GetDistance(place, others) < 1e-6)
              continue;
            farthest =
                std::max(farthest, GetDistance(place, model.looks[0], 1.0));
          }
        }
      }
    }
    EXPECT_LT(farthest, kAccuracy) << model.name;
  }
}

TEST_P(ObstaclesOfWorld, HaveTheGroundOfTheWorld) {
  const GeneratedWorld world = Make(GetParam(), 3, 0.5);
  Obstacles obstacles;
  projectairsim::AddWorld(world, &obstacles);
  const double width = (world.ground.count - 1) * world.ground.step;
  int seen = 0;
  for (int i = 0; i < 400; ++i) {
    const double north =
        world.ground.place.x() + std::fmod(0.377 * i, 1) * width;
    const double east =
        world.ground.place.y() + std::fmod(0.618 * i, 1) * width;
    const double depth = world.ground.GetDepth(north, east);
    projectairsim::Ground ground;
    ASSERT_TRUE(obstacles.FindGround({north, east, depth - 0.02}, &ground));
    if (std::abs(ground.depth - 0.02) < 1e-3) ++seen;
  }
  // Something lies or stands on the others
  EXPECT_GT(seen, GetParam() == "rooms" ? 300 : 370);

  // It goes on beyond its edge, so that nobody falls forever
  projectairsim::Ground ground;
  ASSERT_TRUE(obstacles.FindGround({5000.0, -3000.0, -1.0}, &ground));
  EXPECT_GE(ground.depth, 1.0 - 1e-6);
  EXPECT_LT(ground.depth, 20.0);
}

TEST_P(ObstaclesOfWorld, LeaveTheRouteFree) {
  for (int seed = 0; seed < 6; ++seed) {
    std::string what;
    const GeneratedWorld world = Make(GetParam(), seed, 0.2 * seed);
    EXPECT_GT(GetRoomOnRoute(world, &what), 0.0)
        << what << " with seed " << seed;
  }
}

TEST(ObstaclesOfWorlds, LeaveTheRouteFreeOnTheHighestHills) {
  for (const auto& [type, height, seeds] :
       std::vector<std::tuple<std::string, double, int>>{
           {"forest", 30.0, 20},
           {"field", 40.0, 4},
           {"countryside", 60.0, 1}}) {
    for (int seed = 0; seed < seeds; ++seed) {
      std::string what;
      const GeneratedWorld world =
          Make(type, seed, 0.5, {{"hill-height", height}});
      EXPECT_GT(GetRoomOnRoute(world, &what), 0.0)
          << what << " with seed " << seed << " of " << type;
    }
  }
}

// Neither people nor vehicles or drones touch anything on their paths
void ExpectNobodyTouchesAnything(const GeneratedWorld& world) {
  Obstacles obstacles;
  projectairsim::AddWorld(world, &obstacles);
  for (const auto& mover : world.movers) {
    // People step over what is not higher than 0.1 m
    std::vector<projectairsim::WorldSolid> body = {
        {{{0.0, 0.0, -0.4}, {0.0, 0.0, -1.5}}, 0.3}};
    if (mover.name.compare(0, 6, "Person") != 0)
      body = world.models[mover.model].solids;
    double closest = 1.0;
    std::string what;
    for (size_t i = 0; i < mover.places.size(); ++i) {
      const auto turn = Eigen::AngleAxisd(mover.headings[i], Vector3d::UnitZ());
      for (const auto& solid : body) {
        std::vector<Vector3d> around;
        for (const Vector3d& point : solid.points)
          around.push_back(turn * point);
        std::string name;
        const double room = GetRoom(around, solid.radius, mover.places[i],
                                    obstacles, false, &name);
        if (room >= closest) continue;
        closest = room;
        what = name;
      }
    }
    EXPECT_GT(closest, 0.0)
        << mover.name << " and " << what << " in " << world.settings.dump();
  }
}

TEST_P(ObstaclesOfWorld, AreNotInTheWayOfOthers) {
  for (int seed = 0; seed < 6; ++seed)
    ExpectNobodyTouchesAnything(Make(GetParam(), seed, 1.0 - 0.1 * seed));
}

TEST(ObstaclesOfWorlds, AreSeenByPeopleOnSlopes) {
  // Here a log lies along a hill
  ExpectNobodyTouchesAnything(Make("forest", 9, 1.0));
  ExpectNobodyTouchesAnything(Make("forest", 53, 0.75));
  ExpectNobodyTouchesAnything(Make("forest", 64, 1.0));
  ExpectNobodyTouchesAnything(Make("forest", 103, 0.75));
}

TEST(AddWorld, PutsSolidsWhereTheirThingsAre) {
  GeneratedWorld world;
  world.models.emplace_back();
  world.models[0].solids.push_back(
      {{Vector3d::Zero(), Vector3d(2, 0, 0)}, 0.1});
  world.things.emplace_back();
  world.things[0].name = "Pole";
  world.things[0].place << 10, 20, -3;
  world.things[0].turn = Eigen::AngleAxisd(M_PI / 2, Vector3d::UnitZ());
  world.things[0].size = 2.0;
  Obstacles obstacles;
  projectairsim::AddWorld(world, &obstacles);

  const auto pieces = obstacles.Find(
      AlignedBox3d(Vector3d(-100, -100, -100), Vector3d(100, 100, 100)));
  ASSERT_EQ(pieces.size(), 1u);
  EXPECT_EQ(obstacles.GetName(pieces[0].obstacle), "Pole");
  // 4 m long to the east and 0.4 m thick
  const AlignedBox3d box = pieces[0].GetShape().GetBox();
  EXPECT_TRUE(box.min().isApprox(Vector3d(9.8, 19.8, -3.2), 1e-6));
  EXPECT_TRUE(box.max().isApprox(Vector3d(10.2, 24.2, -2.8), 1e-6));
}

TEST(PhysicsWorld, KeepsItsOwnWorld) {
  projectairsim::PhysicsWorld physics;
  EXPECT_TRUE(physics.GetObstacles().IsEmpty());
  const auto world =
      std::make_shared<const GeneratedWorld>(Make("gap", 1, 0.0));
  physics.SetWorld(world);
  const AlignedBox3d everything(Vector3d(-100, -100, -100),
                                Vector3d(100, 100, 100));
  const auto get_names = [&]() {
    std::set<std::string> names;
    for (const auto& piece : physics.GetObstacles().Find(everything))
      names.insert(physics.GetObstacles().GetName(piece.obstacle));
    return names;
  };
  const auto names = get_names();
  EXPECT_EQ(names.count("Ground"), 1u);
  EXPECT_EQ(names.count("Brickwall_1"), 1u);

  // The program that shows the world adds something and forgets it again
  physics.GetObstacles().Add("Balloon", {Vector3d(0, 0, -5)}, 1.0);
  EXPECT_EQ(get_names().size(), names.size() + 1);
  physics.ClearObstacles();
  EXPECT_EQ(get_names(), names);

  physics.RemoveAllBodiesAndModels();
  EXPECT_TRUE(physics.GetObstacles().IsEmpty());
  physics.ClearObstacles();
  EXPECT_TRUE(physics.GetObstacles().IsEmpty());
}

// The world shows sensors more details than what vehicles hit
TEST(PhysicsWorld, LeavesItToItsWorldToShowItself) {
  projectairsim::PhysicsWorld physics;
  physics.SetWorld(std::make_shared<GeneratedWorld>(
      projectairsim::MakeWorld({{"type", "forest"}, {"seed", 2}}, {}, 1.0)));
  projectairsim::Surroundings surroundings;
  physics.ShowTo(&surroundings);
  projectairsim::HiddenThings hidden;
  const auto look = [&]() {
    std::set<std::string> seen;
    for (int i = 0; i < 360; ++i) {
      projectairsim::Ray ray;
      ray.from = {30, 0, -2};
      ray.direction = {std::cos(i * M_PI / 180), std::sin(i * M_PI / 180), 0.1};
      ray.farthest = 100.0;
      seen.insert(surroundings.GetThings().GetName(
          surroundings.Look({ray}, &hidden)[0].thing));
    }
    return seen;
  };
  EXPECT_EQ(look(), (std::set<std::string>{""}));
  physics.GetObstacles().Add("Lamp", {{35, 0, -2}}, 1.0);
  EXPECT_EQ(look(), (std::set<std::string>{"", "Lamp"}));
  physics.ClearObstacles();
  EXPECT_EQ(look(), (std::set<std::string>{""}));
}
