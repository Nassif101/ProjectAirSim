// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "core_sim/error.hpp"
#include "core_sim/math_utils.hpp"
#include "model_builder.hpp"
#include "nature_models.hpp"
#include "world_filler.hpp"
#include "world_ground.hpp"
#include "world_random.hpp"
#include "world_traffic.hpp"
#include "world_types.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox2d;
using Eigen::Vector2d;
using Eigen::Vector3d;

constexpr double kFlightHeight = 1.8;  // m, of the route
constexpr double kFlatStart = 4.0;     // m around the start

// How far a model gets from south to north
double GetLength(const WorldModel& model) {
  Eigen::AlignedBox3d box;
  for (const WorldSolid& solid : model.solids)
    for (const Vector3d& point : solid.points) box.extend(point);
  return box.sizes().x();
}

WorldGround MakeHills(uint64_t seed, double height, const AlignedBox2d& area,
                      double margin, const AlignedBox2d& start) {
  const WorldNoise hills(seed, "hills"), moss(seed, "moss"), soil(seed, "soil");
  // m, from one hill to the next, about. High ones would be too steep if they
  // were not longer.
  const double length = std::max(38.0, 6.3 * height);
  const auto get_height = [&](double north, double east) {
    const double here = hills.GetRough(north / length, east / length, 4);
    const double at_start = hills.GetRough(0.0, 0.0, 4);
    const double part =
        RiseBetween(kFlatStart, 4.0 * kFlatStart,
                    start.exteriorDistance(Vector2d(north, east)));
    return 0.65 * height * part * (here - at_start);
  };
  const auto get_shares = [&](double north, double east) {
    const double green =
        RiseBetween(0.0, 0.5, moss.GetRough(north / 9.0, east / 9.0, 3));
    const double brown =
        RiseBetween(0.15, 0.5, soil.GetRough(north / 6.0, east / 6.0, 3));
    return std::vector<double>{(1.0 - green) * (1.0 - brown),
                               green * (1.0 - brown), brown};
  };
  return MakeGround(area, margin, 257, get_height,
                    {"forest_floor", "moss", "soil"}, get_shares);
}

}  // namespace

void MakeForest(const RobotPlaces& robots, WorldSettings* settings,
                GeneratedWorld* world) {
  constexpr double kMargin = 40.0;  // m, the forest goes on around the area
  constexpr int kMostTries = 20;
  const uint64_t seed = settings->GetSeed();
  const double spacing = settings->Get("tree-spacing", 7.0, 5.0, 2.5, 100.0);
  const double hills = settings->Get("hill-height", 2.0, 6.0, 0.0, 30.0);
  const double undergrowth = settings->Get("undergrowth", 0.5, 1.5, 0.0, 5.0);
  const double length = settings->Get("length", 60.0, 60.0, 20.0, 300.0);
  const double width = settings->Get("width", 60.0, 60.0, 20.0, 300.0);

  const AlignedBox2d area(Vector2d(-5.0, -0.5 * width),
                          Vector2d(length + 5.0, 0.5 * width));
  world->ground = MakeHills(seed, hills, area, kMargin,
                            GetStartBox(robots, kFlatForRobots));
  world->area.min() << area.min(), -30.0 - hills;
  world->area.max() << area.max(), hills;

  // The trees grow at random places, as in https://arxiv.org/abs/2110.05113.
  // If they leave no way to the goal, others have to do.
  for (int attempt = 0; attempt < kMostTries; ++attempt) {
    world->models.clear();
    world->things.clear();
    WorldFiller filler(world);
    world->goal = filler.GetGround({length, 0.0}) + kFlightHeight * kUpwards;
    filler.KeepFree(world->start.head<2>(), 2.5);
    filler.KeepFree(world->goal.head<2>(), 2.0);
    for (const Vector3d& robot : robots) filler.KeepFree(robot.head<2>(), 2.0);

    const auto conifers =
        filler.AddModels(5, "Tree", seed, MakeConifer, "conifer");
    const auto broadleaves =
        filler.AddModels(3, "Tree", seed, MakeBroadleaf, "broadleaf");
    const auto bushes = filler.AddModels(4, "Bush", seed, MakeBush, "bush");
    const auto rocks = filler.AddModels(4, "Rock", seed, MakeRock, "rock");
    const auto logs = filler.AddModels(2, "Log", seed, MakeLog, "log");
    const auto stumps = filler.AddModels(2, "Stump", seed, MakeStump, "stump");

    const std::string again = attempt > 0 ? " " + std::to_string(attempt) : "";
    const WorldNoise mixture(seed, "mixture");
    WorldRandom random(seed, "trees" + again);
    const Vector2d edge = Vector2d::Constant(kMargin - 3.0);
    const AlignedBox2d wood(area.min() - edge, area.max() + edge);
    const double size = wood.sizes().prod();  // m²
    const auto pick = [&](const std::vector<int>& models) {
      return models[random.GetInt(0, static_cast<int>(models.size()) - 1)];
    };
    Vector2d place;
    for (int i = static_cast<int>(size / (spacing * spacing)); i > 0; --i) {
      if (!filler.TakePlace(wood, 0.6, &random, &place)) break;
      const bool has_leaves =
          mixture.GetRough(place.x() / 25.0, place.y() / 25.0, 2) >
          random.Get(0.1, 0.5);
      const int model = pick(has_leaves ? broadleaves : conifers);
      const double heading = random.Get(0.0, 2.0 * M_PI);
      filler.Add(model, filler.GetGround(place), heading,
                 random.Get(0.8, 1.15));
    }

    // What grows and lies between them. The rest of the wood needs less of it.
    random = WorldRandom(seed, "undergrowth" + again);
    const Vector2d border = Vector2d::Constant(10.0);
    const AlignedBox2d inner(area.min() - border, area.max() + border);
    const double part = undergrowth * inner.sizes().prod();
    for (int i = static_cast<int>(part / 90.0); i > 0; --i) {
      if (!filler.TakePlace(inner, 0.7, &random, &place)) break;
      const int model = pick(bushes);
      const double heading = random.Get(0.0, 2.0 * M_PI);
      filler.Add(model, filler.GetGround(place), heading, random.Get(0.7, 1.2));
    }
    for (int i = static_cast<int>(part / 180.0); i > 0; --i) {
      if (!filler.TakePlace(inner, 0.5, &random, &place)) break;
      const int model = pick(rocks);
      const double heading = random.Get(0.0, 2.0 * M_PI);
      filler.Add(model, filler.GetGround(place),
                 filler.GetSlope(place, heading, 1.0), random.Get(0.6, 1.4));
    }
    for (int i = static_cast<int>(part / 700.0); i > 0; --i) {
      const int model = pick(logs);
      const double length = GetLength(world->models[model]);
      double heading;
      if (!filler.TakeLongPlace(inner, length, 0.4, &random, &place, &heading))
        break;
      filler.Add(model, filler.GetGround(place),
                 filler.GetSlope(place, heading, length));
    }
    for (int i = static_cast<int>(part / 500.0); i > 0; --i) {
      if (!filler.TakePlace(inner, 0.5, &random, &place)) break;
      const int model = pick(stumps);
      const double heading = random.Get(0.0, 2.0 * M_PI);
      filler.Add(model, filler.GetGround(place), heading);
    }

    const WorldMap map(*world, kFlightHeight - 0.4, kFlightHeight + 0.4, 0.2,
                       4.0);
    if (!filler.FindRoute(map, kFlightHeight)) continue;
    AddPeople(3.0, 0.2, robots, settings, world);
    AddOtherDrones(3.0, kFlightHeight, map, robots, settings, world);
    return;
  }
  throw Error(
      "There is no way through this forest. Give it more tree-spacing.");
}

}  // namespace projectairsim
}  // namespace microsoft
