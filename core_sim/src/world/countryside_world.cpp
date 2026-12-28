// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "building_models.hpp"
#include "core_sim/error.hpp"
#include "core_sim/math_utils.hpp"
#include "landscape.hpp"
#include "model_builder.hpp"
#include "nature_models.hpp"
#include "world_filler.hpp"
#include "world_ground.hpp"
#include "world_map.hpp"
#include "world_random.hpp"
#include "world_settings.hpp"
#include "world_traffic.hpp"
#include "world_types.hpp"

namespace microsoft {
namespace projectairsim {

using Eigen::AlignedBox2d;
using Eigen::Vector2d;
using Eigen::Vector3d;

namespace {

// Where the strip is. It goes to the north.
struct Strip {
  double south, north, width;  // m
};

double GetTop(const WorldModel& model) {
  float top = 0.0f;
  for (const WorldMesh& mesh : model.looks[0])
    for (const Eigen::Vector3f& point : mesh.points)
      top = std::max(top, -point.z());
  return top;
}

// On one side of the strip, next to where it starts
void AddHangar(const Strip& strip, uint64_t seed, WorldFiller* filler) {
  constexpr int kMostTries = 20;
  const Building hangar = MakeHangar();
  const int model = filler->AddModel(hangar.model);
  const double radius = 0.5 * hangar.size.norm();
  WorldRandom random(seed, "hangar");
  for (int i = 0; i < kMostTries; ++i) {
    const double side = random.IsTrue(0.5) ? 1.0 : -1.0;
    const Vector2d place(
        random.Get(0.0, 30.0),
        side * (0.5 * strip.width + 10.0 + 0.5 * hangar.size.x()));
    if (!filler->IsFree(place, radius)) continue;
    filler->KeepFree(place, radius);
    filler->Add(model, filler->GetGround(place), -0.5 * M_PI * side);
    return;
  }
}

// Whoever takes off to the north or lands to the south has to get over them
void AddEndTrees(const Strip& strip, double height, uint64_t seed,
                 WorldFiller* filler) {
  constexpr double kAway = 60.0, kHalfWidth = 60.0, kStep = 5.0;  // m
  constexpr int kRows = 3;
  if (height <= 0.0) return;
  WorldRandom random(seed, "end trees");
  std::vector<int> models;
  std::vector<double> sizes;
  for (int i = 0; i < 4; ++i) {
    WorldRandom look(seed, "end tree " + std::to_string(i));
    WorldModel tree =
        i % 2 == 0 ? MakeConifer("Tree", &look) : MakeBroadleaf("Tree", &look);
    sizes.push_back(height / GetTop(tree));
    models.push_back(filler->AddModel(std::move(tree)));
  }
  for (int row = 0; row < kRows; ++row) {
    for (double east = -kHalfWidth; east <= kHalfWidth; east += kStep) {
      Vector2d place(strip.north + kAway + row * kStep, east);
      place.x() += random.Get(-1.0, 1.0);
      place.y() += random.Get(-1.0, 1.0);
      const int number = random.GetInt(0, 3);
      const double heading = random.Get(0.0, 2.0 * M_PI);
      const double part = random.Get(0.85, 1.0);
      if (!filler->IsFree(place, 1.2)) continue;
      filler->KeepFree(place, 1.8);
      filler->Add(models[number], filler->GetGround(place), heading,
                  part * sizes[number]);
    }
  }
}

}  // namespace

void MakeCountryside(const RobotPlaces& robots, WorldSettings* settings,
                     GeneratedWorld* world) {
  constexpr double kFlightHeight = 12.0;  // m, of the route
  constexpr double kHighest = 150.0;      // m over the ground, to fly
  constexpr int kMostTries = 10;
  const uint64_t seed = settings->GetSeed();
  const double length = settings->Get("length", 2000.0, 2000.0, 1200.0, 3000.0);
  const double width = settings->Get("width", 2000.0, 2000.0, 1200.0, 3000.0);
  const double approach = 0.07 * length;  // m of flat land at both ends
  Strip strip;
  strip.south = -20.0;
  strip.north = strip.south +
                settings->Get("strip-length", 300.0, 120.0, 60.0, 0.4 * length);
  strip.width = settings->Get("strip-width", 12.0, 12.0, 4.0, 40.0);
  const double end_tree_height =
      settings->Get("end-tree-height", 4.0, 18.0, 0.0, 30.0);

  WorldRandom random(seed, "countryside");
  LandscapeSettings land;
  land.ground_count = 2049;
  land.area.min() << -0.2 * length, -0.5 * width;
  land.area.max() << 0.8 * length, 0.5 * width;
  land.hill_height = settings->Get("hill-height", 10.0, 25.0, 0.0, 60.0);
  land.hill_length = std::max(200.0, 10.0 * land.hill_height);
  const double half_width = 0.5 * strip.width + 15.0;
  land.flat.min() << strip.south - approach, -half_width;
  land.flat.max() << strip.north + approach, half_width;
  land.flat.extend(GetStartBox(robots, kFlatForRobots));
  land.flat_edge = 30.0;
  land.goal << 0.75 * length, 0.0;
  // The road goes around the strip, closer on one side
  land.road_middle << 0.25 * length, (random.IsTrue(0.5) ? 0.1 : -0.1) * width;
  land.road_radii << 0.42 * length, 0.26 * width;
  land.road_waves = 0.3;
  // The power line is behind the strip, however long that is
  land.line_place << std::max(0.35 * length, strip.north + approach + 30.0) +
                         random.Get(0.0, 0.1) * length,
      0.0;
  land.line_heading = 0.5 * M_PI + random.Get(-0.3, 0.3);
  land.buildings = settings->GetCount("buildings", 10.0, 20.0, 0, 60);
  land.farms = (land.buildings + 3) / 4;
  land.trees = settings->Get("trees", 2.0, 4.0, 0.0, 50.0);
  land.field_width = 110.0;
  land.woods = settings->Get("woods", 0.03, 0.08, 0.0, 0.5);
  land.edge_trees = 12.0;
  land.details.min() << strip.south - 150.0, -200.0;
  land.details.max() << strip.north + 150.0, 200.0;
  const Landscape landscape(land, seed, robots);
  settings->TellIfFewer("buildings", landscape.CountBuildings(), world);
  world->ground = landscape.MakeGround();
  world->area.min() << land.area.min(), -kHighest - land.hill_height;
  world->area.max() << land.area.max(), land.hill_height;

  for (int attempt = 0; attempt < kMostTries; ++attempt) {
    world->models.clear();
    world->things.clear();
    WorldFiller filler(world);
    world->goal = filler.GetGround(land.goal) + kFlightHeight * kUpwards;
    filler.KeepFree(world->start.head<2>(), 4.0);
    filler.KeepFree(land.goal, 10.0);
    for (const Vector3d& robot : robots) filler.KeepFree(robot.head<2>(), 3.0);
    filler.Add(
        filler.AddModel(MakeRunway(strip.north - strip.south, strip.width)),
        filler.GetGround(Vector2d(strip.south, 0.0)));
    AddHangar(strip, seed, &filler);
    AddEndTrees(strip, end_tree_height, seed, &filler);
    landscape.AddThings(attempt, &filler);

    const WorldMap map(*world, kFlightHeight - 2.0, kFlightHeight + 3.0, 4.0,
                       25.0);
    if (!filler.FindRoute(map, kFlightHeight, 10.0)) continue;
    AddVehicles(3.0, landscape.GetRoad().GetPlaces(), robots, settings, world);
    // They cross the strip near its start
    AddPeople(3.0, 0.4, robots, settings, world,
              AlignedBox2d(Vector2d(-40.0, -50.0), Vector2d(100.0, 50.0)));
    AddOtherDrones(3.0, kFlightHeight, map, robots, settings, world);
    return;
  }
  throw Error("There is no way through this countryside. Give it fewer trees.");
}

}  // namespace projectairsim
}  // namespace microsoft
