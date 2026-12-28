// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>

#include "core_sim/error.hpp"
#include "core_sim/math_utils.hpp"
#include "landscape.hpp"
#include "model_builder.hpp"
#include "world_filler.hpp"
#include "world_ground.hpp"
#include "world_random.hpp"
#include "world_traffic.hpp"
#include "world_types.hpp"

namespace microsoft {
namespace projectairsim {

using Eigen::Vector2d;
using Eigen::Vector3d;

void MakeField(const RobotPlaces& robots, WorldSettings* settings,
               GeneratedWorld* world) {
  constexpr double kFlightHeight = 3.0;  // m, of the route
  constexpr double kHighest = 60.0;      // m over the ground, for surveys
  constexpr int kMostTries = 20;
  const uint64_t seed = settings->GetSeed();
  LandscapeSettings land;
  land.hill_height = settings->Get("hill-height", 3.0, 12.0, 0.0, 40.0);
  land.hill_length = std::max(65.0, 5.0 * land.hill_height);
  land.buildings = settings->GetCount("buildings", 4.0, 14.0, 0, 60);
  land.trees = settings->Get("trees", 10.0, 30.0, 0.0, 200.0);
  const double length = settings->Get("length", 200.0, 200.0, 80.0, 600.0);
  const double width = settings->Get("width", 200.0, 200.0, 80.0, 600.0);

  land.area.min() << -5.0, -0.5 * width;
  land.area.max() << length + 5.0, 0.5 * width;
  land.details = land.area;
  land.flat = GetStartBox(robots, kFlatForRobots);
  land.goal << length, 0.0;
  land.road_middle << 0.5 * length, 0.0;
  land.road_radii << 0.33 * length, 0.33 * width;
  WorldRandom random(seed, "field");
  land.line_place << random.Get(0.42, 0.58) * length, 0.0;
  land.line_heading = 0.5 * M_PI + random.Get(-0.45, 0.45);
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
    filler.KeepFree(land.goal, 3.0);
    for (const Vector3d& robot : robots) filler.KeepFree(robot.head<2>(), 3.0);
    landscape.AddThings(attempt, &filler);

    // There is enough room to fly around trees and not below them
    const WorldMap map(*world, kFlightHeight - 1.0, kFlightHeight + 2.0, 0.5,
                       6.0);
    if (!filler.FindRoute(map, kFlightHeight)) continue;
    AddVehicles(3.0, landscape.GetRoad().GetPlaces(), robots, settings, world);
    AddPeople(3.0, 0.4, robots, settings, world);
    AddOtherDrones(3.0, kFlightHeight, map, robots, settings, world);
    return;
  }
  throw Error("There is no way through this field. Give it fewer trees.");
}

}  // namespace projectairsim
}  // namespace microsoft
