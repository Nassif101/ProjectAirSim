// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_WORLD_TRAFFIC_HPP_
#define CORE_SIM_SRC_WORLD_WORLD_TRAFFIC_HPP_

#include <vector>

#include "core_sim/world/generated_world.hpp"
#include "world_map.hpp"
#include "world_settings.hpp"
#include "world_types.hpp"

namespace microsoft {
namespace projectairsim {

// These belong to the end of a world, because they go around what is there. An
// easy world has none of them, and a hard one has `most`.

// People who walk around. `step` is that of the map for their ways, in m. They
// stay in the area if there is one.
void AddPeople(double most, double step, const RobotPlaces& robots,
               WorldSettings* settings, GeneratedWorld* world,
               const Eigen::AlignedBox2d& area = {});

// Forklifts that drive by themselves
void AddForklifts(double most, double step, const RobotPlaces& robots,
                  WorldSettings* settings, GeneratedWorld* world);

// Cars and vans that go around on a closed road, which is given by places in
// its middle
void AddVehicles(double most, const std::vector<Eigen::Vector2d>& road,
                 const RobotPlaces& robots, WorldSettings* settings,
                 GeneratedWorld* world);

// Other drones, this high over the ground. The map has to be for that height.
void AddOtherDrones(double most, double height, const WorldMap& map,
                    const RobotPlaces& robots, WorldSettings* settings,
                    GeneratedWorld* world);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_WORLD_TRAFFIC_HPP_
