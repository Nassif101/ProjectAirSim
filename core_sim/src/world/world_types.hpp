// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_WORLD_TYPES_HPP_
#define CORE_SIM_SRC_WORLD_WORLD_TYPES_HPP_

#include <Eigen/Core>
#include <vector>

#include "core_sim/world/generated_world.hpp"
#include "world_settings.hpp"

namespace microsoft {
namespace projectairsim {

// All of these start at the origin, on the ground, and go to the north. They
// put nothing at the places where the robots of the scene start.
using RobotPlaces = std::vector<Eigen::Vector3d>;

// Trees on hilly ground
void MakeForest(const RobotPlaces& robots, WorldSettings* settings,
                GeneratedWorld* world);

// Walls with one gap each
void MakeGaps(const RobotPlaces& robots, WorldSettings* settings,
              GeneratedWorld* world);

// A floor of a building: a corridor with turns, and rooms on both sides
void MakeRooms(const RobotPlaces& robots, WorldSettings* settings,
               GeneratedWorld* world);

// A hall with racks full of pallets
void MakeWarehouse(const RobotPlaces& robots, WorldSettings* settings,
                   GeneratedWorld* world);

// Hilly fields with farms along a road
void MakeField(const RobotPlaces& robots, WorldSettings* settings,
               GeneratedWorld* world);

// Hilly land with an airstrip, for airplanes
void MakeCountryside(const RobotPlaces& robots, WorldSettings* settings,
                     GeneratedWorld* world);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_WORLD_TYPES_HPP_
