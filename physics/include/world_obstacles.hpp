// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_WORLD_OBSTACLES_HPP_
#define PHYSICS_INCLUDE_WORLD_OBSTACLES_HPP_

#include "core_sim/world/generated_world.hpp"
#include "obstacles.hpp"

namespace microsoft {
namespace projectairsim {

// Adds everything that vehicles can hit in a world that the simulator has made:
// its ground and all things that stay where they are, with their names
void AddWorld(const GeneratedWorld& world, Obstacles* obstacles);

// What vehicles can hit of somebody that looks like this, seen from its place
std::vector<ConvexShape> MakeShapes(const WorldModel& model);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_WORLD_OBSTACLES_HPP_
