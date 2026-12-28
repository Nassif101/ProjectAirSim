// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_BUILDING_MODELS_HPP_
#define CORE_SIM_SRC_WORLD_BUILDING_MODELS_HPP_

#include <Eigen/Core>

#include "core_sim/world/generated_world.hpp"
#include "world_random.hpp"

namespace microsoft {
namespace projectairsim {

// A building with its middle at the origin and its front to the north. Its
// walls go a bit into the ground, so that it can stand on a slope.
struct Building {
  WorldModel model;
  Eigen::Vector2d size;  // m, to the north and to the east, with its roof
};

Building MakeHouse(WorldRandom* random);
Building MakeBarn(WorldRandom* random);
Building MakeGarage(WorldRandom* random);
Building MakeSilo(WorldRandom* random);
Building MakeHangar();

// 3 m of a wooden fence to the north. Every second piece has to be the other
// one.
constexpr double kFenceLength = 3.0;  // m
WorldModel MakeFence(bool is_second);

// A wooden mast for a power line that goes to the north
constexpr double kCableHeight = 8.72;  // m, of the two lower ones of its cables
WorldModel MakeMast();

// The three cables from one mast to the next one. Where they hang the lowest,
// they are so many m below the line between their ends. Their place is on the
// first mast, at the height of the lower ones.
WorldModel MakeCables(const Eigen::Vector3d& to_next, double sag);

// A round bale of straw that lies on the ground
WorldModel MakeStrawbale();

// The asphalt and the lines of an airstrip that goes from the origin to the
// north. It lies flat on the ground, and wheels roll on the ground below it.
WorldModel MakeRunway(double length, double width);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_BUILDING_MODELS_HPP_
