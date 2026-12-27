// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_FURNITURE_MODELS_HPP_
#define CORE_SIM_SRC_WORLD_FURNITURE_MODELS_HPP_

#include <Eigen/Core>

#include "core_sim/world/generated_world.hpp"
#include "world_random.hpp"

namespace microsoft {
namespace projectairsim {

// Something that stands on the floor. Its back is on the southern side.
struct Furniture {
  WorldModel model;
  Eigen::Vector2d size;  // m, from back to front and from side to side
};

Furniture MakeTable(WorldRandom* random);
Furniture MakeChair(WorldRandom* random);
Furniture MakeDesk(WorldRandom* random);
Furniture MakeShelf(WorldRandom* random);
Furniture MakeSofa(WorldRandom* random);
Furniture MakeCabinet(WorldRandom* random);
Furniture MakePlant(WorldRandom* random);
Furniture MakeBoxes(WorldRandom* random);  // of cardboard
Furniture MakeBin(WorldRandom* random);

// A flat one. It is below the origin, and hangs on wires of this length in m
// or is fixed to the ceiling.
WorldModel MakeCeilingLamp(double wire = 0.0);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_FURNITURE_MODELS_HPP_
