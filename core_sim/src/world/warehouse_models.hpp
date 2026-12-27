// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_WAREHOUSE_MODELS_HPP_
#define CORE_SIM_SRC_WORLD_WAREHOUSE_MODELS_HPP_

#include "core_sim/world/generated_world.hpp"
#include "furniture_models.hpp"
#include "world_random.hpp"

namespace microsoft {
namespace projectairsim {

constexpr double kBay = 2.8;        // m, from one post of a rack to the next
constexpr double kRackDepth = 1.1;  // m

// A rack for pallets that goes so many bays to the north. They stand on the
// floor and on three levels above it.
WorldModel MakeRack(int bays);

// All pallets in one bay of a rack, seen from its middle. `filled` is the part
// of the places that are not empty.
WorldModel MakeGoods(double filled, WorldRandom* random);

// A pallet with something on it, or some empty ones, to stand on the floor
Furniture MakePallet(WorldRandom* random);

// One that drives by itself, with something on its forks. It looks to the
// north.
WorldModel MakeForklift(WorldRandom* random);

constexpr double kForkliftLength = 2.6, kForkliftWidth = 1.2,
                 kForkliftHeight = 2.15;  // m

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_WAREHOUSE_MODELS_HPP_
