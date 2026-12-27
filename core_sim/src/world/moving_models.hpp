// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_MOVING_MODELS_HPP_
#define CORE_SIM_SRC_WORLD_MOVING_MODELS_HPP_

#include "core_sim/world/generated_world.hpp"
#include "world_random.hpp"

namespace microsoft {
namespace projectairsim {

// All of these look to the north

// Somebody who walks, with their own height and clothes. The origin is on the
// ground.
WorldModel MakePerson(WorldRandom* random);

// A small drone that the simulator does not calculate. The origin is in its
// middle.
WorldModel MakeOtherDrone(WorldRandom* random);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_MOVING_MODELS_HPP_
