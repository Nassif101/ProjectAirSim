// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_NATURE_MODELS_HPP_
#define CORE_SIM_SRC_WORLD_NATURE_MODELS_HPP_

#include <string>

#include "core_sim/world/generated_world.hpp"
#include "world_random.hpp"

namespace microsoft {
namespace projectairsim {

// Trees, bushes and what lies on the ground. Each call makes another one. They
// stand on the ground at the origin and reach a little into it.

// A tree with needles, 10 to 17 m high. Below its lowest branches is a bare
// trunk of a third to half of that.
WorldModel MakeConifer(const std::string& name, WorldRandom* random);

// A tree with leaves, 8 to 14 m high
WorldModel MakeBroadleaf(const std::string& name, WorldRandom* random);

// 0.5 to 1.3 m high
WorldModel MakeBush(const std::string& name, WorldRandom* random);

// 0.5 to 1 m wide
WorldModel MakeRock(const std::string& name, WorldRandom* random);

// A trunk of 3 to 6 m that lies there from south to north
WorldModel MakeLog(const std::string& name, WorldRandom* random);

WorldModel MakeStump(const std::string& name, WorldRandom* random);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_NATURE_MODELS_HPP_
