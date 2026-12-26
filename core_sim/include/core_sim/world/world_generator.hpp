// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_WORLD_WORLD_GENERATOR_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_WORLD_WORLD_GENERATOR_HPP_

#include <Eigen/Core>
#include <string>
#include <vector>

#include "core_sim/world/generated_world.hpp"
#include "json.hpp"

namespace microsoft {
namespace projectairsim {

// Makes the world that a scene file asks for with "world", for example
//   "world": {"type": "forest", "seed": 7, "difficulty": 0.5}
// The same settings always give the same world. A difficulty of 0 is easy and 1
// is hard. It sets everything that the file does not set, like "tree-spacing".
//
// Nothing gets in the way of the robots, which start at `robot_places`. The
// result tells how hard the world is for a drone that is `drone_size` m wide.
// Throws an error if there is something wrong with the settings.
GeneratedWorld MakeWorld(const nlohmann::json& settings,
                         const std::vector<Eigen::Vector3d>& robot_places,
                         double drone_size);

std::vector<std::string> GetWorldTypes();

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_WORLD_WORLD_GENERATOR_HPP_
