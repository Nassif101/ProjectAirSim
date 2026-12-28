// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_WORLD_MATERIALS_HPP_
#define CORE_SIM_SRC_WORLD_WORLD_MATERIALS_HPP_

#include <Eigen/Core>
#include <string>

namespace microsoft {
namespace projectairsim {

// How much of the light that falls on a material it throws back, from 0 to 1
struct WorldMaterial {
  // Of red, green and blue light. These are the averages of the pictures that
  // the Unity version has for them. Those that no building has are not known.
  Eigen::Vector3f color = Eigen::Vector3f::Constant(0.25f);
  // Of the light of laser scanners, which is infrared with about 900 nm. These
  // are typical values. Real things of the same kind differ a lot.
  float infrared = 0.5f;
};

// Gives the values above for a name that it does not know
const WorldMaterial& GetMaterial(const std::string& name);

bool HasMaterial(const std::string& name);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_WORLD_MATERIALS_HPP_
