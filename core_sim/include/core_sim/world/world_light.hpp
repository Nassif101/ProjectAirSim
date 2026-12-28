// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_WORLD_WORLD_LIGHT_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_WORLD_WORLD_LIGHT_HPP_

#include <Eigen/Core>
#include <memory>
#include <vector>

#include "core_sim/world/generated_world.hpp"

namespace microsoft {
namespace projectairsim {

// The light that surfaces inside a building throw on each other. Without it,
// ceilings above lamps and rooms beside a bright one would be black. Programs
// that show a world draw what comes straight from its lamps themselves, with
// shadows. The rest changes only slowly from place to place, so it is worked
// out once. All light is in lux, for red, green and blue.
class WorldLight {
 public:
  // Follows the light of all lamps from surface to surface. On a fast computer
  // that takes up to 2 s in most buildings, and 15 s in the largest halls.
  explicit WorldLight(const GeneratedWorld& world);
  ~WorldLight();

  // What gets to each point of a thing, for all meshes of this look one after
  // the other
  std::vector<Eigen::Vector3f> GetLight(int thing, int look = 0) const;

  // What gets to something small at any place. Each of its sides gets the first
  // column, and the other three times the direction that it faces.
  using LightFromAround = Eigen::Matrix<float, 3, 4>;
  LightFromAround GetLightAt(const Eigen::Vector3d& place) const;

  // How much light there is where it is brightly lit, on the floor or not far
  // above it, with that of the lamps. A camera is set well if it shows white
  // things as white there.
  float GetBrightness() const;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_WORLD_WORLD_LIGHT_HPP_
