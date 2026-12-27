// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_VEHICLE_MODELS_HPP_
#define CORE_SIM_SRC_WORLD_VEHICLE_MODELS_HPP_

#include <Eigen/Core>

#include "core_sim/world/generated_world.hpp"
#include "model_builder.hpp"
#include "world_random.hpp"

namespace microsoft {
namespace projectairsim {

// They stand on the ground at the origin, which is in the middle between their
// wheels, and drive to the north.

// m. No car or van is larger, and all have their wheels about there.
constexpr double kCarLength = 5.2, kCarWidth = 1.98, kCarHeight = 2.3;
constexpr double kCarWheelbase = 2.7, kCarTrack = 1.66;

constexpr double kTractorLength = 4.3, kTractorWidth = 2.2;  // m

// A wheel with this center that rolls while its model moves to the north. Dark
// spots on its hub show how far it has turned.
void AddWheel(const Eigen::Vector3d& center, double radius, double width,
              ModelBuilder* builder);

WorldModel MakeCar(WorldRandom* random);
WorldModel MakeVan(WorldRandom* random);
WorldModel MakeTractor(WorldRandom* random);

// The same vehicle for a thing that never moves. Its wheels cannot turn.
WorldModel Park(WorldModel vehicle);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_VEHICLE_MODELS_HPP_
