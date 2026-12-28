// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_LEAF_PICTURES_HPP_
#define CORE_SIM_SRC_WORLD_LEAF_PICTURES_HPP_

#include <Eigen/Core>
#include <cstdint>
#include <string>

namespace microsoft {
namespace projectairsim {

// A bunch of leaves or needles is a flat picture with holes. These are the
// shapes of the pictures that the Unity version has: 128 x 128 points, the
// lowest row first, two numbers for each row. The leftmost point is the lowest
// bit of the first number. A bit is 1 where there is a leaf.
//
// Returns nullptr for all materials without holes.
const uint64_t* GetLeafPicture(const std::string& material);

// Whether there is a leaf at this place, from 0 to 1 to the right and up
bool IsCovered(const uint64_t* picture, const Eigen::Vector2f& place);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_LEAF_PICTURES_HPP_
