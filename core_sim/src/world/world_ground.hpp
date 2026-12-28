// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_WORLD_GROUND_HPP_
#define CORE_SIM_SRC_WORLD_WORLD_GROUND_HPP_

#include <functional>
#include <string>
#include <vector>

#include "core_sim/world/generated_world.hpp"

namespace microsoft {
namespace projectairsim {

// The ground below this area and at least `margin` m around it is a square.
// This is where it has its corners if it has so many heights in each direction.
Eigen::AlignedBox2d GetGroundBox(const Eigen::AlignedBox2d& area, double margin,
                                 int count);

// Makes the ground below this area and at least `margin` m around it.
// `get_height` tells how high it is at a place to the north and east, and
// `get_shares` how much there is of each material, all in the same order. What
// they add up to does not matter. Both are called on all cores at the same
// time. The count has to be 1 more than a power of 2.
WorldGround MakeGround(
    const Eigen::AlignedBox2d& area, double margin, int count,
    const std::function<double(double north, double east)>& get_height,
    const std::vector<std::string>& materials,
    const std::function<std::vector<double>(double north, double east)>&
        get_shares);

// A flat one that has the same material everywhere
WorldGround MakeFlatGround(const Eigen::AlignedBox2d& area, double margin,
                           double depth, const std::string& material);

// A box around the origin and all robots that start not farther away than this
Eigen::AlignedBox2d GetStartBox(const std::vector<Eigen::Vector3d>& robots,
                                double farthest);

// The ground is flat for all robots that start so close to the origin, in m
constexpr double kFlatForRobots = 25.0;

// Rises from 0 to 1 between two values, without edges
double RiseBetween(double low, double high, double value);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_WORLD_GROUND_HPP_
