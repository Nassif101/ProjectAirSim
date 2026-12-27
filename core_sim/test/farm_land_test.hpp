// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Helpers for the tests of worlds with fields, farms and a road

#ifndef CORE_SIM_TEST_FARM_LAND_TEST_HPP_
#define CORE_SIM_TEST_FARM_LAND_TEST_HPP_

#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <vector>

#include "core_sim/world/world_generator.hpp"

namespace farm_land_test {

using Eigen::Vector2d;
using Eigen::Vector3d;
using microsoft::projectairsim::GeneratedWorld;
using microsoft::projectairsim::WorldThing;

inline double GetDistanceToSegment(const Vector2d& place, const Vector2d& from,
                                   const Vector2d& to) {
  const Vector2d way = to - from;
  const double part =
      std::clamp((place - from).dot(way) / way.squaredNorm(), 0.0, 1.0);
  return (from + part * way - place).norm();
}

inline std::string GetKind(const std::string& name) {
  return name.substr(0, name.find('_'));
}

inline bool IsBuilding(const std::string& name) {
  static const std::set<std::string> kKinds = {"House", "Barn", "Garage",
                                               "Silo"};
  return kKinds.count(GetKind(name)) > 0;
}

// How much of the ground is made of this, up to 1
inline double GetShare(const GeneratedWorld& world, const std::string& material,
                       double north, double east) {
  const auto& ground = world.ground;
  const auto& names = ground.materials;
  const size_t number =
      std::find(names.begin(), names.end(), material) - names.begin();
  const double x = (north - ground.place.x()) / ground.step;
  const double y = (east - ground.place.y()) / ground.step;
  const int row = static_cast<int>(x), column = static_cast<int>(y);
  const auto get = [&](int i, int j) {
    return ground.shares.at((i * ground.count + j) * names.size() + number) /
           255.0;
  };
  const double to_row = x - row, to_column = y - column;
  return (1.0 - to_row) * ((1.0 - to_column) * get(row, column) +
                           to_column * get(row, column + 1)) +
         to_row * ((1.0 - to_column) * get(row + 1, column) +
                   to_column * get(row + 1, column + 1));
}

// All corners of what stops a vehicle
inline std::vector<Vector3d> GetPoints(const GeneratedWorld& world,
                                       const WorldThing& thing) {
  std::vector<Vector3d> points;
  for (const auto& solid : world.models[thing.model].solids)
    for (const Vector3d& point : solid.points)
      points.push_back(thing.place + thing.turn * (thing.size * point));
  return points;
}

inline double GetHeightOver(const GeneratedWorld& world,
                            const Vector3d& point) {
  return world.ground.GetDepth(point.x(), point.y()) - point.z();
}

}  // namespace farm_land_test

#endif  // CORE_SIM_TEST_FARM_LAND_TEST_HPP_
