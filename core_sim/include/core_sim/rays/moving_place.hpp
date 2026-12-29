// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_RAYS_MOVING_PLACE_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_RAYS_MOVING_PLACE_HPP_

#include <Eigen/Geometry>

#include "core_sim/physics_common_types.hpp"

namespace microsoft {
namespace projectairsim {

// The place of something that moves, during the last step
struct MovingPlace {
  MovingPlace() {}
  MovingPlace(const Pose& start, const Pose& end);

  // Where it was while so much of the step was still to come: 1 at the start of
  // the step and 0 at its end
  Eigen::Isometry3d Get(double still_to_come) const;
  // How far something on it moves during the whole step. `place` is where that
  // is on the thing.
  Eigen::Vector3d GetMovement(const Eigen::Vector3d& place) const;

  Eigen::Vector3d start = Eigen::Vector3d::Zero();
  Eigen::Vector3d end = Eigen::Vector3d::Zero();
  Eigen::Quaterniond start_turn = Eigen::Quaterniond::Identity();
  Eigen::Quaterniond end_turn = Eigen::Quaterniond::Identity();
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_RAYS_MOVING_PLACE_HPP_
