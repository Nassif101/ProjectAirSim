// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_CONTACT_FINDER_HPP_
#define PHYSICS_INCLUDE_CONTACT_FINDER_HPP_

#include <vector>

#include "contact_solver.hpp"
#include "convex_shape.hpp"

namespace microsoft {
namespace projectairsim {

// Vehicles stay this far away from obstacles, like the 1 mm of air that has
// always been under a landed drone. So there is always a plane between both.
constexpr double kSkin = 1e-3;  // m

// How a solid moves during a step, in the directions of the world
struct StepMotion {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();    // of gravity, at first
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // of this center
  Eigen::Vector3d spin = Eigen::Vector3d::Zero();      // rad/s

  Eigen::Vector3d GetVelocityAt(const Eigen::Vector3d& place) const {
    return velocity + spin.cross(place - center);
  }
};

// Finds where an obstacle gets into the way of a vehicle during a step, if both
// go on like this. All these contacts lie in one plane between the two, which
// the vehicle must not cross.
//
// `range` is how much closer they can come to each other in this step.
// `direction` is a guess of the direction from the obstacle to the vehicle, and
// becomes the one in which they are apart. Returns false if they are too far
// away from each other to touch, whatever happens to the vehicle.
bool FindContacts(const ConvexShape& vehicle, const StepMotion& vehicle_motion,
                  const ConvexShape& obstacle,
                  const StepMotion& obstacle_motion, bool is_ground,
                  TimeSec dt_sec, double range, Eigen::Vector3d* direction,
                  std::vector<Contact>* contacts);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_CONTACT_FINDER_HPP_
