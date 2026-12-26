// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_CONTACT_SOLVER_HPP_
#define PHYSICS_INCLUDE_CONTACT_SOLVER_HPP_

#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/physics_common_types.hpp"

namespace microsoft {
namespace projectairsim {

constexpr double kBounceSpeed = 0.3;  // m/s, slower hits do not bounce

// A place where a body touches an obstacle or soon will
struct Contact {
  // On the body at the start of the step, seen from its centre of gravity in
  // the directions of the world
  Eigen::Vector3d arm = Eigen::Vector3d::Zero();
  Eigen::Vector3d normal = Eigen::Vector3d::Zero();  // out of the obstacle
  double gap = 0.0;  // to the obstacle, negative when the body is inside
  double level = 0.0;  // how far out the surface of the obstacle lies here
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // of the obstacle here
  // Result: how hard the obstacle pushes the body during this step, in N s
  Eigen::Vector3d impulse = Eigen::Vector3d::Zero();
};

constexpr double kTouching = 1e-4;  // m, a smaller gap counts as none
constexpr double kAllowedDepth = 3e-4;  // m, a body may stay this deep inside
constexpr double kRecovery = 0.2;       // of the depth beyond that, per step
constexpr double kMaxRecoverySpeed = 1.0;  // m/s, but not faster than this

// How a body bounces off obstacles and rubs along them
struct ContactSurface {
  float restitution = 0.0f;  // 1 to come back as fast as it hit, 0 to stop
  float friction = 0.0f;     // the most that it rubs, as a part of the pressure
};

// How the spin of a body changes during this time without a torque, because it
// turns its own axes. All of it is seen along these axes at the start.
Eigen::Vector3d GetOwnTurn(const Eigen::Matrix3d& inertia,
                           const Eigen::Matrix3d& inertia_inv,
                           const Eigen::Vector3d& spin, double dt_sec);

// Keeps a rigid body out of the obstacles that it touches. `next` is the step
// that the body takes from `cur` without them. Returns false and leaves `next`
// as it is if none of them is in the way. Otherwise contact_accels tells how
// they change the speeds, and the accelerations are those of the free flight
// or zero when the body stands still.
bool SolveContacts(const Kinematics& cur, float mass_inv,
                   const Matrix3x3& inertia_inv, const ContactSurface& surface,
                   TimeSec dt_sec, std::vector<Contact>* contacts,
                   Kinematics* next);

// Sets the accelerations of a step in which obstacles have changed how the body
// moves and turns, and what sensors feel of that. `free` is the same step
// without them.
void SetAccelsAfterContact(const Kinematics& cur, const Kinematics& free,
                           const Matrix3x3& inertia_inv, bool stands_still,
                           TimeSec dt_sec, Kinematics* next);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_CONTACT_SOLVER_HPP_
