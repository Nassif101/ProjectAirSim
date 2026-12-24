// Copyright (C) 2026 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_ROBOT_CONTACTS_HPP_
#define PHYSICS_INCLUDE_ROBOT_CONTACTS_HPP_

#include <Eigen/Geometry>
#include <map>
#include <vector>

#include "base_physics.hpp"
#include "collision_stepper.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/physics_common_types.hpp"
#include "obstacles.hpp"

namespace microsoft {
namespace projectairsim {

// The corners of the box that stands for the body of a robot in its
// configuration, seen from its centre of gravity
std::vector<Eigen::Vector3d> GetBodyCorners(const Robot& robot);

// Places around the discs of its propellers, seen from there too
std::vector<Eigen::Vector3d> GetPropellerCorners(const Robot& robot);

// How much a robot rubs on obstacles. Nobody wants it to glide as on ice only
// because its configuration does not tell.
float GetContactFriction(const Robot& robot);

// For robots that look themselves for what is in their way: keeps them out of
// it and tells what they touch
class RobotContacts {
 public:
  // The robot has the shape of the solid around the corners, which are seen
  // from its centre of gravity. Returns false and changes nothing if one of
  // them is not a place.
  bool SetObstacles(const Obstacles* obstacles,
                    const std::vector<Eigen::Vector3d>& corners);
  bool KnowsObstacles() const { return obstacles_ != nullptr; }
  const Obstacles& GetObstacles() const { return *obstacles_; }

  // `next` is where the robot gets from `cur` without obstacles. Returns false
  // and leaves it as it is if nothing is in the way.
  bool Step(const BasePhysicsBody& body, const Kinematics& cur, TimeSec dt_sec,
            Kinematics* next);

  // Where the robot is after a step. Before the next one this tells if somebody
  // has put it somewhere else since then.
  void SetLastPose(const Pose& pose);
  bool IsMovedByOthers(const Pose& pose);

  // Tells the robot when it begins to touch an obstacle and when nothing
  // touches it any more
  void Report(const Vector3& position, Robot* robot);

 private:
  const Obstacles* obstacles_ = nullptr;
  CollisionStepper stepper_;
  std::map<int, TimeNano> touched_;  // which obstacles, and when the last time
  Pose last_pose_;
  bool has_last_pose_ = false;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_ROBOT_CONTACTS_HPP_
