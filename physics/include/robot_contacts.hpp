// Copyright (C) 2026 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_ROBOT_CONTACTS_HPP_
#define PHYSICS_INCLUDE_ROBOT_CONTACTS_HPP_

#include <Eigen/Geometry>
#include <map>
#include <optional>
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

// The corners of the whole robot. `points` tell the shape of its body. If there
// are none, it is the box.
std::vector<Eigen::Vector3d> GetRobotCorners(
    const Robot& robot, const std::vector<Eigen::Vector3d>& points);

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

  const ConvexShape& GetShape() const { return stepper_.GetShape(); }

  // Tells the others where the robot gets to in this step if nothing is in its
  // way. Then they can push it before it goes there.
  void Plan(const Kinematics& next) { plan_ = next; }
  const std::optional<Kinematics>& GetPlan() const { return plan_; }

  // Another robot pushes this one there in this step
  void AddTouch(const CollisionStepper::Touch& touch);

  // How the robot goes on after all of these pushes, as seen in the world. If
  // it is squeezed, there is no room for it and the others, so nothing else can
  // move it.
  struct Motion {
    Eigen::Vector3d speed, spin;
    bool is_squeezed;
  };
  void SetEnd(const Motion& end) { end_ = end; }

  // Has something that moves pushed the robot since its last step or in it?
  bool IsPushed() const;

  // `next` is where the robot gets from `cur` without obstacles. Returns false
  // and leaves it as it is if nothing is in the way or pushes it.
  bool Step(const BasePhysicsBody& body, const Kinematics& cur, TimeSec dt_sec,
            Kinematics* next);

  // Where something that nobody can push held it at the end of the last step
  const std::vector<Contact>& GetSupports() const {
    return stepper_.GetSupports();
  }

  // Did it touch an obstacle in the last step?
  bool IsTouching() const { return !stepper_.GetTouches().empty(); }

  // To be called when somebody else has moved the robot
  void Forget() {
    stepper_.Forget();
    plan_.reset();
    end_.reset();
    others_.clear();
    was_moved_ = true;
  }

  // Tells the robot when it begins to touch an obstacle and when nothing
  // touches it any more
  void Report(const Vector3& position, Robot* robot);

 private:
  bool IsPushedByMovers() const;  // other than robots

  const Obstacles* obstacles_ = nullptr;
  CollisionStepper stepper_;
  std::optional<Kinematics> plan_;
  std::optional<Motion> end_;
  std::vector<CollisionStepper::Touch> others_;  // robots that push it
  std::map<int, TimeNano> touched_;  // which obstacles, and when the last time
  bool was_moved_ = false;           // by somebody else since the last report
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_ROBOT_CONTACTS_HPP_
