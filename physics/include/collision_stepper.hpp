// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_COLLISION_STEPPER_HPP_
#define PHYSICS_INCLUDE_COLLISION_STEPPER_HPP_

#include <Eigen/Geometry>
#include <vector>

#include "base_physics.hpp"
#include "contact_solver.hpp"
#include "convex_shape.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/physics_common_types.hpp"
#include "obstacles.hpp"

namespace microsoft {
namespace projectairsim {

// Moves one vehicle past the obstacles. A step is only accepted when a plane
// has stayed between the vehicle and everything that is near, so it cannot get
// into or through anything, however thin it is and however fast it comes.
class CollisionStepper {
 public:
  // What pushed the vehicle in a step
  struct Touch {
    int obstacle;            // its number
    Eigen::Vector3d place;   // where it pushed the hardest
    Eigen::Vector3d normal;  // out of the obstacle
    double impulse;          // N s
  };

  // The shape of the vehicle, seen from its centre of gravity
  void SetShape(const ConvexShape& shape);
  bool HasShape() const { return !shape_.points.empty(); }

  // `next` is where the vehicle gets from `cur` without obstacles. Returns
  // false and leaves it as it is if nothing is in the way.
  bool Step(const Obstacles& obstacles, const BasePhysicsBody& body,
            const Kinematics& cur, TimeSec dt_sec, Kinematics* next);

  // To be called when somebody has put the vehicle somewhere else
  void Forget() { touches_.clear(); }

  // One for each obstacle that was in the way in the last step
  const std::vector<Touch>& GetTouches() const { return touches_; }

 private:
  struct Neighbor {
    ObstaclePiece piece;
    Eigen::AlignedBox3d box;    // around it
    Eigen::Vector3d direction;  // in which the vehicle was apart from it
  };

  bool Advance(const Obstacles& obstacles, const BasePhysicsBody& body,
               const Kinematics& cur, TimeSec dt_sec, int halvings,
               Kinematics* next);

  // Looks what is around the vehicle when it has left the old region
  void UpdateNeighbors(const Obstacles& obstacles,
                       const Eigen::Vector3d& position, double range);

  // Finds all contacts of the free step, and which neighbors are close
  std::vector<Contact> FindAllContacts(const Obstacles& obstacles,
                                       const BasePhysicsBody& body,
                                       const Kinematics& cur,
                                       const Kinematics& next, TimeSec dt_sec);

  // Forbids every corner to cross the planes that are between the vehicle and
  // its neighbors now. This is more than needed but simple.
  std::vector<Contact> FindSimpleContacts(const Kinematics& cur, double range);

  // Can the vehicle go from one place to the other? If not, this adds the
  // contacts that were missing.
  bool IsWayFree(const Kinematics& cur, const Kinematics& next, TimeSec dt_sec,
                 std::vector<Contact>* missing);

  void AddTouches(const Kinematics& cur, const std::vector<Contact>& contacts);

  ConvexShape shape_;
  double reach_ = 0.0;  // the farthest of its corners

  // What was near the last time, in this region
  std::vector<Neighbor> neighbors_;
  Eigen::AlignedBox3d region_;
  int version_ = 0;

  // Of the current step
  ConvexShape shape_at_start_;
  ConvexShape shape_at_end_;
  std::vector<Neighbor*> close_;  // that the vehicle could reach
  std::vector<int> owners_;       // to which of these a contact belongs
  std::vector<Touch> touches_;
  int solutions_left_ = 0;
  bool was_touching_ = false;  // in the step before
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_COLLISION_STEPPER_HPP_
