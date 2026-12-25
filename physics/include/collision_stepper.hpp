// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_COLLISION_STEPPER_HPP_
#define PHYSICS_INCLUDE_COLLISION_STEPPER_HPP_

#include <Eigen/Geometry>
#include <optional>
#include <vector>

#include "base_physics.hpp"
#include "contact_finder.hpp"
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
//
// It looks what the vehicle would touch first and stops it there. That changes
// its way, so then it looks again. So nothing can hold the vehicle that it does
// not get to, like the edge of a tile that is as high as the one before it.
class CollisionStepper {
 public:
  // What pushed the vehicle in a step
  struct Touch {
    int obstacle;            // its number
    Eigen::Vector3d place;   // on its surface, where it pushed the hardest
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
  void Forget() {
    touches_.clear();
    stand_.reset();
  }

  // One for each obstacle that was in the way in the last step, and for each
  // one in which the vehicle was
  const std::vector<Touch>& GetTouches() const { return touches_; }

  // All obstacles that it had contacts with in the last step, also those that
  // did not push. One can be there several times.
  const std::vector<int>& GetContactOwners() const { return owners_; }

 private:
  struct Neighbor {
    ObstaclePiece piece;
    Separation separation;  // from the vehicle at the start of the step
    bool is_apart = false;
    bool has_contacts = false;
    // How the vehicle gets out if it is not apart. If this is zero it may leave
    // in any direction.
    Eigen::Vector3d way_out = Eigen::Vector3d::Zero();
  };

  // Where the vehicle stood still in the last step, and what held it there
  struct Stand {
    Pose pose;
    std::vector<Contact> contacts;
    std::vector<int> owners;    // to which obstacles these and others belong
    std::vector<Touch> inside;  // for the obstacles in which it stands
  };

  // Is it still held there? Then it gets nowhere, so there is no need to look
  // at what is around it.
  bool KeepsStanding(const Obstacles& obstacles, const BasePhysicsBody& body,
                     const Kinematics& cur, TimeSec dt_sec, Kinematics* next);

  // Remembers where it stands if it does
  void RememberStand(const Kinematics& cur, const Kinematics& next,
                     const std::vector<Contact>& contacts);

  bool Advance(const Obstacles& obstacles, const BasePhysicsBody& body,
               const Kinematics& cur, TimeSec dt_sec, int halvings,
               Kinematics* next);

  // The last way out if even the smallest parts of a step do not work
  bool AdvanceCarefully(const BasePhysicsBody& body, const Kinematics& cur,
                        TimeSec dt_sec, Kinematics* next);

  // Looks what is around the vehicle if it has left the old region or something
  // has changed. Returns true if there is anything new that it could reach at
  // the place where it was.
  bool UpdateNeighbors(const Obstacles& obstacles,
                       const Eigen::Vector3d& position, double range);

  // Finds the neighbors that the vehicle could reach in this step
  void FindClose(const Obstacles& obstacles, const BasePhysicsBody& body,
                 const Kinematics& cur, const Kinematics& next, TimeSec dt_sec);

  ContactFinder MakeFinder(const Kinematics& cur, const Kinematics& next,
                           TimeSec dt_sec) const;

  // Adds the contacts of what the vehicle touches first if it moves like this.
  // Returns false if nothing is in its way.
  bool AddContacts(const Kinematics& cur, const Kinematics& next,
                   TimeSec dt_sec, std::vector<Contact>* contacts);

  // Finds how the vehicle gets out of everything that it is in
  void FindWaysOut();

  // Adds the contacts that move it there
  void AddWaysOut(const Eigen::Vector3d& position, const ContactFinder& finder,
                  std::vector<Contact>* contacts);

  // Is there nothing else in the way if the vehicle is moved down?
  bool IsFreeBelow(double depth) const;

  // From now on contacts only stop the vehicle and do not push it out any more.
  // Returns false if none did.
  bool StopsToPush(std::vector<Contact>* contacts);

  // Adds those that were found for a neighbor
  void Take(const std::vector<Contact>& found, Neighbor* neighbor,
            std::vector<Contact>* contacts);

  // Can a neighbor hold the vehicle in this direction? Not everything can that
  // is beside something out of which the vehicle just gets.
  bool IsInTheWay(const Neighbor& neighbor,
                  const Eigen::Vector3d& normal) const;

  // Does it stay outside of everything that it was outside of?
  bool IsWayFree(const Kinematics& cur, const Kinematics& next,
                 TimeSec dt_sec) const;

  // Forbids every corner to cross the planes that are between the vehicle and
  // its neighbors now, or those to which it has to get if it is in something.
  // This is more than needed but simple.
  std::vector<Contact> FindSimpleContacts(const Kinematics& cur, double range);

  void AddTouches(const Kinematics& cur, const Kinematics& next,
                  const std::vector<Contact>& contacts);

  ConvexShape shape_;
  double reach_ = 0.0;  // the farthest of its corners

  // What was near the last time, in this region
  std::vector<Neighbor> neighbors_;
  Eigen::AlignedBox3d region_;
  int version_ = 0;

  // Of the current step
  ConvexShape shape_at_start_;
  Eigen::AlignedBox3d around_;    // the vehicle, and where it can get
  double range_ = 0.0;            // that a point of the vehicle can move
  std::vector<Neighbor*> close_;  // that the vehicle could reach
  std::vector<WayOut> ways_out_;  // of what it is in, the deepest first
  std::vector<int> owners_;       // to which obstacle a contact belongs
  std::vector<Touch> touches_;
  std::optional<Stand> stand_;
  int solutions_left_ = 0;
  int steps_out_ = 0;  // while it may still be lifted, as it was in something
  bool was_touching_ = false;  // in the step before
  bool may_push_ = false;      // the vehicle out of what it is too close to
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_COLLISION_STEPPER_HPP_
