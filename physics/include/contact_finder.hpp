// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_CONTACT_FINDER_HPP_
#define PHYSICS_INCLUDE_CONTACT_FINDER_HPP_

#include <Eigen/Geometry>
#include <vector>

#include "contact_solver.hpp"
#include "convex_shape.hpp"
#include "core_sim/clock.hpp"

namespace microsoft {
namespace projectairsim {

// Vehicles stay this far away from obstacles, like the 1 mm of air that has
// always been under a landed drone. So there is always a plane between both.
constexpr double kSkin = 1e-3;  // m

// Around edges and corners it is thinner. So whoever glides over a floor does
// not touch the edges of the tiles or triangles that it consists of.
constexpr double kEdgeSkin = 5e-4;  // m

// Finds where a vehicle touches obstacles during a step. All its points go
// straight from their places at the start to those at the end.
class ContactFinder {
 public:
  // Where a vehicle touches an obstacle first
  struct Hit {
    double part = 0.0;        // of the step, after which both are like this
    Eigen::Vector3d normal;   // from the obstacle to the vehicle
    Eigen::Vector3d nearest;  // point of the vehicle
    // The side of the obstacle, or nullptr if it is an edge or a corner
    const ConvexShape::Face* side = nullptr;
    double skin = 0.0;        // that the obstacle has there
    double time = 0.0;        // when the vehicle came into it, for the order
    bool is_resting = false;  // it was there before and hardly gets closer
  };

  // `motion` takes the vehicle from the start to the end. `center` is its
  // centre of gravity at the start. Whatever happens to it, no point of it can
  // move farther than `range` in this step. `was_still` tells that it had no
  // speed at the start.
  ContactFinder(const ConvexShape& vehicle, const Eigen::Affine3d& motion,
                const Eigen::Vector3d& center, double range, TimeSec dt_sec,
                bool was_still = false);

  // Does the vehicle get into the skin of the obstacle? A vehicle that already
  // `is_held` by contacts there may stay in it, but not go through it.
  bool FindHit(const ConvexShape& obstacle, const Separation& at_start,
               bool is_held, Hit* hit) const;

  // Adds the contacts that stop the vehicle there. They all lie in one plane
  // between both.
  void AddContacts(const ConvexShape& obstacle, const Hit& hit,
                   std::vector<Contact>* contacts) const;

  // Adds the contacts that move a vehicle out of an obstacle. The ground lifts
  // everybody, and other obstacles push the shortest way out. But whoever was
  // put deep into one of them may leave it in any direction.
  void AddContactsInside(const ConvexShape& obstacle, bool is_ground,
                         std::vector<Contact>* contacts) const;

 private:
  // The vehicle after a part of the step
  struct Moment {
    double part;
    ConvexShape vehicle;
    Eigen::Affine3d back;  // to the start
  };
  Moment GetMoment(double part) const;

  // How far a point gets from there until the end of the step
  Eigen::Vector3d GetWay(const Moment& moment,
                         const Eigen::Vector3d& place) const;

  // Adds the contacts at a side of the obstacle or at one of the vehicle
  void AddContactsAtSide(const ConvexShape& obstacle,
                         const ConvexShape::Face& side, double skin,
                         const Moment& moment,
                         std::vector<Contact>* contacts) const;
  void AddContactsAtOwnSide(const ConvexShape& obstacle,
                            const ConvexShape::Face& side, double skin,
                            const Moment& moment,
                            std::vector<Contact>* contacts) const;

  // Adds one below a corner of the vehicle that must stay over the skin of a
  // surface at this level. All this is seen from the start of the step.
  void AddContact(const Eigen::Vector3d& normal, double level, double skin,
                  const Eigen::Vector3d& corner,
                  std::vector<Contact>* contacts) const;

  // The smallest way in a direction that a position has digits for. Far from
  // the origin that is not little.
  double GetGrain(const Eigen::Vector3d& direction) const {
    return direction.cwiseAbs().dot(grain_);
  }

  const ConvexShape& start_;
  const Eigen::Affine3d motion_;
  const Eigen::Vector3d center_;
  const double range_;
  const double max_sag_;  // so far gravity bends the skin in a step
  const bool was_still_;
  Eigen::Vector3d grain_;
  Moment end_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_CONTACT_FINDER_HPP_
