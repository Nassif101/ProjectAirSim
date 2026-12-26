// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_CONTACT_FINDER_HPP_
#define PHYSICS_INCLUDE_CONTACT_FINDER_HPP_

#include <Eigen/Geometry>
#include <optional>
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

// Nobody gets this far into an obstacle by itself. Whoever is there was put
// there.
constexpr double kDeep = 0.05;  // m

const Eigen::Vector3d kUp(0.0, 0.0, -1.0);
constexpr double kFlatEnough = 0.7;  // to stand on it, cosine of the slope

// How a vehicle gets out of an obstacle that it is in
struct WayOut {
  Eigen::Vector3d direction;
  double level;  // how far the obstacle reaches in this direction
  double depth;  // how far it is to there
};

// The ground lifts everybody, and other obstacles push the shortest way out.
// But whoever was put deep into one of them may leave it in any direction, and
// so may whoever could only get out downwards where the way down is not free.
// There is no result for them.
std::optional<WayOut> FindWayOut(const ConvexShape& vehicle,
                                 const ConvexShape& obstacle, bool is_ground,
                                 bool is_way_down_free);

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
  // centre of gravity, and `speed` and `spin` are how it moves there at the
  // start, all seen from the world. Whatever happens to it, no point of it can
  // move farther than `range` in this step. Whoever `gets_out` of something
  // may be lifted to the usual height over a side even if it stands.
  ContactFinder(const ConvexShape& vehicle, const Eigen::Affine3d& motion,
                const Eigen::Vector3d& center, const Eigen::Vector3d& speed,
                const Eigen::Vector3d& spin, double range, TimeSec dt_sec,
                bool gets_out);

  // Does the vehicle get into the skin of the obstacle? A vehicle that already
  // `is_held` by contacts there may stay in it, but not go through it.
  bool FindHit(const ConvexShape& obstacle, const Separation& at_start,
               bool is_held, Hit* hit) const;

  // Adds the contacts that stop the vehicle there. They all lie in one plane
  // between both.
  void AddContacts(const ConvexShape& obstacle, const Hit& hit,
                   std::vector<Contact>* contacts) const;

  // Adds the contacts that move the vehicle in this direction until it is out
  // of an obstacle that it is in. There are none if neither of the two has a
  // side there.
  void AddContactsOnWayOut(const ConvexShape& obstacle,
                           const Eigen::Vector3d& direction,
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

  // How far this place of the vehicle slides along a surface in this step.
  // That is nothing if the vehicle stands there or rolls over it.
  double GetSlip(const Eigen::Vector3d& place,
                 const Eigen::Vector3d& normal) const;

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
  const Eigen::Vector3d speed_, spin_;  // at the start
  const double range_;
  const TimeSec dt_sec_;
  const bool gets_out_;
  const double max_sag_;  // so far gravity bends the skin in a step
  Eigen::Vector3d grain_;
  Moment end_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_CONTACT_FINDER_HPP_
