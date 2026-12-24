// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_REPORTED_SURFACES_HPP_
#define PHYSICS_INCLUDE_REPORTED_SURFACES_HPP_

#include <vector>

#include "contact_solver.hpp"
#include "core_sim/physics_common_types.hpp"

namespace microsoft {
namespace projectairsim {

// The obstacles that a game engine has reported. It tells one place where the
// vehicle touches an obstacle and the direction out of it, so this counts the
// obstacle as flat and finds all corners of the vehicle that touch it. The
// engine may report a touch only once, and it notices late that the vehicle
// has left. So this decides how long a surface stays.
class ReportedSurfaces {
 public:
  // The corners of the vehicle, seen from its centre of gravity
  void SetCorners(const std::vector<Vector3>& corners);

  // Takes the newest report. Call it in every step.
  void Update(const CollisionInfo& report, const Pose& vehicle, TimeSec dt_sec);

  // The corners that are closer to a surface than `range`
  std::vector<Contact> FindContacts(const Pose& vehicle, double range) const;

  void Clear();

 private:
  struct Surface {
    Eigen::Vector3d normal;
    double level;           // how far it is in this direction
    Eigen::Vector3d place;  // of the vehicle when it touched it
    bool is_reported;       // by the newest report
    double seconds_away;    // since the vehicle last touched it
  };

  void Add(const CollisionInfo& report, const Quaternion& attitude);

  // Of the corner that is nearest to the surface or deepest inside
  double FindGap(const Surface& surface, const Eigen::Vector3d& position,
                 const Quaternion& attitude) const;

  std::vector<Eigen::Vector3d> corners_;
  double radius_ = 0.0;  // of the vehicle
  std::vector<Surface> surfaces_;
  CollisionInfo last_report_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_REPORTED_SURFACES_HPP_
