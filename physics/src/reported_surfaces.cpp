// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "reported_surfaces.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace microsoft {
namespace projectairsim {

namespace {

using Vector = Eigen::Vector3d;

// A vehicle that does not touch a surface for so long has left it. Until then,
// it may come back before the engine notices.
constexpr double kMaxGap = 0.01;         // m, a smaller one counts as a touch
constexpr double kMaxSecondsAway = 0.2;  // s

// The engine reports a touch until it notices that it is over
constexpr double kMaxGapReported = 0.5;  // m

// Deeper inside, the vehicle did not get there by flying
constexpr double kMaxDepth = 2.0;  // m

// Reports of the same surface differ by less
constexpr double kSameDirection = 0.996;  // cosine of 5 degrees
constexpr double kSameLevel = 0.05;       // m

// If the corners are further away from the touch, some corners are missing
constexpr double kMaxMismatch = 0.03;  // m

// The engine should not report a vehicle that rests on the surface again
constexpr double kAirGap = 0.001;  // m

bool IsSame(const CollisionInfo& a, const CollisionInfo& b) {
  return a.has_collided == b.has_collided && a.time_stamp == b.time_stamp &&
         a.normal == b.normal && a.impact_point == b.impact_point &&
         a.position == b.position;
}

}  // namespace

void ReportedSurfaces::SetCorners(const std::vector<Vector3>& corners) {
  corners_.clear();
  radius_ = 0.0;
  for (const auto& corner : corners) {
    corners_.push_back(corner.cast<double>());
    radius_ = std::max(radius_, corners_.back().norm());
  }
}

void ReportedSurfaces::Update(const CollisionInfo& report, const Pose& vehicle,
                              TimeSec dt_sec) {
  if (!IsSame(report, last_report_)) {
    for (auto& surface : surfaces_) surface.is_reported = false;
    if (report.has_collided && !report.normal.isZero())
      Add(report, vehicle.orientation);
    last_report_ = report;
  }

  std::vector<Surface> kept;
  const Vector position = vehicle.position.cast<double>();
  for (auto& surface : surfaces_) {
    const double gap = FindGap(surface, position, vehicle.orientation);
    if (gap < kMaxGap)
      surface.seconds_away = 0.0;
    else
      surface.seconds_away += dt_sec;

    // How far the vehicle has moved along the surface
    const Vector way = position - surface.place;
    const double drift =
        (way - way.dot(surface.normal) * surface.normal).norm();
    const bool is_here =
        surface.is_reported
            ? gap < kMaxGapReported
            : surface.seconds_away < kMaxSecondsAway && drift < radius_;
    if (is_here && gap > -kMaxDepth) kept.push_back(surface);
  }
  surfaces_.swap(kept);
}

void ReportedSurfaces::Add(const CollisionInfo& report,
                           const Quaternion& attitude) {
  const double depth = report.penetration_depth;
  Surface added;
  added.normal = report.normal.cast<double>().normalized();
  added.level = added.normal.dot(report.impact_point.cast<double>());
  added.place = report.position.cast<double>() + depth * added.normal;
  added.is_reported = true;
  added.seconds_away = 0.0;

  // Some engines report the place on the obstacle and some the place on the
  // vehicle, which is inside. The corners of the vehicle tell which one it is.
  // But it may have moved on since then, so do not trust them further.
  const double gap = FindGap(added, added.place, attitude);
  if (gap > depth + kMaxMismatch)
    added.level += gap;  // it has more corners than we know, so hold it here
  else
    added.level += std::min(std::max(gap, 0.0), depth);
  added.level += kAirGap;

  surfaces_.erase(
      std::remove_if(surfaces_.begin(), surfaces_.end(),
                     [&](const Surface& old) {
                       return old.normal.dot(added.normal) > kSameDirection &&
                              std::abs(old.level - added.level) < kSameLevel;
                     }),
      surfaces_.end());
  surfaces_.push_back(added);
}

double ReportedSurfaces::FindGap(const Surface& surface, const Vector& position,
                                 const Quaternion& attitude) const {
  // The same direction, seen from the vehicle
  const Vector normal = attitude.cast<double>().conjugate() * surface.normal;
  double lowest = std::numeric_limits<double>::infinity();
  for (const auto& corner : corners_)
    lowest = std::min(lowest, normal.dot(corner));
  return lowest + surface.normal.dot(position) - surface.level;
}

std::vector<Contact> ReportedSurfaces::FindContacts(const Pose& vehicle,
                                                    double range) const {
  std::vector<Contact> contacts;
  if (surfaces_.empty()) return contacts;

  const Vector position = vehicle.position.cast<double>();
  const Eigen::Matrix3d rotation =
      vehicle.orientation.cast<double>().normalized().toRotationMatrix();
  for (const auto& corner : corners_) {
    Contact contact;
    contact.arm = rotation * corner;
    for (const auto& surface : surfaces_) {
      contact.normal = surface.normal;
      contact.gap = surface.normal.dot(position + contact.arm) - surface.level;
      if (contact.gap < range) contacts.push_back(contact);
    }
  }
  return contacts;
}

void ReportedSurfaces::Clear() { surfaces_.clear(); }

}  // namespace projectairsim
}  // namespace microsoft
