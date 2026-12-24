// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "contact_finder.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector3d;

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kDeep = 0.05;     // m, only who was put there is so far inside
constexpr double kGravity = 9.81;  // m/s^2
const Vector3d kUp(0.0, 0.0, -1.0);

// A plane that could keep both solids apart
struct Plane {
  Vector3d normal;                          // from the obstacle to the vehicle
  const ConvexShape::Face* face = nullptr;  // of the obstacle or the vehicle
  bool is_of_vehicle = false;
};

struct Place {
  Vector3d position;
  double height;  // above a plane
};

// The part of a polygon that lies over a side, up to `margin` beyond its edges.
// A polygon of two corners is a line.
void ClipToFace(const ConvexShape& shape, const ConvexShape::Face& face,
                double margin, std::vector<Vector3d>* polygon) {
  std::vector<Vector3d> rest;
  for (int i = 0; i < face.count && !polygon->empty(); ++i) {
    const Vector3d& from = shape.points[shape.corners[face.first + i]];
    const Vector3d& to =
        shape.points[shape.corners[face.first + (i + 1) % face.count]];
    const Vector3d outwards = (to - from).cross(face.normal).normalized();
    const double edge = outwards.dot(from) + margin;
    rest.clear();
    const size_t count = polygon->size();
    for (size_t k = 0; k < count; ++k) {
      const Vector3d &a = (*polygon)[k], &b = (*polygon)[(k + 1) % count];
      const double beyond_a = outwards.dot(a) - edge;
      const double beyond_b = outwards.dot(b) - edge;
      if (beyond_a <= 0.0) rest.push_back(a);
      const bool is_way_back = count == 2 && k == 1;
      if (!is_way_back && ((beyond_a < 0.0 && beyond_b > 0.0) ||
                           (beyond_a > 0.0 && beyond_b < 0.0))) {
        rest.push_back(a + (b - a) * (beyond_a / (beyond_a - beyond_b)));
      }
    }
    polygon->swap(rest);
  }
}

bool IsOverFace(const ConvexShape& shape, const ConvexShape::Face& face,
                double margin, const Vector3d& point) {
  for (int i = 0; i < face.count; ++i) {
    const Vector3d& from = shape.points[shape.corners[face.first + i]];
    const Vector3d& to =
        shape.points[shape.corners[face.first + (i + 1) % face.count]];
    if ((to - from).cross(face.normal).normalized().dot(point - from) > margin)
      return false;
  }
  return true;
}

// Where `other` can come down on a side of `shape` in this step: its corners
// over the side, and where the edges of its nearest side leave it. It can move
// along the side by `way`.
std::vector<Place> FindPlacesOverFace(const ConvexShape& shape,
                                      const ConvexShape::Face& face,
                                      const ConvexShape& other, double way,
                                      double max_height) {
  constexpr double kRounding = 1e-6;  // m
  const double level = face.normal.dot(shape.points[shape.corners[face.first]]);
  std::vector<Place> places;
  const auto add = [&](const Vector3d& position) {
    const double height = face.normal.dot(position) - level;
    if (height <= max_height) places.push_back({position, height});
  };
  const double margin = shape.radius + kRounding;
  for (const Vector3d& point : other.points)
    if (IsOverFace(shape, face, margin + way, point)) add(point);

  std::vector<Vector3d> outline = other.points;
  if (!other.faces.empty()) {
    const auto nearest = std::min_element(
        other.faces.begin(), other.faces.end(),
        [&](const ConvexShape::Face& a, const ConvexShape::Face& b) {
          return a.normal.dot(face.normal) < b.normal.dot(face.normal);
        });
    outline.clear();
    for (int i = 0; i < nearest->count; ++i)
      outline.push_back(other.points[other.corners[nearest->first + i]]);
  }
  // If nothing is over the side yet, it will be after a part of the step
  for (double distance : {0.0, way}) {
    std::vector<Vector3d> part = outline;
    ClipToFace(shape, face, margin + distance, &part);
    for (const Vector3d& position : part) {
      if (std::find(outline.begin(), outline.end(), position) == outline.end())
        add(position);
    }
    if (!places.empty()) break;
  }
  return places;
}

// What both solids do during a step
class Encounter {
 public:
  Encounter(const ConvexShape& vehicle, const StepMotion& vehicle_motion,
            const ConvexShape& obstacle, const StepMotion& obstacle_motion,
            double dt_sec)
      : vehicle_(vehicle),
        vehicle_motion_(vehicle_motion),
        obstacle_(obstacle),
        obstacle_motion_(obstacle_motion),
        dt_sec_(dt_sec),
        velocity_(vehicle_motion.velocity - obstacle_motion.velocity),
        spin_(vehicle_motion.spin - obstacle_motion.spin) {}

  // How much room a plane with this normal leaves, now and after the step
  double FindRoom(const Vector3d& normal) const {
    return vehicle_.FindLowest(normal) - obstacle_.FindHighest(normal);
  }

  double FindRoomAtEnd(const Plane& plane) const {
    // Every point p moves along the normal by
    //   dt * normal . (velocity + spin x (p - center)),
    // so in the end the points lie as if they were seen in another direction
    const Vector3d& normal = plane.normal;
    const Vector3d turn = dt_sec_ * normal.cross(spin_);
    const double way =
        dt_sec_ *
        (normal.dot(velocity_) -
         vehicle_motion_.center.dot(normal.cross(vehicle_motion_.spin)) +
         obstacle_motion_.center.dot(normal.cross(obstacle_motion_.spin)));
    return plane.is_of_vehicle ? vehicle_.FindLowest(normal) -
                                     obstacle_.FindHighest(normal - turn) + way
                               : vehicle_.FindLowest(normal + turn) -
                                     obstacle_.FindHighest(normal) + way;
  }

  // Is there room between the obstacle and the whole way of the vehicle?
  bool PassesBeside(const Vector3d& guess, double needed_room) const {
    ConvexShape way = vehicle_;
    for (const Vector3d& point : vehicle_.points) {
      way.points.push_back(point +
                           dt_sec_ * (vehicle_motion_.GetVelocityAt(point) -
                                      obstacle_motion_.GetVelocityAt(point)));
    }
    Separation separation;
    return FindSeparation(way, obstacle_, guess, &separation) &&
           separation.gap >= needed_room;
  }

  // The farthest that a point of the vehicle moves along the obstacle
  double FindWay() const {
    double reach = 0.0;
    for (const Vector3d& point : vehicle_.points)
      reach = std::max(reach, (point - vehicle_motion_.center).norm());
    return dt_sec_ * (velocity_.norm() + spin_.norm() * reach);
  }

 private:
  const ConvexShape& vehicle_;
  const StepMotion& vehicle_motion_;
  const ConvexShape& obstacle_;
  const StepMotion& obstacle_motion_;
  const double dt_sec_;
  const Vector3d velocity_;  // of the vehicle, seen from the obstacle
  const Vector3d spin_;
};

}  // namespace

bool FindContacts(const ConvexShape& vehicle, const StepMotion& vehicle_motion,
                  const ConvexShape& obstacle,
                  const StepMotion& obstacle_motion, bool is_ground,
                  TimeSec dt_sec, double range, Vector3d* direction,
                  std::vector<Contact>* contacts) {
  const Encounter encounter(vehicle, vehicle_motion, obstacle, obstacle_motion,
                            dt_sec);
  const double radii = vehicle.radius + obstacle.radius;
  const double distance = radii + kSkin;  // that both keep
  if (encounter.FindRoom(*direction) > distance + range) return false;

  Separation separation;
  const bool is_apart =
      FindSeparation(vehicle, obstacle, *direction, &separation);
  if (is_apart) {
    *direction = separation.normal;
    if (separation.gap > distance + range) return false;
  }

  // Which plane must the vehicle not cross? If there is one that it does not
  // reach in this step, nothing is in the way. If it rests on one or slides
  // along it, that one: so it does not stumble where two obstacles form one
  // flat floor. Otherwise the one that it reaches last, because until then it
  // is still beside the obstacle. If both overlap already, the one with the
  // shortest way out.
  const double needed_room = distance + kTouching;
  // A plane counts only if it is between both now
  double min_room = -kInfinity;
  if (is_apart) {
    const double gap = separation.gap - radii;
    min_room =
        radii + (gap >= 0.0 ? std::min(0.5 * gap, 0.05 * kSkin) : 1.5 * gap);
  }
  // Resting on a plane bends the skin a little in each step, because gravity
  // pulls before the plane pushes back
  const double max_sag =
      std::max(0.5 * kSkin, 2.0 * kGravity * dt_sec * dt_sec);
  Plane best;
  double best_score = -kInfinity;
  bool has_best = false, best_rests = false;
  const auto passes = [&](const Plane& plane) {
    if (is_apart) {
      const double most = separation.gap * plane.normal.dot(separation.normal);
      if (most < min_room) return false;
    }
    const double room = encounter.FindRoom(plane.normal);
    if (room < min_room) return false;
    const double room_at_end = encounter.FindRoomAtEnd(plane);
    if (is_apart && room_at_end >= needed_room) return true;

    const double closer = room - room_at_end;
    const bool rests = is_apart && closer <= max_sag;
    double score = room;
    double clearly = 0.05 * kSkin;  // the first ones have the most contacts
    if (rests) {
      score = std::min(0.0, 0.3 * kSkin - closer);
    } else if (is_apart) {
      score = (room - distance) / std::max(closer, 1e-12);
      clearly = 1e-3;
    }
    if (has_best &&
        (rests == best_rests ? score <= best_score + clearly : best_rests)) {
      return false;
    }
    best = plane;
    best_score = score;
    best_rests = rests;
    has_best = true;
    return false;
  };
  for (const auto& face : obstacle.faces) {
    const bool pushes_down = is_ground && face.normal.dot(kUp) < 0.1;
    if (!is_apart && pushes_down) continue;
    if (passes({face.normal, &face, false})) return true;
  }
  if (is_apart || !is_ground) {
    for (const auto& face : vehicle.faces)
      if (passes({-face.normal, &face, true})) return true;
  }
  if (is_apart) {
    if (passes({separation.normal, nullptr, false})) return true;
    if (separation.gap >= needed_room &&
        encounter.PassesBeside(separation.normal, needed_room)) {
      return true;
    }
  } else if (!is_ground && best_score < radii - kDeep) {
    // Somebody put it there. It may fly out in any direction, but if it looks
    // out at the top it stands there and is lifted.
    has_best = false;
    for (const auto& face : obstacle.faces) {
      if (face.normal.dot(kUp) < 0.7) continue;
      const double level = obstacle.FindHighest(face.normal);
      const double room = vehicle.FindLowest(face.normal) - level;
      if (vehicle.FindHighest(face.normal) <= level) continue;
      if (has_best && room <= best_score) continue;
      best = {face.normal, &face, false};
      best_score = room;
      has_best = true;
    }
  }
  if (!has_best) return true;

  const auto add = [&](const Vector3d& on_vehicle, double room) {
    Contact contact;
    contact.arm = on_vehicle - vehicle_motion.center;
    contact.normal = best.normal;
    contact.gap = room - distance;
    contact.velocity = obstacle_motion.GetVelocityAt(on_vehicle);
    contacts->push_back(contact);
  };
  const size_t count_before = contacts->size();
  // The skin reaches around the edges of a side
  const double way = encounter.FindWay() + kSkin + kTouching;
  const double max_room = distance + range;
  if (best.face && best.is_of_vehicle) {
    for (const Place& place :
         FindPlacesOverFace(vehicle, *best.face, obstacle, way, max_room)) {
      add(place.position + best.normal * (place.height - vehicle.radius),
          place.height);
    }
  } else if (best.face) {
    for (const Place& place :
         FindPlacesOverFace(obstacle, *best.face, vehicle, way, max_room)) {
      add(place.position - best.normal * vehicle.radius, place.height);
    }
  }
  if (contacts->size() == count_before && is_apart) {
    best.normal = separation.normal;
    add(separation.on_a - best.normal * vehicle.radius, separation.gap);
  }
  return true;
}

}  // namespace projectairsim
}  // namespace microsoft
