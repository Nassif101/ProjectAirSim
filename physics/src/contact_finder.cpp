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

using Eigen::Affine3d;
using Eigen::Matrix3d;
using Eigen::Vector3d;

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kNeededSkin = 1e-4;  // m, what must be left of the skin
constexpr double kGravity = 9.81;  // m/s^2
constexpr double kRounding = 1e-6;  // m

// The side of a solid that looks in a direction, if there is one
const ConvexShape::Face* FindSide(const ConvexShape& shape,
                                  const Vector3d& direction) {
  constexpr double kSameDirection = 1.0 - 1e-6;
  for (const auto& face : shape.faces)
    if (face.normal.dot(direction) > kSameDirection) return &face;
  return nullptr;
}

// The side of a solid on which somebody stands who was put into it and looks
// out there. At least this part of its height has to be over it.
const ConvexShape::Face* FindTop(const ConvexShape& solid,
                                 const ConvexShape& other, double part) {
  const ConvexShape::Face* top = nullptr;
  double best_room = -kInfinity;
  for (const auto& face : solid.faces) {
    if (face.normal.dot(kUp) < kFlatEnough) continue;
    const double level = solid.FindHighest(face.normal);
    const double room = other.FindLowest(face.normal) - level;
    const double over = other.FindHighest(face.normal) - level;
    if (over <= part * (over - room) || room <= best_room) continue;
    best_room = room;
    top = &face;
  }
  return top;
}

// Everything over a side of a solid, up to `margin` beyond its edges
class Column {
 public:
  Column(const ConvexShape& shape, const ConvexShape::Face& side) {
    walls_.reserve(side.count);
    for (int i = 0; i < side.count; ++i) {
      const Vector3d& from = shape.points[shape.corners[side.first + i]];
      const Vector3d& to =
          shape.points[shape.corners[side.first + (i + 1) % side.count]];
      const Vector3d outwards = (to - from).cross(side.normal).normalized();
      walls_.push_back({outwards, outwards.dot(from)});
    }
  }

  // Puts a lid on it, so it ends there
  void Close(const Vector3d& upwards, double place) {
    walls_.push_back({upwards, place});
  }

  bool Contains(const Vector3d& point, double margin) const {
    for (const Wall& wall : walls_)
      if (wall.outwards.dot(point) - wall.place > margin) return false;
    return true;
  }

  // After which part of its straight way does something get into it? Tells
  // infinity if it never does.
  double FindEntry(const Vector3d& from, const Vector3d& to,
                   double margin) const {
    double enters = 0.0, leaves = 1.0;
    for (const Wall& wall : walls_) {
      const double beyond = wall.outwards.dot(from) - wall.place - margin;
      const double beyond_at_end = wall.outwards.dot(to) - wall.place - margin;
      if (beyond > 0.0 && beyond_at_end > 0.0) return kInfinity;
      if (beyond > 0.0)
        enters = std::max(enters, beyond / (beyond - beyond_at_end));
      if (beyond_at_end > 0.0)
        leaves = std::min(leaves, beyond / (beyond - beyond_at_end));
    }
    return enters <= leaves ? enters : kInfinity;
  }

  // Leaves only the part of a polygon that lies in it. A polygon of two corners
  // is a line.
  void Clip(double margin, std::vector<Vector3d>* polygon) const {
    std::vector<Vector3d> rest;
    for (const Wall& wall : walls_) {
      rest.clear();
      const size_t count = polygon->size();
      for (size_t k = 0; k < count; ++k) {
        const Vector3d &a = (*polygon)[k], &b = (*polygon)[(k + 1) % count];
        const double beyond_a = wall.outwards.dot(a) - wall.place - margin;
        const double beyond_b = wall.outwards.dot(b) - wall.place - margin;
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

 private:
  struct Wall {
    Vector3d outwards;
    double place;
  };
  std::vector<Wall> walls_;
};

// The corners of the side of a solid that looks the most in a direction
std::vector<Vector3d> GetOutline(const ConvexShape& shape,
                                 const Vector3d& direction) {
  if (shape.faces.empty()) return shape.points;
  const auto side = std::max_element(
      shape.faces.begin(), shape.faces.end(),
      [&](const ConvexShape::Face& a, const ConvexShape::Face& b) {
        return a.normal.dot(direction) < b.normal.dot(direction);
      });
  std::vector<Vector3d> outline;
  for (int i = 0; i < side->count; ++i)
    outline.push_back(shape.points[shape.corners[side->first + i]]);
  return outline;
}

// Is some part of a solid over a side? `normal` belongs to the side.
bool IsOver(const ConvexShape& shape, const Column& column,
            const Vector3d& normal, double margin) {
  for (const Vector3d& point : shape.points)
    if (column.Contains(point, margin)) return true;
  std::vector<Vector3d> outline = GetOutline(shape, -normal);
  column.Clip(margin, &outline);
  return !outline.empty();
}

// Where `other` can come down on a side of `shape` in the rest of the step: its
// corners that are or get over the side, and where the edges of its nearest
// side leave it. `get_way` tells how far a point goes.
template <typename GetWay>
std::vector<Vector3d> FindPlacesOverSide(const ConvexShape& shape,
                                         const ConvexShape::Face& side,
                                         const ConvexShape& other,
                                         double max_height,
                                         const GetWay& get_way) {
  const Column column(shape, side);
  const double level = side.normal.dot(shape.points[shape.corners[side.first]]);
  const auto is_near = [&](const Vector3d& point) {
    return side.normal.dot(point) - level <= max_height;
  };
  std::vector<Vector3d> places;
  for (const Vector3d& point : other.points) {
    if (is_near(point) &&
        column.FindEntry(point, point + get_way(point),
                         shape.radius + kSkin + kRounding) <= 1.0) {
      places.push_back(point);
    }
  }

  const std::vector<Vector3d> outline = GetOutline(other, -side.normal);
  std::vector<Vector3d> part = outline;
  column.Clip(shape.radius + kRounding, &part);
  for (const Vector3d& point : part) {
    if (is_near(point) &&
        std::find(outline.begin(), outline.end(), point) == outline.end()) {
      places.push_back(point);
    }
  }
  return places;
}

}  // namespace

std::optional<WayOut> FindWayOut(const ConvexShape& vehicle,
                                 const ConvexShape& obstacle, bool is_ground,
                                 bool is_way_down_free) {
  const auto leads_down = [](const Vector3d& direction) {
    return direction.dot(kUp) < -kFlatEnough;
  };
  const auto look = [&](const Vector3d& direction) {
    const double level = obstacle.FindHighest(direction) + obstacle.radius;
    return WayOut{direction, level,
                  level + vehicle.radius - vehicle.FindLowest(direction)};
  };
  const bool is_flat = obstacle.faces.size() == 2;
  const auto find_shortest = [&](const auto& is_allowed) {
    std::optional<WayOut> best;
    for (const auto& face : obstacle.faces) {
      if (is_ground && face.normal.dot(kUp) < 0.1) continue;
      if (!is_allowed(face.normal)) continue;
      const WayOut way = look(face.normal);
      if (!best || way.depth < best->depth) best = way;
    }
    if (is_ground) return best;

    // It may be shorter to where a side of the vehicle has passed the obstacle.
    // But if that is a brick of a wall, this way leads into the next one. So it
    // has to be a lot shorter.
    std::optional<WayOut> best_own;
    for (const auto& face : vehicle.faces) {
      if (!is_allowed(-face.normal)) continue;
      // Where a triangle ends, the next one of the same wall often begins. So
      // there is no way out along it.
      constexpr double kAlong = 0.3;
      if (is_flat &&
          std::abs(face.normal.dot(obstacle.faces[0].normal)) < kAlong) {
        continue;
      }
      const WayOut way = look(-face.normal);
      if (!best_own || way.depth < best_own->depth) best_own = way;
    }
    if (best_own &&
        (!best || best->depth > kDeep || best_own->depth < 0.5 * best->depth)) {
      best = best_own;
    }
    return best;
  };

  auto best = find_shortest([](const Vector3d&) { return true; });
  if (!best || is_ground) return best;
  const bool is_deep = best->depth > kDeep;
  if (is_deep || leads_down(best->direction)) {
    // A floor can be so thin that the way down is shorter. But whoever is well
    // over it belongs there. If it is deep in it, somebody put it there, and
    // then it is enough that it looks out at the top.
    if (const auto* top = FindTop(obstacle, vehicle, is_deep ? 0.0 : 0.2))
      return look(top->normal);
  }
  if (leads_down(best->direction) && !is_way_down_free) {
    // Whoever looks out at the bottom is squeezed under it and stays there
    const double height = vehicle.FindHighest(best->direction) -
                          vehicle.FindLowest(best->direction) +
                          2.0 * vehicle.radius;
    const bool is_under_it = best->depth < height;
    best = find_shortest([&](const Vector3d& direction) {
      return !leads_down(direction) && !(is_under_it && leads_down(-direction));
    });
  }
  if (!best || best->depth > kDeep) return std::nullopt;
  return best;
}

ContactFinder::ContactFinder(const ConvexShape& vehicle, const Affine3d& motion,
                             const Vector3d& center, const Vector3d& speed,
                             const Vector3d& spin, double range, TimeSec dt_sec,
                             bool gets_out)
    : start_(vehicle),
      motion_(motion),
      center_(center),
      speed_(speed),
      spin_(spin),
      range_(range),
      dt_sec_(dt_sec),
      gets_out_(gets_out),
      max_sag_(std::max(0.5 * kSkin, 2.0 * kGravity * dt_sec * dt_sec)),
      end_(GetMoment(1.0)) {
  for (int i = 0; i < 3; ++i) {
    const float size = std::abs(static_cast<float>(center[i]));
    grain_[i] = std::nextafter(size, 2.0f * size + 1.0f) - size;
  }
}

ContactFinder::Moment ContactFinder::GetMoment(double part) const {
  Affine3d there;
  there.linear() =
      (1.0 - part) * Matrix3d::Identity() + part * motion_.linear();
  there.translation() = part * motion_.translation();
  Moment moment{part, start_, there.inverse(Eigen::Affine)};
  for (Vector3d& point : moment.vehicle.points) point = there * point;
  const Matrix3d turn = moment.back.linear().transpose();
  for (auto& face : moment.vehicle.faces)
    face.normal = (turn * face.normal).normalized();
  return moment;
}

Vector3d ContactFinder::GetWay(const Moment& moment,
                               const Vector3d& place) const {
  const Vector3d start = moment.back * place;
  return (1.0 - moment.part) * (motion_ * start - start);
}

double ContactFinder::GetSlip(const Vector3d& place,
                              const Vector3d& normal) const {
  const Vector3d speed = speed_ + spin_.cross(place - center_);
  return (speed - normal.dot(speed) * normal).norm() * dt_sec_;
}

bool ContactFinder::FindHit(const ConvexShape& obstacle,
                            const Separation& at_start, bool is_held,
                            Hit* hit) const {
  constexpr int kMaxRounds = 50;
  constexpr double kClose = 1e-7;  // m
  const double radii = start_.radius + obstacle.radius;
  // Whoever is even closer, because it just got out of something, must be able
  // to turn there too. So it may use up a half of what is left.
  constexpr double kLeast = 1e-6;  // m
  const double room_at_start = at_start.gap - radii;
  const double needed =
      radii + std::min({kNeededSkin, std::max(0.5 * room_at_start, kLeast),
                        room_at_start - 1e-9});
  const std::vector<Vector3d>& ends = end_.vehicle.points;
  *hit = Hit();
  hit->normal = at_start.normal;
  hit->nearest = at_start.on_a;

  // Step 1 - Go on until the vehicle has come through the skin
  bool is_through = false;
  double gap = kInfinity;
  Separation separation;
  ConvexShape vehicle;
  for (int round = 0; !is_through; ++round) {
    // How long does a plane with this normal stay between both?
    const double level = obstacle.FindHighest(hit->normal);
    double until = 1.0, lowest = kInfinity;
    for (size_t i = 0; i < ends.size(); ++i) {
      const double height_at_end = hit->normal.dot(ends[i]) - level;
      lowest = std::min(lowest, height_at_end);
      if (height_at_end >= needed) continue;
      const double height = hit->normal.dot(start_.points[i]) - level;
      until = std::min(until, (height - needed) / (height - height_at_end));
    }
    if (until >= 1.0) {
      const double enough =
          radii + kSkin + kTouching + 2.0 * GetGrain(hit->normal);
      if (is_held || lowest >= enough) return false;
      break;
    }
    // At this time it may still lie between them if it turns a little
    hit->part = std::max(hit->part, until);
    vehicle.points = start_.points;
    for (size_t i = 0; i < ends.size(); ++i)
      vehicle.points[i] += hit->part * (ends[i] - start_.points[i]);
    is_through = true;
    if (FindSeparation(vehicle, obstacle, hit->normal, &separation)) {
      hit->normal = separation.normal;
      hit->nearest = separation.on_a;
      is_through = separation.gap <= needed + kClose || round == kMaxRounds;
    }
  }

  // Step 2 - If it gets by, look where it is at the end
  if (!is_through) {
    hit->part = 1.0;
    if (FindSeparation(end_.vehicle, obstacle, hit->normal, &separation)) {
      hit->normal = separation.normal;
      hit->nearest = separation.on_a;
      gap = separation.gap - radii;
    }
  }

  // Step 3 - Find out what it touches there. Something round has no edges.
  hit->side = FindSide(obstacle, hit->normal);
  const bool is_edge = !hit->side && obstacle.radius == 0.0;
  hit->skin = is_edge ? kEdgeSkin : kSkin;
  const double level = obstacle.FindHighest(hit->normal) + radii;
  const double room = start_.FindLowest(hit->normal) - level;
  constexpr double kHardlyMoves = 0.005;  // m/s
  const double slip = GetSlip(hit->nearest, hit->normal);
  const bool slides = slip > kHardlyMoves * dt_sec_;
  bool is_side = !is_edge;
  if (is_edge && !slides) {
    // Whoever stands on a side must not fall into its skin when it looks like
    // an edge for one step
    constexpr double kAlmostSameDirection = 1.0 - 1e-5;
    for (const auto& face : obstacle.faces)
      is_side = is_side || face.normal.dot(hit->normal) > kAlmostSameDirection;
  }
  if (is_side) {
    // Every lift gives the vehicle energy. Whoever rolls over the edge of a
    // side touches the edge in one step and the side in the next. If the
    // thicker skin of the side lifted it then, it would rock for ever. So only
    // whoever slides is lifted, by less than what friction takes from it.
    constexpr double kSlope = 0.1;
    const double lift = gets_out_ ? kSkin : kSlope * slip / kRecovery;
    hit->skin = std::clamp(room + kAllowedDepth + lift, kEdgeSkin, kSkin);
  }
  // Rounding must not use up what is left of it
  hit->skin += GetGrain(hit->normal);
  const double closer = room + level - end_.vehicle.FindLowest(hit->normal);
  const bool is_slow = closer <= max_sag_;
  if (!is_through) {
    // Whoever slides over an edge may be this deep in its skin. If the next
    // corner would count before that, it would be in the way like a stone. And
    // an edge that comes close fast can still pass by. But whoever stands on
    // edges must feel them all the time.
    const double touching =
        is_edge && slides ? hit->skin - kAllowedDepth : hit->skin + kTouching;
    if (gap >= touching + GetGrain(hit->normal) || (is_edge && !is_slow))
      return false;
  }
  hit->is_resting = !is_edge && is_slow;
  hit->time = hit->part;
  if (hit->side) {
    // It counts from when it is over the side, not over its neighbour
    Column column(obstacle, *hit->side);
    const double margin = radii + kRounding;
    hit->is_resting =
        hit->is_resting && IsOver(start_, column, hit->normal, margin);
    column.Close(hit->normal, level + hit->skin - margin);
    for (size_t i = 0; i < ends.size(); ++i) {
      hit->time = std::min(hit->time,
                           column.FindEntry(start_.points[i], ends[i], margin));
    }
  } else if (!is_edge) {
    hit->time =
        room > hit->skin ? std::min(1.0, (room - hit->skin) / closer) : 0.0;
  }
  return true;
}

void ContactFinder::AddContacts(const ConvexShape& obstacle, const Hit& hit,
                                std::vector<Contact>* contacts) const {
  Moment other;
  if (hit.part < 1.0) other = GetMoment(hit.part);
  const Moment& moment = hit.part < 1.0 ? other : end_;
  const size_t count_before = contacts->size();
  if (hit.side) {
    AddContactsAtSide(obstacle, *hit.side, hit.skin, moment, contacts);
  } else if (const auto* side = FindSide(moment.vehicle, -hit.normal)) {
    AddContactsAtOwnSide(obstacle, *side, hit.skin, moment, contacts);
  }
  if (contacts->size() == count_before) {
    const double level = obstacle.FindHighest(hit.normal) + obstacle.radius;
    AddContact(hit.normal, level, hit.skin, moment.back * hit.nearest,
               contacts);
  }
}

void ContactFinder::AddContactsOnWayOut(const ConvexShape& obstacle,
                                        const Vector3d& direction,
                                        std::vector<Contact>* contacts) const {
  const Moment moment{0.0, start_, Affine3d::Identity()};
  if (const auto* side = FindSide(obstacle, direction)) {
    AddContactsAtSide(obstacle, *side, kSkin, moment, contacts);
  } else if (const auto* own_side = FindSide(start_, -direction)) {
    AddContactsAtOwnSide(obstacle, *own_side, kSkin, moment, contacts);
  }
}

void ContactFinder::AddContactsAtSide(const ConvexShape& obstacle,
                                      const ConvexShape::Face& side,
                                      double skin, const Moment& moment,
                                      std::vector<Contact>* contacts) const {
  const double radii = start_.radius + obstacle.radius;
  const double level = obstacle.FindHighest(side.normal) + obstacle.radius;
  const auto places = FindPlacesOverSide(
      obstacle, side, moment.vehicle, radii + kSkin + range_,
      [&](const Vector3d& place) { return GetWay(moment, place); });
  for (const Vector3d& place : places)
    AddContact(side.normal, level, skin, moment.back * place, contacts);
}

void ContactFinder::AddContactsAtOwnSide(const ConvexShape& obstacle,
                                         const ConvexShape::Face& side,
                                         double skin, const Moment& moment,
                                         std::vector<Contact>* contacts) const {
  const ConvexShape& vehicle = moment.vehicle;
  const double radii = start_.radius + obstacle.radius;
  const Vector3d normal = -side.normal;
  const double lowest = vehicle.FindLowest(normal);
  const auto places =
      FindPlacesOverSide(vehicle, side, obstacle, radii + kSkin + range_,
                         [&](const Vector3d& place) -> Vector3d {
                           return -GetWay(moment, place);
                         });
  for (const Vector3d& place : places) {
    const double height = normal.dot(place);
    AddContact(normal, height + obstacle.radius, skin,
               moment.back * (place + (lowest - height) * normal), contacts);
  }
}

void ContactFinder::AddContact(const Vector3d& normal, double level,
                               double skin, const Vector3d& corner,
                               std::vector<Contact>* contacts) const {
  // Something round is always touched right below its corner, however it turns
  const Vector3d place = corner - start_.radius * normal;
  Contact contact;
  contact.arm = place - center_;
  contact.normal = normal;
  contact.level = level;
  contact.gap = normal.dot(place) - level - skin;
  if (contact.gap > 0.0)
    contact.gap = std::max(0.0, contact.gap - GetGrain(normal));
  contacts->push_back(contact);
}

}  // namespace projectairsim
}  // namespace microsoft
