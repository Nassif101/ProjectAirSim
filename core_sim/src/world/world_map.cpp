// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_map.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <utility>

#include "core_sim/math_utils.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox2d;
using Eigen::Vector2d;
using Eigen::Vector3d;

double Cross(const Vector2d& a, const Vector2d& b) {
  return a.x() * b.y() - a.y() * b.x();
}

// The corners of the shape without dents around these points, one after another
std::vector<Vector2d> FindHull(std::vector<Vector2d> points) {
  std::sort(points.begin(), points.end(),
            [](const Vector2d& a, const Vector2d& b) {
              return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
            });
  points.erase(std::unique(points.begin(), points.end()), points.end());
  if (points.size() < 3) return points;
  std::vector<Vector2d> hull;
  for (int half = 0; half < 2; ++half) {
    const size_t first = hull.size();
    for (const Vector2d& point : points) {
      while (hull.size() >= first + 2 &&
             Cross(hull.back() - hull[hull.size() - 2], point - hull.back()) <=
                 0.0) {
        hull.pop_back();
      }
      hull.push_back(point);
    }
    hull.pop_back();  // the other half starts with it
    std::reverse(points.begin(), points.end());
  }
  return hull;
}

// The place on the straight line from a to b that is closest to another one
Vector2d GetClosestOnLine(const Vector2d& a, const Vector2d& b,
                          const Vector2d& place) {
  const Vector2d line = b - a;
  const double length = line.squaredNorm();
  if (length == 0.0) return a;
  return a + std::min(1.0, std::max(0.0, line.dot(place - a) / length)) * line;
}

}  // namespace

double GetDistanceToLine(const Vector2d& a, const Vector2d& b,
                         const Vector2d& place) {
  return (GetClosestOnLine(a, b, place) - place).norm();
}

WorldMap::WorldMap(const GeneratedWorld& world, double lowest, double highest,
                   double step, double farthest, const AlignedBox2d& area)
    : area_(!area.isEmpty() ? area
                            : AlignedBox2d(world.area.min().head<2>(),
                                           world.area.max().head<2>())),
      step_(step),
      farthest_(farthest),
      rows_(1 + static_cast<int>(std::floor(area_.sizes().x() / step))),
      columns_(1 + static_cast<int>(std::floor(area_.sizes().y() / step))),
      rooms_(static_cast<size_t>(rows_) * columns_,
             static_cast<float>(farthest)),
      cell_size_(std::max(1.0, 0.25 * farthest)),
      cell_counts_(1 + (area_.sizes().array() / cell_size_).cast<int>()),
      cells_(cell_counts_.prod()) {
  // How far each model gets from its place
  std::vector<double> reaches;
  for (const WorldModel& model : world.models) {
    double reach = 0.0;
    for (const WorldSolid& solid : model.solids)
      for (const Vector3d& point : solid.points)
        reach = std::max(reach, point.norm() + solid.radius);
    reaches.push_back(reach);
  }
  for (size_t number = 0; number < world.things.size(); ++number) {
    const WorldThing& thing = world.things[number];
    const AlignedBox2d there(Vector2d(thing.place.head<2>()));
    if (IsFarAway(there, thing.size * reaches[thing.model])) continue;
    for (const WorldSolid& solid : world.models[thing.model].solids) {
      std::vector<Vector3d> points;
      AlignedBox2d box;
      for (const Vector3d& point : solid.points) {
        points.push_back(thing.place + thing.turn * (thing.size * point));
        box.extend(points.back().head<2>());
      }
      // The heights count from the ground, and that can be a slope. So it is a
      // plane here, and something long is at the same height at both ends.
      const Vector2d middle = box.center();
      const double depth = world.GetFloor(middle.x(), middle.y());
      Vector2d slope;
      for (int axis = 0; axis < 2; ++axis) {
        const double half = std::max(0.25, 0.5 * box.sizes()[axis]);
        const Vector2d side = half * Vector2d::Unit(axis);
        slope[axis] =
            (world.GetFloor(middle.x() + side.x(), middle.y() + side.y()) -
             world.GetFloor(middle.x() - side.x(), middle.y() - side.y())) /
            (2.0 * half);
      }
      // How far the ground is above and below this plane
      double above = 0.0, below = 0.0;
      for (Vector3d& point : points) {
        const double plane = depth + slope.dot(point.head<2>() - middle);
        const double ground = world.GetFloor(point.x(), point.y());
        above = std::max(above, plane - ground);
        below = std::max(below, ground - plane);
        point.z() -= plane;
      }
      // Down is positive
      const double radius = solid.radius * thing.size;
      const double reach = radius * std::sqrt(1.0 + slope.squaredNorm());
      const double top = -highest - above - reach;
      const double bottom = -lowest + below + reach;

      std::vector<Vector2d> inside;
      for (size_t i = 0; i < points.size(); ++i) {
        const Vector3d& a = points[i];
        if (a.z() >= top && a.z() <= bottom) inside.push_back(a.head<2>());
        for (size_t j = 0; j < i; ++j) {
          const Vector3d& b = points[j];
          for (double level : {top, bottom}) {
            if ((a.z() - level) * (b.z() - level) >= 0.0) continue;
            const double part = (level - a.z()) / (b.z() - a.z());
            inside.push_back((a + part * (b - a)).head<2>());
          }
        }
      }
      if (inside.empty()) continue;
      AddOutline({FindHull(inside), radius, {}, static_cast<int>(number)});
    }
  }
}

bool WorldMap::IsFarAway(const AlignedBox2d& box, double radius) const {
  const double distance = radius + farthest_;
  const Vector2d last = GetPlace(static_cast<int>(rooms_.size()) - 1);
  return (box.max().array() + distance < area_.min().array()).any() ||
         (box.min().array() - distance > last.array()).any();
}

void WorldMap::AddOutline(Outline outline) {
  AlignedBox2d& box = outline.box;
  for (const Vector2d& corner : outline.corners) box.extend(corner);
  if (IsFarAway(box, outline.radius)) return;
  box.min().array() -= outline.radius;
  box.max().array() += outline.radius;
  const Vector2d low =
      (box.min() - area_.min() - Vector2d::Constant(farthest_)) / step_;
  const Vector2d high =
      (box.max() - area_.min() + Vector2d::Constant(farthest_)) / step_;
  const int first_row = std::max(0, static_cast<int>(low.x()));
  const int last_row = static_cast<int>(std::min(rows_ - 1.0, high.x()));
  const int first_column = std::max(0, static_cast<int>(low.y()));
  const int last_column = static_cast<int>(std::min(columns_ - 1.0, high.y()));
  for (int row = first_row; row <= last_row; ++row) {
    for (int column = first_column; column <= last_column; ++column) {
      const int node = row * columns_ + column;
      const double distance = GetDistance(outline, GetPlace(node));
      if (distance < rooms_[node]) rooms_[node] = static_cast<float>(distance);
    }
  }
  const Eigen::AlignedBox2i cells = GetCells(box);
  for (int row = cells.min().x(); row <= cells.max().x(); ++row)
    for (int column = cells.min().y(); column <= cells.max().y(); ++column)
      cells_[row * cell_counts_.y() + column].push_back(
          static_cast<int>(outlines_.size()));
  outlines_.push_back(std::move(outline));
}

Eigen::AlignedBox2i WorldMap::GetCells(const AlignedBox2d& region) const {
  // What is outside of the area belongs to the cells at its edge
  const auto get_cell = [this](const Vector2d& place) {
    const Eigen::Array2d cell = (place - area_.min()).array() / cell_size_;
    return Eigen::Vector2i(
        cell.max(0.0).min((cell_counts_ - 1).cast<double>()).cast<int>());
  };
  return {get_cell(region.min()), get_cell(region.max())};
}

template <typename Visit>
void WorldMap::ForOutlines(const AlignedBox2d& region, double distance,
                           Visit&& visit) const {
  const Vector2d around = Vector2d::Constant(distance);
  const Eigen::AlignedBox2i cells =
      GetCells({region.min() - around, region.max() + around});
  for (int row = cells.min().x(); row <= cells.max().x(); ++row) {
    for (int column = cells.min().y(); column <= cells.max().y(); ++column) {
      for (int number : cells_[row * cell_counts_.y() + column]) {
        const Outline& outline = outlines_[number];
        if (outline.box.exteriorDistance(region) < distance) visit(outline);
      }
    }
  }
}

double WorldMap::GetDistance(const Outline& outline, const Vector2d& place) {
  const auto& corners = outline.corners;
  double distance = std::numeric_limits<double>::infinity();
  bool is_inside = corners.size() > 2;
  for (size_t i = 0; i < corners.size(); ++i) {
    const Vector2d& a = corners[i];
    const Vector2d& b = corners[(i + 1) % corners.size()];
    distance = std::min(distance, GetDistanceToLine(a, b, place));
    if (Cross(b - a, place - a) < 0.0) is_inside = false;
  }
  return is_inside ? 0.0 : std::max(0.0, distance - outline.radius);
}

int WorldMap::GetNode(const Vector2d& place) const {
  const Vector2d from_corner = (place - area_.min()) / step_;
  const int row = static_cast<int>(
      std::lround(std::min(rows_ - 1.0, std::max(0.0, from_corner.x()))));
  const int column = static_cast<int>(
      std::lround(std::min(columns_ - 1.0, std::max(0.0, from_corner.y()))));
  return row * columns_ + column;
}

Vector2d WorldMap::GetPlace(int node) const {
  return area_.min() + step_ * Vector2d(node / columns_, node % columns_);
}

template <typename Visit>
void WorldMap::ForNeighbors(int node, Visit&& visit) const {
  const int row = node / columns_, column = node % columns_;
  for (int up = -1; up <= 1; ++up) {
    for (int right = -1; right <= 1; ++right) {
      if ((up == 0 && right == 0) || row + up < 0 || row + up >= rows_ ||
          column + right < 0 || column + right >= columns_) {
        continue;
      }
      visit(node + up * columns_ + right,
            up != 0 && right != 0 ? std::sqrt(2.0) * step_ : step_);
    }
  }
}

int WorldMap::FindThing(const Vector2d& place, double distance) const {
  int thing = -1;
  ForOutlines(AlignedBox2d(place), distance, [&](const Outline& outline) {
    const double here = GetDistance(outline, place);
    if (here >= distance) return;
    distance = here;
    thing = outline.thing;
  });
  return thing;
}

double WorldMap::GetRoom(const Vector2d& place) const {
  return rooms_[GetNode(place)];
}

double WorldMap::MeasureGap(const Vector2d& place) const {
  constexpr double kInfinite = std::numeric_limits<double>::infinity();
  const Outline* closest = nullptr;
  double here = kInfinite;
  for (const Outline& outline : outlines_) {
    const double distance = GetDistance(outline, place);
    if (distance < here) {
      here = distance;
      closest = &outline;
    }
  }
  double gap = kInfinite;
  if (closest == nullptr) return gap;
  for (const Outline& outline : outlines_) {
    const double there = GetDistance(outline, place);
    if (there > here + 2.0 * step_) continue;
    double width = kInfinite;
    for (const Vector2d& corner : outline.corners)
      width = std::min(width, GetDistance(*closest, corner) - outline.radius);
    for (const Vector2d& corner : closest->corners)
      width = std::min(width, GetDistance(outline, corner) - closest->radius);
    // Only in a gap is the way across this place about the shortest one from
    // one obstacle to the other
    if (here + there < width + 0.3 * step_) gap = std::min(gap, width);
  }
  return gap;
}

double WorldMap::MeasureRoom(const Vector2d& place) const {
  double room = farthest_;
  // It cannot be much more than at the closest node
  const int node = GetNode(place);
  const double most = rooms_[node] + (GetPlace(node) - place).norm() + 0.001;
  ForOutlines(AlignedBox2d(place), std::min(farthest_, most),
              [&](const Outline& outline) {
                room = std::min(room, GetDistance(outline, place));
              });
  return room;
}

Vector2d WorldMap::MoveToMiddle(const Vector2d& place) const {
  Vector2d best = place;
  double room = MeasureRoom(place);
  for (double length = 0.5 * step_; length > 0.02 * step_; length *= 0.5) {
    const Vector2d from = best;
    for (int i = 0; i < 8; ++i) {
      const double angle = 0.25 * M_PI * i;
      const Vector2d next =
          from + length * Vector2d(std::cos(angle), std::sin(angle));
      const double more = MeasureRoom(next);
      if (more <= room) continue;
      room = more;
      best = next;
    }
  }
  return best;
}

bool WorldMap::IsFree(const Vector2d& from, const Vector2d& to,
                      double room) const {
  const Vector2d way = to - from;
  const double length = way.norm();
  // Most ways are blocked, and the nodes know that quickly
  for (double place = 0.0; place < length;) {
    const double here = GetRoom(from + place / length * way);
    if (here < room - step_) return false;
    place += std::max(0.5 * step_, here - room);
  }

  // One piece after the other, each with what is around it
  const int parts = 1 + static_cast<int>(length / (0.2 * step_));
  const auto get_place = [&](int i) {
    return Vector2d(from + static_cast<double>(i) / parts * way);
  };
  const int parts_of_piece =
      1 + static_cast<int>(2.0 * cell_size_ / (0.2 * step_));
  for (int first = 0; first <= parts; first += parts_of_piece) {
    const int last = std::min(parts, first + parts_of_piece - 1);
    AlignedBox2d piece(get_place(first));
    piece.extend(get_place(last));
    bool is_free = true;
    ForOutlines(piece, room, [&](const Outline& outline) {
      for (int i = first; i <= last && is_free; ++i)
        is_free = GetDistance(outline, get_place(i)) >= room;
    });
    if (!is_free) return false;
  }
  return true;
}

std::vector<Vector2d> WorldMap::FindWay(const Vector2d& from,
                                        const Vector2d& to, double* narrowest,
                                        double room) const {
  constexpr float kUnseen = -1.0f;
  const int start = GetNode(from), goal = GetNode(to);

  // First always goes on where there is the most room. When that gets to the
  // goal, the least room so far is what the widest way has.
  std::vector<float> widths(rooms_.size(), kUnseen);
  std::vector<int> before(rooms_.size(), -1);
  std::priority_queue<std::pair<float, int>> widest;
  widths[start] = rooms_[start];
  widest.emplace(rooms_[start], start);
  while (!widest.empty() && widths[goal] == kUnseen) {
    const float width = widest.top().first;
    const int node = widest.top().second;
    widest.pop();
    ForNeighbors(node, [&](int neighbor, double) {
      if (widths[neighbor] != kUnseen) return;
      widths[neighbor] = std::min(width, rooms_[neighbor]);
      before[neighbor] = node;
      widest.emplace(widths[neighbor], neighbor);
    });
  }
  if (widths[goal] <= 0.0f) return {};
  // The nodes are seldom exactly in the middle of a gap, so this measures all
  // that could be the narrowest one
  *narrowest = std::numeric_limits<double>::infinity();
  for (int node = goal; node >= 0; node = before[node]) {
    if (rooms_[node] < std::min<double>(widths[goal] + step_, farthest_))
      *narrowest = std::min(*narrowest, MeasureGap(GetPlace(node)));
  }
  if (!std::isfinite(*narrowest)) *narrowest = 2.0 * widths[goal];
  return FindShortWay(from, to, std::min<double>(widths[goal], room), room);
}

std::vector<Vector2d> WorldMap::FindShortWay(const Vector2d& from,
                                             const Vector2d& to,
                                             double least_room,
                                             double room) const {
  const int start = GetNode(from), goal = GetNode(to);
  // 1 m close to an obstacle counts like several others
  const auto get_cost = [&](int node) {
    return 1.0 + 3.0 * std::max(0.0, 1.0 - rooms_[node] / (1.5 * room));
  };
  // What the rest of the way costs at least, so that this looks into the
  // direction of the goal first
  const auto get_rest = [&](int node) {
    return static_cast<float>((GetPlace(node) - GetPlace(goal)).norm());
  };
  std::vector<float> costs(rooms_.size(),
                           std::numeric_limits<float>::infinity());
  std::vector<int> before(rooms_.size(), -1);
  using Step = std::pair<float, int>;
  std::priority_queue<Step, std::vector<Step>, std::greater<Step>> shortest;
  costs[start] = 0.0f;
  shortest.emplace(get_rest(start), start);
  while (!shortest.empty()) {
    const float whole = shortest.top().first;
    const int node = shortest.top().second;
    shortest.pop();
    if (node == goal) break;
    const float cost = costs[node];
    if (whole > cost + get_rest(node)) continue;
    ForNeighbors(node, [&](int neighbor, double length) {
      if (rooms_[neighbor] < least_room && neighbor != goal) return;
      const auto next = static_cast<float>(
          cost + 0.5 * length * (get_cost(node) + get_cost(neighbor)));
      if (next >= costs[neighbor]) return;
      costs[neighbor] = next;
      before[neighbor] = node;
      shortest.emplace(next + get_rest(neighbor), neighbor);
    });
  }
  if (before[goal] < 0 && goal != start) return {};
  std::vector<Vector2d> places;
  for (int node = goal; node >= 0; node = before[node]) {
    const Vector2d place = GetPlace(node);
    places.push_back(rooms_[node] < least_room + step_ ? MoveToMiddle(place)
                                                       : place);
  }
  std::reverse(places.begin(), places.end());
  places.front() = from;
  places.back() = to;

  std::vector<double> rooms;
  for (const Vector2d& place : places)
    rooms.push_back(0.95 * std::min(MeasureRoom(place), room));
  // Is a straight piece nowhere closer to something than what it replaces?
  const auto can_replace = [&](size_t first, size_t last) {
    const Vector2d& a = places[first];
    const Vector2d& b = places[last];
    // This is quick, and most pieces fail here already
    if (!IsFree(a, b, *std::min_element(&rooms[first], &rooms[last] + 1)))
      return false;
    for (size_t i = first; i < last; ++i) {
      if (!IsFree(GetClosestOnLine(a, b, places[i]),
                  GetClosestOnLine(a, b, places[i + 1]),
                  std::min(rooms[i], rooms[i + 1])))
        return false;
    }
    return true;
  };

  // Leaves out every corner that is not needed
  std::vector<Vector2d> way{places.front()};
  for (size_t i = 0; i + 1 < places.size();) {
    size_t next = places.size() - 1;
    while (next > i + 1 && !can_replace(i, next)) --next;
    way.push_back(places[next]);
    i = next;
  }
  return way;
}

std::vector<int> WorldMap::FindRegions(double least_room) const {
  std::vector<int> regions(rooms_.size(), -1);
  std::vector<int> next;
  int count = 0;
  const auto visit = [&](int node, double) {
    if (regions[node] >= 0 || rooms_[node] < least_room) return;
    regions[node] = count;
    next.push_back(node);
  };
  for (size_t first = 0; first < rooms_.size(); ++first) {
    visit(static_cast<int>(first), 0.0);
    if (next.empty()) continue;
    while (!next.empty()) {
      const int node = next.back();
      next.pop_back();
      ForNeighbors(node, visit);
    }
    ++count;
  }
  return regions;
}

double WorldMap::GetFreeDistance(double size, const Vector2d& start) const {
  // Nodes that are closer than one step to an obstacle are left out, so that
  // nothing gets through a pane of glass between two nodes
  const std::vector<int> regions = FindRegions(step_);
  const int region = regions[GetNode(start)];

  constexpr int kDirections = 16;
  constexpr int kPlaces = 24;  // in each direction
  const double radius = 0.5 * size;
  double sum = 0.0;
  int count = 0;
  for (int i = 0; i < kPlaces * kPlaces; ++i) {
    const Vector2d part((i / kPlaces + 0.5) / kPlaces,
                        (i % kPlaces + 0.5) / kPlaces);
    const Vector2d from = area_.min() + part.cwiseProduct(area_.sizes());
    if (regions[GetNode(from)] != region || GetRoom(from) <= radius) continue;
    for (int j = 0; j < kDirections; ++j) {
      const double angle = 2.0 * M_PI * j / kDirections;
      const Vector2d along(std::cos(angle), std::sin(angle));
      double edge = std::numeric_limits<double>::infinity();
      for (int axis = 0; axis < 2; ++axis) {
        if (std::abs(along[axis]) < 1e-9) continue;
        const Vector2d& side = along[axis] > 0.0 ? area_.max() : area_.min();
        edge = std::min(edge, (side[axis] - from[axis]) / along[axis]);
      }
      double distance = 0.0;
      while (distance < edge) {
        const double room = GetRoom(from + distance * along) - radius;
        if (room <= 0.0) break;
        distance += std::max(room, 0.5 * step_);
      }
      sum += std::min(distance, edge);
      ++count;
    }
  }
  return count > 0 ? sum / count : 0.0;
}

}  // namespace projectairsim
}  // namespace microsoft
