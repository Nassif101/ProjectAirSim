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

double GetDistanceToEdge(const Vector2d& a, const Vector2d& b,
                         const Vector2d& place) {
  const Vector2d edge = b - a;
  const double length = edge.squaredNorm();
  const double part =
      length > 0.0 ? std::min(1.0, std::max(0.0, edge.dot(place - a) / length))
                   : 0.0;
  return (a + part * edge - place).norm();
}

}  // namespace

WorldMap::WorldMap(const GeneratedWorld& world, double lowest, double highest,
                   double step, double farthest)
    : area_(world.area.min().head<2>(), world.area.max().head<2>()),
      step_(step),
      farthest_(farthest),
      rows_(1 + static_cast<int>(std::floor(area_.sizes().x() / step))),
      columns_(1 + static_cast<int>(std::floor(area_.sizes().y() / step))),
      rooms_(static_cast<size_t>(rows_) * columns_,
             static_cast<float>(farthest)) {
  for (const WorldThing& thing : world.things) {
    for (const WorldSolid& solid : world.models[thing.model].solids) {
      const double radius = solid.radius * thing.size;
      std::vector<Vector3d> points;
      Vector3d middle = Vector3d::Zero();
      for (const Vector3d& point : solid.points) {
        points.push_back(thing.place + thing.turn * (thing.size * point));
        middle += points.back() / static_cast<double>(solid.points.size());
      }
      // Down is positive
      const double ground = world.ground.GetDepth(middle.x(), middle.y());
      const double top = ground - highest - radius;
      const double bottom = ground - lowest + radius;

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
      if (!inside.empty()) AddOutline({FindHull(inside), radius, {}});
    }
  }
}

void WorldMap::AddOutline(Outline outline) {
  AlignedBox2d& box = outline.box;
  for (const Vector2d& corner : outline.corners) box.extend(corner);
  box.min().array() -= outline.radius;
  box.max().array() += outline.radius;
  const Vector2d low =
      (box.min() - area_.min() - Vector2d::Constant(farthest_)) / step_;
  const Vector2d high =
      (box.max() - area_.min() + Vector2d::Constant(farthest_)) / step_;
  if (high.x() < 0.0 || high.y() < 0.0 || low.x() > rows_ - 1 ||
      low.y() > columns_ - 1) {
    return;
  }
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
  outlines_.push_back(std::move(outline));
}

double WorldMap::GetDistance(const Outline& outline, const Vector2d& place) {
  const auto& corners = outline.corners;
  double distance = std::numeric_limits<double>::infinity();
  bool is_inside = corners.size() > 2;
  for (size_t i = 0; i < corners.size(); ++i) {
    const Vector2d& a = corners[i];
    const Vector2d& b = corners[(i + 1) % corners.size()];
    distance = std::min(distance, GetDistanceToEdge(a, b, place));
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
  for (const Outline& outline : outlines_)
    if (outline.box.exteriorDistance(place) < room)
      room = std::min(room, GetDistance(outline, place));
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

  AlignedBox2d around(from);
  around.extend(to);
  const int parts = 1 + static_cast<int>(length / (0.2 * step_));
  for (const Outline& outline : outlines_) {
    if (outline.box.exteriorDistance(around) >= room) continue;
    for (int i = 0; i <= parts; ++i)
      if (GetDistance(outline, from + static_cast<double>(i) / parts * way) <
          room)
        return false;
  }
  return true;
}

std::vector<Vector2d> WorldMap::FindWay(const Vector2d& from,
                                        const Vector2d& to,
                                        double* narrowest) const {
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
    const auto [width, node] = widest.top();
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
  return FindShortWay(from, to, std::min(widths[goal], 1.0f));
}

std::vector<Vector2d> WorldMap::FindShortWay(const Vector2d& from,
                                             const Vector2d& to,
                                             double least_room) const {
  const int start = GetNode(from), goal = GetNode(to);
  // 1 m close to an obstacle counts like several others
  const auto get_cost = [&](int node) {
    const double room = rooms_[node];
    return 1.0 + 3.0 * std::max(0.0, 1.0 - room / 1.5);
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
    const auto [whole, node] = shortest.top();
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

  // Leaves out every corner that is not needed
  std::vector<double> rooms;
  for (const Vector2d& place : places) rooms.push_back(MeasureRoom(place));
  std::vector<Vector2d> way{places.front()};
  for (size_t i = 0; i + 1 < places.size();) {
    size_t next = places.size() - 1;
    for (; next > i + 1; --next) {
      const double room =
          *std::min_element(rooms.begin() + i, rooms.begin() + next + 1);
      if (IsFree(places[i], places[next], 0.95 * std::min(room, 1.0))) break;
    }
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
