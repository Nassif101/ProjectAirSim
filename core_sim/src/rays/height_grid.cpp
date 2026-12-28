// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/rays/height_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox3f;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::Vector3f;

constexpr int kBlock = 16;  // cells in both directions
constexpr double kNever = std::numeric_limits<double>::infinity();

// What is no deeper than that below the surface is still above it. So no ray
// gets lost between two cells because of rounding errors.
constexpr double kAlmost = 1e-7;  // m

}  // namespace

HeightGrid::HeightGrid(const Vector2d& place, const Vector2d& step, int count_x,
                       int count_y, Depths depths, Holes holes)
    : place_(place),
      step_(step),
      count_x_(count_x),
      count_y_(count_y),
      depths_(std::move(depths)),
      holes_(std::move(holes)) {
  std::vector<AlignedBox3f> boxes;
  std::vector<Eigen::Vector2i> blocks;
  for (int x = 0; x + 1 < count_x_; x += kBlock) {
    for (int y = 0; y + 1 < count_y_; y += kBlock) {
      const int end_x = std::min(x + kBlock, count_x_ - 1);
      const int end_y = std::min(y + kBlock, count_y_ - 1);
      float highest = std::numeric_limits<float>::infinity();
      float lowest = -highest;
      for (int i = x; i < end_x; ++i) {
        for (int k = y; k < end_y; ++k) {
          if (IsHole(i, k)) continue;
          for (float depth : {GetDepth(i, k), GetDepth(i + 1, k),
                              GetDepth(i, k + 1), GetDepth(i + 1, k + 1)}) {
            highest = std::min(highest, depth);
            lowest = std::max(lowest, depth);
          }
        }
      }
      if (highest > lowest) continue;  // nothing but holes
      // A bit larger, because the tree rounds
      const float more = 1e-3f + 1e-5f * std::max(-highest, lowest);
      const float aside = 1e-5f * std::max(count_x_, count_y_);
      boxes.emplace_back(Vector3f(x - aside, y - aside, highest - more),
                         Vector3f(end_x + aside, end_y + aside, lowest + more));
      blocks.emplace_back(x, y);
    }
  }
  std::vector<int> order;
  tree_ = RayTree(boxes, &order);
  for (int i : order) blocks_.push_back(blocks[i]);
}

bool HeightGrid::IsHole(int x, int y) const {
  if (holes_ != nullptr && !holes_->empty() &&
      (*holes_)[x * (count_y_ - 1) + y])
    return true;
  return !std::isfinite(GetDepth(x, y) + GetDepth(x + 1, y) +
                        GetDepth(x, y + 1) + GetDepth(x + 1, y + 1));
}

bool HeightGrid::Find(const Vector3d& from, const Vector3d& direction,
                      double* distance, Vector3f* normal) const {
  // In cells from the first height. A ray still needs the same time to get
  // somewhere, so its distances stay the same.
  const Vector3d stretch(1.0 / step_.x(), 1.0 / step_.y(), 1.0);
  const Vector3d start =
      (from - Vector3d(place_.x(), place_.y(), 0.0)).cwiseProduct(stretch);
  const Vector3d way = direction.cwiseProduct(stretch);
  bool is_found = false;
  Vector2d slope;
  constexpr double kMore = 1.0 + 1e-6;  // because the tree rounds
  tree_.Follow(start.cast<float>(), way.cast<float>(),
               static_cast<float>(kMore * *distance),
               [&](int first, int end, float* farthest) {
                 for (int block = first; block < end; ++block) {
                   if (!Follow(block, start, way, distance, &slope)) continue;
                   is_found = true;
                   *farthest = static_cast<float>(kMore * *distance);
                 }
               });
  if (is_found) {
    *normal = Vector3f(static_cast<float>(slope.x() / step_.x()),
                       static_cast<float>(slope.y() / step_.y()), -1.0f)
                  .normalized();
  }
  return is_found;
}

bool HeightGrid::Follow(int block, const Vector3d& from,
                        const Vector3d& direction, double* distance,
                        Vector2d* slope) const {
  // From when to when it is over the block
  const Eigen::Vector2i low = blocks_[block];
  const Eigen::Vector2i high(std::min(low.x() + kBlock, count_x_ - 1),
                             std::min(low.y() + kBlock, count_y_ - 1));
  double begin = 0.0, end = *distance;
  for (int axis = 0; axis < 2; ++axis) {
    if (direction[axis] == 0.0) {
      if (from[axis] < low[axis] || from[axis] > high[axis]) return false;
      continue;
    }
    const double a = (low[axis] - from[axis]) / direction[axis];
    const double b = (high[axis] - from[axis]) / direction[axis];
    begin = std::max(begin, std::min(a, b));
    end = std::min(end, std::max(a, b));
  }
  if (begin > end) return false;

  Eigen::Vector2i cell;
  for (int axis = 0; axis < 2; ++axis) {
    const double place = from[axis] + begin * direction[axis];
    cell[axis] = std::clamp(static_cast<int>(std::floor(place)), low[axis],
                            high[axis] - 1);
  }
  while (true) {
    // When it leaves the cell
    double leaves[2];
    for (int axis = 0; axis < 2; ++axis) {
      const double way = direction[axis];
      const int edge = cell[axis] + (way > 0.0 ? 1 : 0);
      leaves[axis] = way == 0.0 ? kNever : (edge - from[axis]) / way;
    }
    const int next_axis = leaves[0] < leaves[1] ? 0 : 1;
    const double leave = std::clamp(leaves[next_axis], begin, end);

    if (!IsHole(cell.x(), cell.y())) {
      const double depth = GetDepth(cell.x(), cell.y());
      const double right = GetDepth(cell.x() + 1, cell.y());
      const double up = GetDepth(cell.x(), cell.y() + 1);
      const double last = GetDepth(cell.x() + 1, cell.y() + 1);
      // Each of the two triangles is a plane
      const Vector2d slopes[] = {{right - depth, last - right},
                                 {last - up, up - depth}};
      const auto get_place = [&](double time) {
        return Vector2d(from.x() + time * direction.x() - cell.x(),
                        from.y() + time * direction.y() - cell.y());
      };
      const auto get_side = [&](double time) {
        const Vector2d place = get_place(time);
        return place.x() - place.y();
      };
      // Where it gets from one to the other
      const double side = get_side(begin), last_side = get_side(leave);
      double times[] = {begin, leave, leave};
      int triangles[] = {side + last_side >= 0.0 ? 0 : 1, 0};
      int count = 1;
      if (side * last_side < 0.0) {
        times[1] = begin + (leave - begin) * side / (side - last_side);
        triangles[0] = side > 0.0 ? 0 : 1;
        triangles[1] = 1 - triangles[0];
        count = 2;
      }
      for (int i = 0; i < count; ++i) {
        const Vector2d& plane = slopes[triangles[i]];
        const auto get_way_below = [&](double time) {
          return from.z() + time * direction.z() - depth -
                 plane.dot(get_place(time));
        };
        const double before = get_way_below(times[i]);
        const double after = get_way_below(times[i + 1]);
        if (before > kAlmost || after <= 0.0 || after <= before) continue;
        const double part = std::clamp(before / (before - after), 0.0, 1.0);
        const double found = times[i] + part * (times[i + 1] - times[i]);
        *distance = found;
        *slope = plane;
        return true;
      }
    }

    if (leaves[next_axis] >= end) return false;
    begin = leave;
    cell[next_axis] += direction[next_axis] > 0.0 ? 1 : -1;
    if (cell[next_axis] < low[next_axis] || cell[next_axis] >= high[next_axis])
      return false;
  }
}

}  // namespace projectairsim
}  // namespace microsoft
