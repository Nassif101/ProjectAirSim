// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "obstacles.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox3d;
using Eigen::Vector3d;

constexpr double kHuge = 50.0;  // m

AlignedBox3d FindBox(const ConvexShape& shape) {
  AlignedBox3d box;
  for (const Vector3d& point : shape.points) box.extend(point);
  const Vector3d radius = Vector3d::Constant(shape.radius);
  return AlignedBox3d(box.min() - radius, box.max() + radius);
}

bool AreFinite(const std::vector<Vector3d>& points) {
  return std::all_of(points.begin(), points.end(),
                     [](const Vector3d& point) { return point.allFinite(); });
}

// The corners of huge obstacles are so far away that contacts would lose the
// digits that they need
ConvexShape TakePartNearby(const ConvexShape& shape,
                           const AlignedBox3d& region) {
  const AlignedBox3d box = FindBox(shape);
  if (box.sizes().maxCoeff() <= kHuge) return shape;
  const AlignedBox3d around(region.min() - region.sizes(),
                            region.max() + region.sizes());
  return around.contains(box) ? shape : CutShape(shape, around);
}

Eigen::Vector2d GetPlace(const HeightField& field, int x, int y) {
  return field.place + Eigen::Vector2d(x, y).cwiseProduct(field.step);
}

// Which of the `count` cells in a direction could reach from `low` to `high`.
// Takes one more on each side, so that rounding loses none.
std::pair<int, int> FindCells(double low, double high, double step, int count) {
  const double last = count - 1.0;
  return {static_cast<int>(std::max(0.0, std::min(last, low / step - 1.0))),
          static_cast<int>(std::max(0.0, std::min(last, high / step + 1.0)))};
}

}  // namespace

int Obstacles::Add(const std::string& name, const std::vector<Vector3d>& points,
                   double radius) {
  if (points.empty() || !AreFinite(points) || !(radius >= 0.0)) return -1;
  Obstacle obstacle;
  obstacle.name = name;
  obstacle.shape = MakeConvexShape(points, radius);
  obstacle.box = FindBox(obstacle.shape);
  std::lock_guard<std::mutex> lock(mutex_);
  return Insert(obstacle);
}

int Obstacles::AddMesh(const std::vector<Vector3d>& points,
                       const std::vector<int>& triangles) {
  const bool has_all_points =
      std::all_of(triangles.begin(), triangles.end(), [&](int point) {
        return point >= 0 && point < static_cast<int>(points.size());
      });
  if (triangles.empty() || triangles.size() % 3 != 0 || !has_all_points ||
      !AreFinite(points)) {
    return -1;
  }
  std::vector<AlignedBox3d> boxes(triangles.size() / 3);
  for (size_t i = 0; i < triangles.size(); ++i)
    boxes[i / 3].extend(points[triangles[i]]);
  auto mesh =
      std::make_shared<const Mesh>(Mesh{points, triangles, BoxTree(boxes)});
  std::lock_guard<std::mutex> lock(mutex_);
  meshes_.emplace(next_number_, std::move(mesh));
  return next_number_++;
}

int Obstacles::Place(const std::string& name, int mesh,
                     const Eigen::Affine3d& place) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = meshes_.find(mesh);
  if (found == meshes_.end() || !place.matrix().allFinite()) return -1;
  Obstacle obstacle;
  obstacle.name = name;
  obstacle.mesh = mesh;
  obstacle.place = place;
  for (int point : found->second->triangles)
    obstacle.box.extend(place * found->second->points[point]);
  return Insert(obstacle);
}

int Obstacles::AddHeightField(const std::string& name, HeightField field) {
  if (field.count_x < 2 || field.count_y < 2) return -1;
  const int64_t cells = int64_t{field.count_x - 1} * (field.count_y - 1);
  const int64_t heights = int64_t{field.count_x} * field.count_y;
  const Eigen::Vector2d end = GetPlace(field, field.count_x, field.count_y);
  if (2 * cells > std::numeric_limits<int>::max() ||
      static_cast<int64_t>(field.depths.size()) != heights ||
      (!field.holes.empty() &&
       static_cast<int64_t>(field.holes.size()) != cells) ||
      !(field.step.array() > 0.0).all() || !field.place.allFinite() ||
      !end.allFinite()) {
    return -1;
  }
  float highest = std::numeric_limits<float>::infinity(), lowest = -highest;
  for (float depth : field.depths) {
    if (std::isinf(depth)) return -1;
    if (depth < highest) highest = depth;
    if (depth > lowest) lowest = depth;
  }
  if (highest > lowest) highest = lowest = 0.0f;  // there are only holes

  Obstacle obstacle;
  obstacle.name = name;
  obstacle.box.min() << field.place, highest;
  obstacle.box.max() << GetPlace(field, field.count_x - 1, field.count_y - 1),
      lowest;
  obstacle.field = std::make_shared<const HeightField>(std::move(field));
  std::lock_guard<std::mutex> lock(mutex_);
  return Insert(obstacle);
}

int Obstacles::Insert(const Obstacle& obstacle) {
  obstacles_.emplace(next_number_, obstacle);
  ++version_;
  return next_number_++;
}

void Obstacles::Remove(int obstacle) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = obstacles_.find(obstacle);
  if (found == obstacles_.end()) return;
  const int mesh = found->second.mesh;
  obstacles_.erase(found);
  ++version_;
  const bool is_used =
      std::any_of(obstacles_.begin(), obstacles_.end(),
                  [&](const auto& other) { return other.second.mesh == mesh; });
  if (!is_used) meshes_.erase(mesh);
}

void Obstacles::Clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  obstacles_.clear();
  meshes_.clear();
  ++version_;
}

std::string Obstacles::GetName(int obstacle) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = obstacles_.find(obstacle);
  return found == obstacles_.end() ? "" : found->second.name;
}

std::vector<ObstaclePiece> Obstacles::Find(const AlignedBox3d& region) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (tree_version_ != version_) {
    std::vector<AlignedBox3d> boxes;
    tree_numbers_.clear();
    for (const auto& [number, obstacle] : obstacles_) {
      tree_numbers_.push_back(number);
      boxes.push_back(obstacle.box);
    }
    tree_ = BoxTree(boxes);
    tree_version_ = version_;
  }

  std::vector<ObstaclePiece> found;
  for (int i : tree_.Find(region)) {
    const int number = tree_numbers_[i];
    const Obstacle& obstacle = obstacles_.at(number);
    if (obstacle.mesh >= 0) {
      FindTriangles(number, obstacle, region, &found);
    } else if (obstacle.field != nullptr) {
      FindTrianglesOfField(number, obstacle, region, &found);
    } else {
      auto shape = TakePartNearby(obstacle.shape, region);
      const bool is_ground = obstacle.box.sizes().head<2>().minCoeff() > kHuge;
      if (!shape.points.empty())
        found.push_back({number, 0, std::move(shape), is_ground});
    }
  }
  return found;
}

void Obstacles::FindTriangles(int number, const Obstacle& obstacle,
                              const AlignedBox3d& region,
                              std::vector<ObstaclePiece>* found) const {
  const Mesh& mesh = *meshes_.at(obstacle.mesh);

  // The region, seen from the mesh. Without a thickness it has no inside, so
  // then this looks at all triangles.
  AlignedBox3d own_region(Vector3d::Constant(-INFINITY),
                          Vector3d::Constant(INFINITY));
  Eigen::Matrix3d turn_back;
  bool has_thickness = false;
  obstacle.place.linear().computeInverseWithCheck(
      turn_back, has_thickness,
      1e-9 * std::pow(obstacle.place.linear().norm(), 3));
  if (has_thickness) {
    own_region.setEmpty();
    for (int i = 0; i < 8; ++i) {
      const auto corner = static_cast<AlignedBox3d::CornerType>(i);
      own_region.extend(turn_back *
                        (region.corner(corner) - obstacle.place.translation()));
    }
  }

  for (int part : mesh.tree.Find(own_region)) {
    Vector3d corners[3];
    AlignedBox3d box;
    for (int i = 0; i < 3; ++i) {
      corners[i] = obstacle.place * mesh.points[mesh.triangles[3 * part + i]];
      box.extend(corners[i]);
    }
    if (!region.intersects(box)) continue;
    auto shape = TakePartNearby(
        MakeTriangle(corners[0], corners[1], corners[2]), region);
    if (!shape.points.empty())
      found->push_back({number, part, std::move(shape), false});
  }
}

void Obstacles::FindTrianglesOfField(int number, const Obstacle& obstacle,
                                     const AlignedBox3d& region,
                                     std::vector<ObstaclePiece>* found) const {
  const HeightField& field = *obstacle.field;
  const Eigen::Vector2d low = region.min().head<2>() - field.place;
  const Eigen::Vector2d high = region.max().head<2>() - field.place;
  const int cells_x = field.count_x - 1, cells_y = field.count_y - 1;
  const auto [first_x, last_x] =
      FindCells(low.x(), high.x(), field.step.x(), cells_x);
  const auto [first_y, last_y] =
      FindCells(low.y(), high.y(), field.step.y(), cells_y);
  for (int x = first_x; x <= last_x; ++x) {
    for (int y = first_y; y <= last_y; ++y) {
      const int cell = x * cells_y + y;
      if (!field.holes.empty() && field.holes[cell]) continue;
      Vector3d corners[4];  // in a circle around the cell
      for (int i = 0; i < 4; ++i) {
        const int corner_x = x + i / 2, corner_y = y + (i == 1 || i == 2);
        const size_t height =
            static_cast<size_t>(corner_x) * field.count_y + corner_y;
        corners[i] << GetPlace(field, corner_x, corner_y), field.depths[height];
      }
      if (std::isnan(corners[0].z() + corners[1].z() + corners[2].z() +
                     corners[3].z())) {
        continue;
      }
      for (int half = 0; half < 2; ++half) {
        const Vector3d &a = corners[0], &b = corners[1 + half],
                       &c = corners[2 + half];
        AlignedBox3d box(a);
        box.extend(b).extend(c);
        if (!region.intersects(box)) continue;
        auto shape = TakePartNearby(MakeTriangle(a, b, c), region);
        if (!shape.points.empty()) {
          found->push_back({number, 2 * cell + half, std::move(shape), true});
        }
      }
    }
  }
}

}  // namespace projectairsim
}  // namespace microsoft
