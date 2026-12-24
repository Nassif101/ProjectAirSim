// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "obstacles.hpp"

#include <algorithm>
#include <cmath>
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

bool Obstacles::IsEmpty() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return obstacles_.empty();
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
    } else {
      auto shape = TakePartNearby(obstacle.shape, region);
      const bool is_ground = obstacle.box.sizes().head<2>().minCoeff() > kHuge;
      if (!shape.points.empty())
        found.push_back({number, 0, std::move(shape), is_ground});
    }
  }
  return found;
}

bool Obstacles::FindGround(const Vector3d& place, Ground* ground) const {
  constexpr double kDeepest = 1e5;  // m, higher than airplanes fly
  constexpr double kNear = 1e-7;    // m, as good as there
  constexpr int kMostSteps = 100;
  const Vector3d down = Vector3d::UnitZ();
  const Vector3d around(1.0, 1.0, 0.0);
  const auto pieces =
      Find(AlignedBox3d(place - around, place + around + kDeepest * down));

  ground->depth = kDeepest;
  for (const auto& piece : pieces) {
    // Goes down as far as it cannot get into the obstacle, again and again
    ConvexShape falling;
    falling.points.push_back(place);
    Vector3d normal = -down;
    for (int i = 0; i < kMostSteps; ++i) {
      const double depth = falling.points[0].z() - place.z();
      if (depth >= ground->depth) break;
      Separation apart;
      const bool is_outside =
          FindSeparation(falling, piece.shape, normal, &apart) &&
          apart.gap > piece.shape.radius;
      if (!is_outside && i == 0) break;
      const double gap = is_outside ? apart.gap - piece.shape.radius : 0.0;
      if (is_outside) normal = apart.normal;
      if (gap < kNear) {
        *ground = {depth, normal};
        break;
      }
      const double speed = -normal.dot(down);
      if (speed <= 0.0) break;
      falling.points[0] += gap / speed * down;
    }
  }
  return ground->depth < kDeepest;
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

}  // namespace projectairsim
}  // namespace microsoft
