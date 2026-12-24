// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "obstacles.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox3d;
using Eigen::Vector3d;

constexpr double kHuge = 50.0;  // m
constexpr size_t kFew = 32;     // obstacles that need no tree

AlignedBox3d FindBox(const ConvexShape& shape) {
  AlignedBox3d box;
  for (const Vector3d& point : shape.points) box.extend(point);
  const Vector3d radius = Vector3d::Constant(shape.radius);
  return AlignedBox3d(box.min() - radius, box.max() + radius);
}

AlignedBox3d MoveBox(const AlignedBox3d& box, const Eigen::Affine3d& place) {
  AlignedBox3d moved;
  for (int i = 0; i < 8; ++i)
    moved.extend(place * box.corner(static_cast<AlignedBox3d::CornerType>(i)));
  return moved;
}

bool AreFinite(const std::vector<Vector3d>& points) {
  return std::all_of(points.begin(), points.end(),
                     [](const Vector3d& point) { return point.allFinite(); });
}

bool IsRotation(const Eigen::Matrix3d& matrix) {
  return matrix.isUnitary(1e-3) && matrix.determinant() > 0.0;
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
                   double radius, const Eigen::Affine3d& place) {
  if (points.empty() || !AreFinite(points) || !(radius >= 0.0)) return -1;
  Obstacle obstacle;
  obstacle.name = name;
  obstacle.shape = MakeConvexShape(points, radius);
  std::lock_guard<std::mutex> lock(mutex_);
  return SetPlace(place, &obstacle) ? Insert(obstacle) : -1;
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
  AlignedBox3d all;
  std::vector<AlignedBox3d> boxes(triangles.size() / 3);
  for (size_t i = 0; i < triangles.size(); ++i) {
    all.extend(points[triangles[i]]);
    boxes[i / 3].extend(points[triangles[i]]);
  }
  auto mesh = std::make_shared<const Mesh>(
      Mesh{points, triangles, all, BoxTree(boxes)});
  std::lock_guard<std::mutex> lock(mutex_);
  meshes_.emplace(next_number_, std::move(mesh));
  return next_number_++;
}

int Obstacles::Place(const std::string& name, int mesh,
                     const Eigen::Affine3d& place) {
  std::lock_guard<std::mutex> lock(mutex_);
  Obstacle obstacle;
  obstacle.name = name;
  obstacle.mesh = mesh;
  return SetPlace(place, &obstacle) ? Insert(obstacle) : -1;
}

bool Obstacles::Move(int obstacle, const Eigen::Affine3d& place) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = obstacles_.find(obstacle);
  if (found == obstacles_.end() || !SetPlace(place, &found->second))
    return false;
  outside_.insert(obstacle);
  ++version_;
  return true;
}

bool Obstacles::SetPlace(const Eigen::Affine3d& place,
                         Obstacle* obstacle) const {
  if (!place.matrix().allFinite()) return false;
  const auto mesh = meshes_.find(obstacle->mesh);
  if (mesh != meshes_.end()) {
    obstacle->box = MoveBox(mesh->second->box, place);
  } else {
    if (obstacle->shape.points.empty() || !IsRotation(place.linear()))
      return false;
    ConvexShape moved;
    MoveShape(obstacle->shape, place.linear(), place.translation(), &moved);
    obstacle->box = FindBox(moved);
  }
  obstacle->place = place;
  return true;
}

int Obstacles::Insert(const Obstacle& obstacle) {
  obstacles_.emplace(next_number_, obstacle);
  outside_.insert(next_number_);
  ++version_;
  return next_number_++;
}

void Obstacles::Remove(int obstacle) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = obstacles_.find(obstacle);
  if (found == obstacles_.end()) return;
  const int mesh = found->second.mesh;
  obstacles_.erase(found);
  outside_.erase(obstacle);
  ++version_;
  const bool is_used =
      std::any_of(obstacles_.begin(), obstacles_.end(),
                  [&](const auto& other) { return other.second.mesh == mesh; });
  if (!is_used) meshes_.erase(mesh);
}

void Obstacles::Clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  obstacles_.clear();
  outside_.clear();
  meshes_.clear();
  ++version_;
}

std::string Obstacles::GetName(int obstacle) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = obstacles_.find(obstacle);
  return found == obstacles_.end() ? "" : found->second.name;
}

// The numbers do not decide because they depend on when the world has added
// something. That can be another moment in every run.
bool Obstacles::IsBefore(int a, int b) const {
  const auto get_key = [this](const int& number) {
    const Obstacle& obstacle = obstacles_.at(number);
    const Vector3d &low = obstacle.box.min(), &high = obstacle.box.max();
    return std::tie(low.x(), low.y(), low.z(), high.x(), high.y(), high.z(),
                    obstacle.name, number);
  };
  return get_key(a) < get_key(b);
}

std::vector<int> Obstacles::FindNumbers(const AlignedBox3d& region) const {
  if (outside_.size() > kFew + obstacles_.size() / 16) {
    std::vector<AlignedBox3d> boxes;
    tree_numbers_.clear();
    for (const auto& [number, obstacle] : obstacles_) {
      tree_numbers_.push_back(number);
      boxes.push_back(obstacle.box);
    }
    tree_ = BoxTree(boxes);
    outside_.clear();
  }

  std::vector<int> numbers;
  for (int i : tree_.Find(region)) {
    const int number = tree_numbers_[i];
    if (obstacles_.count(number) > 0 && outside_.count(number) == 0)
      numbers.push_back(number);
  }
  for (int number : outside_)
    if (region.intersects(obstacles_.at(number).box)) numbers.push_back(number);
  std::sort(numbers.begin(), numbers.end(),
            [this](int a, int b) { return IsBefore(a, b); });
  return numbers;
}

std::vector<ObstaclePiece> Obstacles::Find(const AlignedBox3d& region) const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<ObstaclePiece> found;
  for (int number : FindNumbers(region)) {
    const Obstacle& obstacle = obstacles_.at(number);
    if (obstacle.mesh >= 0) {
      FindTriangles(number, obstacle, region, &found);
    } else {
      ConvexShape shape;
      MoveShape(obstacle.shape, obstacle.place.linear(),
                obstacle.place.translation(), &shape);
      shape = TakePartNearby(shape, region);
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

}  // namespace projectairsim
}  // namespace microsoft
