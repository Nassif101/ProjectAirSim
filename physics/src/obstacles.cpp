// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "obstacles.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <tuple>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox3d;
using Eigen::Vector3d;

constexpr double kHuge = 50.0;     // m
constexpr double kFarthest = 1e9;  // m, nobody needs anything there
constexpr double kNowhere = 1e12;  // m
constexpr size_t kFew = 32;        // obstacles that need no tree

AlignedBox3d MoveBox(const AlignedBox3d& box, const Eigen::Affine3d& place) {
  AlignedBox3d moved;
  for (int i = 0; i < 8; ++i)
    moved.extend(place * box.corner(static_cast<AlignedBox3d::CornerType>(i)));
  return moved;
}

bool IsPossible(const AlignedBox3d& box) {
  return (box.min().array() > -kFarthest).all() &&
         (box.max().array() < kFarthest).all();
}

// Its smallest width when seen from above
double FindWidth(const ConvexShape& shape) {
  double width = std::numeric_limits<double>::infinity();
  for (const ConvexShape::Face& face : shape.faces) {
    for (int i = 0; i < face.count; ++i) {
      const int a = shape.corners[face.first + i];
      const int b = shape.corners[face.first + (i + 1) % face.count];
      const Vector3d edge = shape.points[b] - shape.points[a];
      const Vector3d across = Vector3d(-edge.y(), edge.x(), 0.0).normalized();
      if (across.isZero()) continue;
      width =
          std::min(width, shape.FindHighest(across) - shape.FindLowest(across));
    }
  }
  return (shape.faces.empty() ? 0.0 : width) + 2.0 * shape.radius;
}

// Is a place straight over or under a side?
bool IsOver(const Vector3d& place, const ConvexShape& shape,
            const ConvexShape::Face& side) {
  constexpr double kTolerance = 1e-6;  // m, so nothing falls between two sides
  for (int i = 0; i < side.count; ++i) {
    const auto& a = shape.points[shape.corners[side.first + i]];
    const auto& b =
        shape.points[shape.corners[side.first + (i + 1) % side.count]];
    const double beside = (b - a).cross(place - a).z();
    const double tolerance = kTolerance * (b - a).norm();
    if (side.normal.z() > 0.0 ? beside < -tolerance : beside > tolerance)
      return false;
  }
  return true;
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
ConvexShape TakePartNearby(const ConvexShape& shape, const AlignedBox3d& region,
                           double huge) {
  const AlignedBox3d box = shape.GetBox();
  if (box.sizes().maxCoeff() <= huge) return shape;
  const AlignedBox3d around(region.min() - region.sizes(),
                            region.max() + region.sizes());
  return around.contains(box) ? shape : CutShape(shape, around);
}

// Adds a triangle if it reaches into the region
void AddTriangle(int obstacle, bool is_ground, int part,
                 const std::array<Vector3d, 3>& corners,
                 const AlignedBox3d& region, double huge,
                 std::vector<ObstaclePiece>* found) {
  AlignedBox3d box(corners[0]);
  box.extend(corners[1]).extend(corners[2]);
  if (!region.intersects(box)) return;
  if (box.sizes().maxCoeff() <= huge) {
    found->emplace_back(obstacle, is_ground, part, corners);
    return;
  }
  auto shape = TakePartNearby(MakeTriangle(corners[0], corners[1], corners[2]),
                              region, huge);
  if (shape.points.empty()) return;
  found->emplace_back(obstacle, is_ground, std::move(shape));
  found->back().part = part;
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

ObstaclePiece::ObstaclePiece(int obstacle, bool is_ground, ConvexShape shape)
    : obstacle(obstacle),
      is_ground(is_ground),
      box(shape.GetBox()),
      shape_(std::move(shape)) {}

ObstaclePiece::ObstaclePiece(int obstacle, bool is_ground, int part,
                             const std::array<Vector3d, 3>& corners)
    : obstacle(obstacle),
      is_ground(is_ground),
      part(part),
      box(corners[0]),
      is_triangle_(true),
      corners_(corners) {
  box.extend(corners[1]).extend(corners[2]);
}

bool ObstaclePiece::operator==(const ObstaclePiece& other) const {
  if (obstacle != other.obstacle || part != other.part ||
      is_ground != other.is_ground || is_triangle_ != other.is_triangle_) {
    return false;
  }
  return is_triangle_ ? corners_ == other.corners_
                      : shape_.points == other.shape_.points;
}

const ConvexShape& ObstaclePiece::GetShape() const {
  if (shape_.points.empty())
    shape_ = MakeTriangle(corners_[0], corners_[1], corners_[2]);
  return shape_;
}

int Obstacles::Add(const std::string& name, const std::vector<Vector3d>& points,
                   double radius, const Eigen::Affine3d& place) {
  if (points.empty() || !AreFinite(points) || !(radius >= 0.0)) return -1;
  return Add(
      name,
      std::make_shared<const ConvexShape>(MakeConvexShape(points, radius)), 1.0,
      place);
}

int Obstacles::Add(const std::string& name,
                   std::shared_ptr<const ConvexShape> shape, double size,
                   const Eigen::Affine3d& place) {
  if (!(size > 0.0)) return -1;
  Obstacle obstacle;
  obstacle.name = name;
  obstacle.shape = std::move(shape);
  obstacle.size = size;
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
  Mesh mesh{points, triangles, all, BoxTree(boxes)};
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
  if (!SetPlace(place, &obstacle)) return -1;
  ++meshes_.at(mesh).users;
  return Insert(obstacle);
}

bool Obstacles::Move(int obstacle, const Eigen::Affine3d& place) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = obstacles_.find(obstacle);
  if (found == obstacles_.end() || !SetPlace(place, &found->second))
    return false;
  outside_.insert(obstacle);
  found->second.version = ++version_;
  return true;
}

bool Obstacles::SetPlace(const Eigen::Affine3d& place,
                         Obstacle* obstacle) const {
  if (!place.matrix().allFinite()) return false;
  AlignedBox3d box;
  bool is_ground = false;
  const auto mesh = meshes_.find(obstacle->mesh);
  if (mesh != meshes_.end()) {
    box = MoveBox(mesh->second.box, place);
  } else {
    if (obstacle->shape == nullptr || obstacle->shape->points.empty() ||
        !IsRotation(place.linear())) {
      return false;
    }
    ConvexShape moved;
    MoveShape(*obstacle->shape, place.linear(), place.translation(), &moved,
              obstacle->size);
    box = moved.GetBox();
    is_ground =
        box.sizes().head<2>().minCoeff() > kHuge && FindWidth(moved) > kHuge;
  }
  if (!IsPossible(box)) return false;
  obstacle->place = place;
  obstacle->box = box;
  obstacle->is_ground = is_ground;
  return true;
}

int Obstacles::AddHeightField(const std::string& name, HeightField field) {
  if (field.count_x < 2 || field.count_y < 2) return -1;
  const int64_t cells = int64_t{field.count_x - 1} * (field.count_y - 1);
  const int64_t heights = int64_t{field.count_x} * field.count_y;
  if (2 * cells > std::numeric_limits<int>::max() ||
      static_cast<int64_t>(field.depths.size()) != heights ||
      (!field.holes.empty() &&
       static_cast<int64_t>(field.holes.size()) != cells) ||
      !(field.step.array() > 0.0).all()) {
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
  if (!IsPossible(obstacle.box)) return -1;
  obstacle.is_ground = true;
  obstacle.field = std::make_shared<const HeightField>(std::move(field));
  std::lock_guard<std::mutex> lock(mutex_);
  return Insert(obstacle);
}

int Obstacles::Insert(const Obstacle& obstacle) {
  const auto place = obstacles_.emplace(next_number_, obstacle).first;
  outside_.insert(next_number_);
  place->second.version = ++version_;
  return next_number_++;
}

Eigen::Affine3d MovingObstacle::GetPlace(double part) const {
  if (part <= 0.0) return start;
  if (part >= 1.0) return end;
  Eigen::Affine3d place;
  place.linear() = Eigen::Quaterniond(start.linear())
                       .slerp(part, Eigen::Quaterniond(end.linear()))
                       .toRotationMatrix();
  place.translation() =
      (1.0 - part) * start.translation() + part * end.translation();
  return place;
}

int Obstacles::AddMoving(const std::string& name,
                         std::vector<ConvexShape> shapes) {
  MovingObstacle obstacle;
  for (const ConvexShape& shape : shapes) {
    if (shape.points.empty() || !AreFinite(shape.points)) return -1;
    obstacle.reach = std::max(obstacle.reach, shape.GetReach());
  }
  if (shapes.empty()) return -1;

  std::lock_guard<std::mutex> lock(mutex_);
  obstacle.number = next_number_++;
  obstacle.name = name;
  obstacle.shapes = std::move(shapes);
  obstacle.start.translation().setConstant(kNowhere);
  obstacle.end = obstacle.start;
  moving_.emplace(obstacle.number, std::move(obstacle));
  return next_number_ - 1;
}

bool Obstacles::SetMotion(int obstacle, const Eigen::Affine3d& start,
                          const Eigen::Affine3d& end) {
  for (const auto* place : {&start, &end}) {
    if (!place->matrix().allFinite() || !IsRotation(place->linear()))
      return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = moving_.find(obstacle);
  if (found == moving_.end()) return false;
  found->second.start = start;
  found->second.end = end;
  return true;
}

bool Obstacles::IsMoving(int obstacle) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return moving_.count(obstacle) > 0;
}

std::vector<MovingObstacle> Obstacles::FindMoving(
    const AlignedBox3d& region) const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<MovingObstacle> found;
  for (const auto& [number, obstacle] : moving_) {
    AlignedBox3d box(obstacle.start.translation());
    box.extend(obstacle.end.translation());
    box.min().array() -= obstacle.reach;
    box.max().array() += obstacle.reach;
    if (region.intersects(box)) found.push_back(obstacle);
  }
  return found;
}

void Obstacles::Remove(int obstacle) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (moving_.erase(obstacle) > 0) return;
  const auto found = obstacles_.find(obstacle);
  if (found == obstacles_.end()) return;
  const int mesh = found->second.mesh;
  obstacles_.erase(found);
  outside_.erase(obstacle);
  ++version_;
  const auto used = meshes_.find(mesh);
  if (used != meshes_.end() && --used->second.users == 0) meshes_.erase(used);
}

void Obstacles::Clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  obstacles_.clear();
  outside_.clear();
  meshes_.clear();
  moving_.clear();
  ++version_;
}

bool Obstacles::IsEmpty() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return obstacles_.empty() && moving_.empty();
}

std::string Obstacles::GetName(int obstacle) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto moving = moving_.find(obstacle);
  if (moving != moving_.end()) return moving->second.name;
  const auto found = obstacles_.find(obstacle);
  return found == obstacles_.end() ? "" : found->second.name;
}

bool Obstacles::SetReflectivity(int obstacle, float reflectivity) {
  if (!(reflectivity >= 0.0f && reflectivity <= 1.0f)) return false;
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = obstacles_.find(obstacle);
  if (found == obstacles_.end()) return false;
  found->second.reflectivity = reflectivity;
  found->second.version = ++version_;
  return true;
}

Obstacles::Changes Obstacles::GetChanges(int version) const {
  std::lock_guard<std::mutex> lock(mutex_);
  Changes changes;
  changes.version = version_;
  for (const auto& [number, obstacle] : obstacles_) {
    changes.numbers.push_back(number);
    if (obstacle.version <= version) continue;
    changes.views.push_back({number, obstacle.name, obstacle.reflectivity,
                             obstacle.shape, obstacle.field, obstacle.mesh,
                             obstacle.size, obstacle.place, obstacle.box});
  }
  return changes;
}

bool Obstacles::GetMesh(int mesh, std::vector<Vector3d>* points,
                        std::vector<int>* triangles) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = meshes_.find(mesh);
  if (found == meshes_.end()) return false;
  *points = found->second.points;
  *triangles = found->second.triangles;
  return true;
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
  return FindPieces(region, kHuge);
}

std::vector<ObstaclePiece> Obstacles::FindPieces(const AlignedBox3d& region,
                                                 double huge) const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<ObstaclePiece> found;
  for (int number : FindNumbers(region)) {
    const Obstacle& obstacle = obstacles_.at(number);
    if (obstacle.mesh >= 0) {
      FindTriangles(number, obstacle, region, huge, &found);
    } else if (obstacle.field != nullptr) {
      FindTrianglesOfField(number, obstacle, region, huge, &found);
    } else {
      ConvexShape shape;
      MoveShape(*obstacle.shape, obstacle.place.linear(),
                obstacle.place.translation(), &shape, obstacle.size);
      shape = TakePartNearby(shape, region, huge);
      if (!shape.points.empty())
        found.emplace_back(number, obstacle.is_ground, std::move(shape));
    }
  }
  return found;
}

bool Obstacles::FindGround(const Vector3d& place, Ground* ground) const {
  constexpr double kDeepest = 1e5;  // m, higher than airplanes fly
  constexpr double kNear = 1e-7;    // m, as good as there
  constexpr double kSteepest = 1e-6;
  constexpr int kMostSteps = 100;
  const Vector3d down = Vector3d::UnitZ();
  const Vector3d around(0.001, 0.001, 0.0);
  const auto pieces = FindPieces(
      AlignedBox3d(place - around, place + around + kDeepest * down), INFINITY);

  ground->depth = kDeepest;
  for (const auto& piece : pieces) {
    const ConvexShape& shape = piece.GetShape();
    if (shape.radius == 0.0) {
      for (const auto& side : shape.faces) {
        const Vector3d& corner = shape.points[shape.corners[side.first]];
        const double flatness = -side.normal.dot(down);
        const double depth = side.normal.dot(place - corner) / flatness;
        if (flatness > kSteepest && depth > -kNear && depth < ground->depth &&
            IsOver(place, shape, side)) {
          *ground = {std::max(depth, 0.0), side.normal};
        }
      }
      continue;
    }

    // Goes down as far as it cannot get into the obstacle, again and again
    ConvexShape falling;
    falling.points.push_back(place);
    Vector3d normal = -down;
    for (int i = 0; i < kMostSteps; ++i) {
      const double depth = falling.points[0].z() - place.z();
      if (depth >= ground->depth) break;
      Separation apart;
      const bool is_outside = FindSeparation(falling, shape, normal, &apart) &&
                              apart.gap > shape.radius;
      if (!is_outside && i == 0) break;
      const double gap = is_outside ? apart.gap - shape.radius : 0.0;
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
                              const AlignedBox3d& region, double huge,
                              std::vector<ObstaclePiece>* found) const {
  const Mesh& mesh = meshes_.at(obstacle.mesh);
  const Vector3d margin = Vector3d::Constant(0.001);
  const AlignedBox3d part_of_region = region.intersection(
      AlignedBox3d(obstacle.box.min() - margin, obstacle.box.max() + margin));

  // This part, seen from the mesh. Without a thickness the mesh has no inside,
  // so then this looks at all triangles.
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
      own_region.extend(turn_back * (part_of_region.corner(corner) -
                                     obstacle.place.translation()));
    }
  }

  for (int part : mesh.tree.Find(own_region)) {
    std::array<Vector3d, 3> corners;
    for (int i = 0; i < 3; ++i)
      corners[i] = obstacle.place * mesh.points[mesh.triangles[3 * part + i]];
    AddTriangle(number, false, part, corners, region, huge, found);
  }
}

void Obstacles::FindTrianglesOfField(int number, const Obstacle& obstacle,
                                     const AlignedBox3d& region, double huge,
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
      for (int half : {0, 1}) {
        AddTriangle(number, true, 2 * cell + half,
                    {corners[0], corners[1 + half], corners[2 + half]}, region,
                    huge, found);
      }
    }
  }
}

}  // namespace projectairsim
}  // namespace microsoft
