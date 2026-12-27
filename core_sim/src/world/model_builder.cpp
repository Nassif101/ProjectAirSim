// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "model_builder.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <utility>

#include "core_sim/math_utils.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;

// Which way is right and up on a side for somebody who looks at it from outside
struct Directions {
  Vector3d right, up;
};

Directions GetDirections(const Vector3d& normal) {
  Vector3d right = kUpwards.cross(normal);
  if (right.norm() < 0.05) right = kEast;  // floors and ceilings
  right.normalize();
  return {right, normal.cross(right)};
}

// The corners of a box, first the four at the bottom
std::vector<Vector3d> GetCorners(const Vector3d& center, const Vector3d& size) {
  std::vector<Vector3d> corners;
  for (double z : {0.5, -0.5}) {
    for (const Vector2d& xy : {Vector2d(-0.5, -0.5), Vector2d(-0.5, 0.5),
                               Vector2d(0.5, 0.5), Vector2d(0.5, -0.5)}) {
      corners.push_back(center +
                        size.cwiseProduct(Vector3d(xy.x(), xy.y(), z)));
    }
  }
  return corners;
}

}  // namespace

Vector3d GetHeading(double angle) {
  return Vector3d(std::cos(angle), std::sin(angle), 0.0);
}

Vector3d GetAcross(const Vector3d& direction) {
  const Vector3d across = direction.cross(kUpwards);
  return (across.norm() > 1e-3 * direction.norm() ? across : kEast)
      .normalized();
}

ModelBuilder::ModelBuilder(const std::string& name) {
  model_.name = name;
  SetLook(0);
}

void ModelBuilder::SetLook(int look) {
  look_ = look;
  if (static_cast<int>(model_.looks.size()) <= look)
    model_.looks.resize(look + 1);
}

int ModelBuilder::AddPart(const WorldPart& part) {
  model_.parts.push_back(part);
  part_ = static_cast<int>(model_.parts.size()) - 1;
  return part_;
}

WorldMesh& ModelBuilder::GetMesh(const std::string& material) {
  auto& meshes = part_ < 0 ? model_.looks[look_] : model_.parts[part_].look;
  const auto found = std::find_if(
      meshes.begin(), meshes.end(),
      [&](const WorldMesh& mesh) { return mesh.material == material; });
  if (found != meshes.end()) return *found;
  meshes.emplace_back();
  meshes.back().material = material;
  return meshes.back();
}

void ModelBuilder::AddTriangles(const std::vector<Vector3d>& points,
                                const std::vector<Vector3d>& normals,
                                const std::vector<Vector2d>& picture_places,
                                const std::vector<int>& triangles,
                                const std::string& material) {
  WorldMesh& mesh = GetMesh(material);
  const int first = static_cast<int>(mesh.points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    mesh.points.push_back((place_ * points[i]).cast<float>());
    mesh.normals.push_back(
        (place_.linear() * normals[i]).normalized().cast<float>());
    mesh.picture_places.push_back(picture_places[i].cast<float>());
  }
  for (int point : triangles) mesh.triangles.push_back(first + point);
}

void ModelBuilder::AddPieces(const std::vector<Vector3d>& corners,
                             std::vector<Vector3d>* points,
                             std::vector<int>* triangles) const {
  const auto get_count = [&](double one, double other) {
    const double length = std::max(one, other) - 1e-6;
    return std::max(1, static_cast<int>(std::ceil(length / largest_piece_)));
  };
  const int across = get_count((corners[1] - corners[0]).norm(),
                               (corners[2] - corners[3]).norm());
  const int along = get_count((corners[3] - corners[0]).norm(),
                              (corners[2] - corners[1]).norm());
  for (int i = 0; i <= along; ++i) {
    const double part = static_cast<double>(i) / along;
    const Vector3d from = corners[0] + part * (corners[3] - corners[0]);
    const Vector3d to = corners[1] + part * (corners[2] - corners[1]);
    for (int k = 0; k <= across; ++k)
      points->push_back(from + static_cast<double>(k) / across * (to - from));
  }
  for (int i = 0; i < along; ++i) {
    for (int k = 0; k < across; ++k) {
      const int a = i * (across + 1) + k, b = a + across + 1;
      triangles->insert(triangles->end(), {a, a + 1, b + 1, a, b + 1, b});
    }
  }
}

void ModelBuilder::AddSide(const std::vector<Vector3d>& corners,
                           const std::string& material) {
  const Vector3d normal =
      (corners[1] - corners[0]).cross(corners[2] - corners[0]).normalized();
  Directions directions = GetDirections(place_.linear() * normal);
  // The lines in wood go along the longer edge
  if (material.compare(0, 4, "wood") == 0) {
    double width = 0.0, height = 0.0;
    for (const Vector3d& corner : corners) {
      const Vector3d from_first = place_.linear() * (corner - corners[0]);
      width = std::max(width, std::abs(from_first.dot(directions.right)));
      height = std::max(height, std::abs(from_first.dot(directions.up)));
    }
    if (width > height) directions = {-directions.up, directions.right};
  }

  std::vector<Vector3d> points;
  std::vector<int> triangles;
  if (corners.size() == 4) {
    AddPieces(corners, &points, &triangles);
  } else {
    points = corners;
    for (int i = 2; i < static_cast<int>(corners.size()); ++i)
      triangles.insert(triangles.end(), {0, i - 1, i});
  }
  std::vector<Vector2d> picture_places;
  for (const Vector3d& point : points) {
    const Vector3d place = place_ * point;
    picture_places.emplace_back(place.dot(directions.right),
                                place.dot(directions.up));
  }
  AddTriangles(points, std::vector<Vector3d>(points.size(), normal),
               picture_places, triangles, material);
}

void ModelBuilder::AddBoard(double south, double north, double west,
                            double east, double low, double high,
                            const std::string& material) {
  AddBox({0.5 * (south + north), 0.5 * (west + east), -0.5 * (low + high)},
         {north - south, east - west, high - low}, material);
}

void ModelBuilder::AddThinBox(const Vector3d& center, const Vector3d& size,
                              const std::string& material, int hidden_sides) {
  const auto c = GetCorners(center, size);
  const auto add = [&](BoxSide side, const std::vector<Vector3d>& corners) {
    if ((hidden_sides & side) == 0) AddSide(corners, material);
  };
  add(kLowerSide, {c[3], c[2], c[1], c[0]});
  add(kUpperSide, {c[5], c[6], c[7], c[4]});
  add(kSouthSide, {c[1], c[5], c[4], c[0]});
  add(kNorthSide, {c[3], c[7], c[6], c[2]});
  add(kEastSide, {c[2], c[6], c[5], c[1]});
  add(kWestSide, {c[0], c[4], c[7], c[3]});
}

void ModelBuilder::AddBox(const Vector3d& center, const Vector3d& size,
                          const std::string& material) {
  AddThinBox(center, size, material);
  AddSolidBox(center, size);
}

void ModelBuilder::AddPrism(const std::vector<Vector3d>& outline,
                            const Vector3d& way, const std::string& material) {
  std::vector<Vector3d> front = outline;
  const Vector3d normal = (front[1] - front[0]).cross(front[2] - front[0]);
  // The front has to look away from the back
  if (normal.dot(way) > 0.0) std::reverse(front.begin(), front.end());
  std::vector<Vector3d> back(front.rbegin(), front.rend());
  for (Vector3d& corner : back) corner += way;

  AddSide(front, material);
  AddSide(back, material);
  for (size_t i = 0; i < front.size(); ++i) {
    const Vector3d& a = front[i];
    const Vector3d& b = front[(i + 1) % front.size()];
    AddSide({b, a, a + way, b + way}, material);
  }
  front.insert(front.end(), back.begin(), back.end());
  AddSolid(front);
}

void ModelBuilder::AddTube(const std::vector<Vector3d>& centers,
                           const std::vector<double>& radii, int sides,
                           const std::string& material,
                           const std::string& ends) {
  const int rings = static_cast<int>(centers.size());
  // A picture that is 1 m wide goes round without a seam
  const double widest = *std::max_element(radii.begin(), radii.end());
  const double around = std::max(1.0, std::round(2.0 * M_PI * widest));

  std::vector<Vector3d> points, normals;
  std::vector<Vector2d> picture_places;
  std::vector<int> triangles;
  double length = 0.0;
  Vector3d across = GetAcross(centers[1] - centers[0]);
  for (int ring = 0; ring < rings; ++ring) {
    if (ring > 0) length += (centers[ring] - centers[ring - 1]).norm();
    const Vector3d along = (centers[std::min(ring + 1, rings - 1)] -
                            centers[std::max(ring - 1, 0)])
                               .normalized();
    across = (across - across.dot(along) * along).normalized();
    const Vector3d beside = along.cross(across);
    for (int side = 0; side <= sides; ++side) {
      const double part = static_cast<double>(side) / sides;
      const double angle = 2.0 * M_PI * part;
      const Vector3d outwards =
          std::cos(angle) * across + std::sin(angle) * beside;
      points.push_back(centers[ring] + radii[ring] * outwards);
      normals.push_back(outwards);
      picture_places.emplace_back(part * around, length);
      if (ring == 0 || side == 0) continue;
      const int here = static_cast<int>(points.size()) - 1;
      const int below = here - sides - 1;
      triangles.insert(triangles.end(),
                       {below - 1, below, here, below - 1, here, here - 1});
    }
  }
  AddTriangles(points, normals, picture_places, triangles, material);

  if (ends.empty()) return;
  std::vector<Vector3d> first(points.begin(), points.begin() + sides);
  std::reverse(first.begin(), first.end());
  AddSide(first, ends);
  AddSide({points.end() - sides - 1, points.end() - 1}, ends);
}

void ModelBuilder::AddBody(const std::vector<Ring>& rings, int sides,
                           const std::string& material) {
  const int count = static_cast<int>(rings.size());
  const Ring& middle = rings[count / 2];
  const Vector3d along = rings.back().center - rings.front().center;
  const bool is_right = middle.side.cross(middle.front).dot(along) > 0.0;
  const auto get_point = [&](int ring, int side) -> Vector3d {
    const double angle = (is_right ? 2.0 : -2.0) * M_PI * side / sides;
    const Ring& at = rings[ring];
    return at.center + std::cos(angle) * at.side + std::sin(angle) * at.front;
  };

  std::vector<Vector3d> points, normals;
  std::vector<Vector2d> picture_places;
  std::vector<int> triangles;
  const double around = M_PI * (middle.side.norm() + middle.front.norm());
  double length = 0.0;
  for (int ring = 0; ring < count; ++ring) {
    if (ring > 0)
      length += (rings[ring].center - rings[ring - 1].center).norm();
    const int before = std::max(ring - 1, 0);
    const int after = std::min(ring + 1, count - 1);
    for (int side = 0; side <= sides; ++side) {
      points.push_back(get_point(ring, side));
      const Vector3d beside =
          get_point(ring, side + 1) - get_point(ring, side - 1);
      const Vector3d ahead = get_point(after, side) - get_point(before, side);
      normals.push_back(beside.cross(ahead).normalized());
      picture_places.emplace_back(around * side / sides, length);
      if (ring == 0 || side == 0) continue;
      const int here = static_cast<int>(points.size()) - 1;
      const int below = here - sides - 1;
      triangles.insert(triangles.end(),
                       {below - 1, below, here, below - 1, here, here - 1});
    }
  }
  AddTriangles(points, normals, picture_places, triangles, material);
  AddSide({points.rend() - sides, points.rend()}, material);
  AddSide({points.end() - sides - 1, points.end() - 1}, material);
}

void ModelBuilder::AddPost(const Vector3d& from, const Vector3d& to,
                           double radius, int sides,
                           const std::string& material) {
  AddTube({from, to}, {radius, radius}, sides, material, material);
  AddSolidCone(from, radius, to, radius);
}

void ModelBuilder::AddBall(const Vector3d& center, const Vector3d& radii,
                           int sides, const std::string& material) {
  const int rings = std::max(2, sides / 2);
  std::vector<Vector3d> points, normals;
  std::vector<Vector2d> picture_places;
  std::vector<int> triangles;
  for (int ring = 0; ring <= rings; ++ring) {
    const double height = M_PI * ring / rings;  // from the bottom to the top
    for (int side = 0; side <= sides; ++side) {
      const double angle = 2.0 * M_PI * side / sides;
      const Vector3d outwards(std::sin(height) * std::cos(angle),
                              std::sin(height) * std::sin(angle),
                              std::cos(height));
      points.push_back(center + radii.cwiseProduct(outwards));
      normals.push_back(outwards.cwiseQuotient(radii).normalized());
      picture_places.emplace_back(angle * radii.x(), height * radii.z());
      if (ring == 0 || side == 0) continue;
      const int here = static_cast<int>(points.size()) - 1;
      const int below = here - sides - 1;
      if (ring > 1) triangles.insert(triangles.end(), {below - 1, here, below});
      if (ring < rings)
        triangles.insert(triangles.end(), {below - 1, here - 1, here});
    }
  }
  AddTriangles(points, normals, picture_places, triangles, material);
}

void ModelBuilder::AddLeaf(const Vector3d& base, const Vector3d& along,
                           const Vector3d& half_across, const Vector3d& normal,
                           const std::string& material) {
  AddTriangles({base - half_across, base + half_across,
                base + along + half_across, base + along - half_across},
               std::vector<Vector3d>(4, normal),
               {Vector2d(0, 0), Vector2d(1, 0), Vector2d(1, 1), Vector2d(0, 1)},
               {0, 1, 2, 0, 2, 3}, material);
}

void ModelBuilder::AddSolid(std::vector<Vector3d> points, double radius) {
  for (Vector3d& point : points) point = place_ * point;
  model_.solids.push_back({std::move(points), radius});
}

void ModelBuilder::AddSolidAround(const std::vector<Vector3d>& points,
                                  std::vector<Vector3d> corners) {
  std::set<size_t> outermost;
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      for (int z = -1; z <= 1; ++z) {
        const Vector3d way = Vector3d(x, y, z);
        const auto farthest =
            std::max_element(points.begin(), points.end(),
                             [&](const Vector3d& a, const Vector3d& b) {
                               return a.dot(way) < b.dot(way);
                             });
        if (!way.isZero()) outermost.insert(farthest - points.begin());
      }
    }
  }
  for (size_t i : outermost) corners.push_back(points[i]);
  AddSolid(std::move(corners));
}

void ModelBuilder::AddSolidBox(const Vector3d& center, const Vector3d& size) {
  AddSolid(GetCorners(center, size));
}

void ModelBuilder::AddSolidCone(const Vector3d& from, double radius_from,
                                const Vector3d& to, double radius_to) {
  // The flat sides are not more than that inside of the round one
  constexpr double kInside = 0.03;  // m
  const double widest = std::max({radius_from, radius_to, 2.0 * kInside});
  const int sides = std::max(
      8, static_cast<int>(std::ceil(M_PI / std::acos(1.0 - kInside / widest))));
  const Vector3d along = (to - from).normalized();
  const Vector3d across = GetAcross(along);
  const Vector3d beside = along.cross(across);
  std::vector<Vector3d> points;
  for (int side = 0; side < sides; ++side) {
    const double angle = 2.0 * M_PI * side / sides;
    const Vector3d outwards =
        std::cos(angle) * across + std::sin(angle) * beside;
    points.push_back(from + radius_from * outwards);
    points.push_back(to + radius_to * outwards);
  }
  AddSolid(std::move(points));
}

}  // namespace projectairsim
}  // namespace microsoft
