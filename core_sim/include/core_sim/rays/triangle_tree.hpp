// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_RAYS_TRIANGLE_TREE_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_RAYS_TRIANGLE_TREE_HPP_

#include <Eigen/Geometry>
#include <cmath>
#include <vector>

#include "ray_tree.hpp"

namespace microsoft {
namespace projectairsim {

// Where a ray meets a triangle: at a + u * ab + v * ac
struct TrianglePlace {
  float u, v;
  bool is_front;  // the ray comes from the side to which ab x ac shows
};

// Triangles that rays get to. Each one has a corner `a` and the ways `ab` and
// `ac` to the other two, and whatever else its user needs.
template <typename Triangle>
class TriangleTree {
 public:
  TriangleTree() {}

  explicit TriangleTree(const std::vector<Triangle>& triangles) {
    std::vector<Eigen::AlignedBox3f> boxes;
    std::vector<Eigen::Vector3f> middles;
    for (const Triangle& t : triangles) {
      boxes.emplace_back(t.a);
      boxes.back().extend(t.a + t.ab).extend(t.a + t.ac);
      middles.push_back(t.a + (t.ab + t.ac) / 3.0f);
    }
    std::vector<int> order;
    tree_ = RayTree(boxes, middles, &order);
    for (int i : order) triangles_.push_back(triangles[i]);
  }

  // Not in the order in which they were given
  const std::vector<Triangle>& GetTriangles() const { return triangles_; }

  // The number of the first triangle that a ray gets to, or -1 if there is none
  // within `distance`, which then gets smaller. The ray ends only where
  // stops(triangle, place) is true.
  template <typename Stops>
  int Find(const Eigen::Vector3f& from, const Eigen::Vector3f& direction,
           float* distance, const Stops& stops) const {
    int found = -1;
    tree_.Follow(from, direction, *distance,
                 [&](int first, int end, float* farthest) {
                   for (int i = first; i < end; ++i) {
                     TrianglePlace place;
                     float to = *farthest;
                     if (GetsTo(triangles_[i], from, direction, &to, &place) &&
                         stops(triangles_[i], place)) {
                       *farthest = *distance = to;
                       found = i;
                     }
                   }
                 });
    return found;
  }

  int Find(const Eigen::Vector3f& from, const Eigen::Vector3f& direction,
           float* distance) const {
    return Find(from, direction, distance,
                [](const Triangle&, const TrianglePlace&) { return true; });
  }

 private:
  // A ray that misses an edge by less than that still gets to the triangle. So
  // none slips through between two triangles because of rounding errors, also
  // not in a hall of 100 m.
  static constexpr float kOverlap = 3e-5f;  // m

  static bool GetsTo(const Triangle& t, const Eigen::Vector3f& from,
                     const Eigen::Vector3f& direction, float* distance,
                     TrianglePlace* place) {
    const Eigen::Vector3f p = direction.cross(t.ac);
    const float size = t.ab.dot(p);
    if (std::abs(size) < 1e-12f) return false;
    const float part = 1.0f / size;
    const Eigen::Vector3f way = from - t.a;
    place->u = way.dot(p) * part;
    if (place->u < 0.0f && IsBeside(place->u * size, p)) return false;
    const Eigen::Vector3f q = way.cross(t.ab);
    place->v = direction.dot(q) * part;
    if (place->v < 0.0f && IsBeside(place->v * size, direction.cross(t.ab)))
      return false;
    const float more = place->u + place->v - 1.0f;
    if (more > 0.0f && IsBeside(more * size, p - direction.cross(t.ab)))
      return false;
    const float found = t.ac.dot(q) * part;
    if (found <= 0.0f || found >= *distance) return false;
    place->is_front = size > 0.0f;
    *distance = found;
    return true;
  }

  // Whether a ray is too far away from an edge. `across` is its direction x the
  // edge, and `volume` how far away it is, times the length of that.
  static bool IsBeside(float volume, const Eigen::Vector3f& across) {
    return volume * volume > kOverlap * kOverlap * across.squaredNorm();
  }

  std::vector<Triangle> triangles_;
  RayTree tree_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_RAYS_TRIANGLE_TREE_HPP_
