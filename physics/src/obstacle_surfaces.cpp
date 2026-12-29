// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "obstacle_surfaces.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "convex_shape.hpp"
#include "core_sim/rays/height_grid.hpp"
#include "core_sim/rays/ray_tree.hpp"
#include "core_sim/rays/triangle_tree.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Affine3d;
using Eigen::AlignedBox3d;
using Eigen::AlignedBox3f;
using Eigen::Vector3d;
using Eigen::Vector3f;

struct Triangle {
  Vector3f a, ab, ac;
};
using MeshTree = TriangleTree<Triangle>;

// A bit larger, because it gets rounded
AlignedBox3f MakeLarger(const AlignedBox3d& box) {
  const double most = std::max(box.min().cwiseAbs().maxCoeff(),
                               box.max().cwiseAbs().maxCoeff());
  const Vector3d more = Vector3d::Constant(1e-3 + 1e-6 * most);
  return {(box.min() - more).cast<float>(), (box.max() + more).cast<float>()};
}

}  // namespace

class ObstacleSurfaces::Impl {
 public:
  Impl(const Obstacles& obstacles, const Movers& movers, VisibleThings* things)
      : obstacles_(obstacles), movers_(movers), things_(things) {}

  void Prepare(const AlignedBox3d& region) {
    if (obstacles_.GetVersion() != version_) Update();

    moving_.clear();
    std::vector<AlignedBox3f> boxes;
    for (Movers::View& view : movers_.GetViews(region)) {
      const auto known = moving_things_.find(view.name);
      const int thing = known != moving_things_.end()
                            ? known->second
                            : moving_things_[view.name] =
                                  things_->Add(view.name);
      double reach = 0.0;
      for (const ConvexShape& shape : view.shapes)
        reach = std::max(reach, shape.GetReach());
      AlignedBox3d box(view.place.start);
      box.extend(view.place.end);
      box.min().array() -= reach;
      box.max().array() += reach;
      boxes.push_back(MakeLarger(box));
      moving_.push_back({thing, std::move(view)});
    }
    moving_tree_ = RayTree(boxes, &moving_order_);
  }

  void Find(const Ray& ray, const HiddenThings& hidden, RayHit* hit) const {
    const Vector3f from = ray.from.cast<float>();
    const Vector3f direction = ray.direction.cast<float>();
    tree_.Follow(from, direction, static_cast<float>(hit->distance),
                 [&](int first, int end, float* farthest) {
                   for (int i = first; i < end; ++i) {
                     if (!hidden.Has(in_tree_[i]->thing))
                       FindFixed(ray, *in_tree_[i], hit);
                   }
                   *farthest = static_cast<float>(hit->distance);
                 });
    if (moving_.empty()) return;
    moving_tree_.Follow(from, direction, static_cast<float>(hit->distance),
                        [&](int first, int end, float* farthest) {
                          for (int i = first; i < end; ++i) {
                            const Moving& moving = moving_[moving_order_[i]];
                            if (!hidden.Has(moving.thing))
                              FindMoving(ray, moving, hit);
                          }
                          *farthest = static_cast<float>(hit->distance);
                        });
  }

 private:
  struct Fixed {
    int thing;
    float reflectivity;
    Affine3d back;     // from the scene to its shape or mesh
    AlignedBox3f box;  // around it
    // One of these
    std::shared_ptr<const ConvexShape> shape;
    std::shared_ptr<const MeshTree> mesh;
    std::shared_ptr<const HeightGrid> heights;
  };

  struct Moving {
    int thing;
    Movers::View view;
  };

  void Update() {
    const Obstacles::Changes changes = obstacles_.GetChanges(version_);
    version_ = changes.version;
    // Both are sorted by the numbers
    auto still_there = changes.numbers.begin();
    for (auto it = fixed_.begin(); it != fixed_.end();) {
      while (still_there != changes.numbers.end() && *still_there < it->first)
        ++still_there;
      if (still_there != changes.numbers.end() && *still_there == it->first) {
        ++it;
      } else {
        things_->Remove(it->second.thing);
        it = fixed_.erase(it);
      }
    }
    for (const Obstacles::View& view : changes.views) Show(view);

    std::vector<AlignedBox3f> boxes;
    std::vector<const Fixed*> all;
    for (const auto& [number, fixed] : fixed_) {
      boxes.push_back(fixed.box);
      all.push_back(&fixed);
    }
    std::vector<int> order;
    tree_ = RayTree(boxes, &order);
    in_tree_.clear();
    for (int i : order) in_tree_.push_back(all[i]);
  }

  void Show(const Obstacles::View& view) {
    const auto known = fixed_.find(view.number);
    if (view.reflectivity <= 0.0f) {
      if (known == fixed_.end()) return;
      things_->Remove(known->second.thing);
      fixed_.erase(known);
      return;
    }
    Fixed& fixed = fixed_[view.number];
    if (known == fixed_.end()) {
      fixed.thing = things_->Add(view.name);
      fixed.shape = view.shape;
      if (view.field != nullptr) {
        // It keeps the heights where they are
        const auto& field = view.field;
        fixed.heights = std::make_shared<const HeightGrid>(
            field->place, field->step, field->count_x, field->count_y,
            HeightGrid::Depths(field, &field->depths),
            HeightGrid::Holes(field, &field->holes));
      } else if (view.shape == nullptr) {
        fixed.mesh = GetMesh(view.mesh);
      }
    }
    fixed.reflectivity = view.reflectivity;
    fixed.back = (view.place * Eigen::Scaling(view.size)).inverse();
    fixed.box = MakeLarger(view.box);
  }

  // Many obstacles can be made of the same mesh
  std::shared_ptr<const MeshTree> GetMesh(int number) {
    std::weak_ptr<const MeshTree>& known = meshes_[number];
    if (const auto mesh = known.lock()) return mesh;
    std::vector<Vector3d> points;
    std::vector<int> corners;
    obstacles_.GetMesh(number, &points, &corners);
    std::vector<Triangle> triangles;
    for (size_t i = 0; i < corners.size(); i += 3) {
      const Vector3d& a = points[corners[i]];
      triangles.push_back({a.cast<float>(),
                           (points[corners[i + 1]] - a).cast<float>(),
                           (points[corners[i + 2]] - a).cast<float>()});
    }
    const auto mesh = std::make_shared<const MeshTree>(triangles);
    known = mesh;
    return mesh;
  }

  static void FindFixed(const Ray& ray, const Fixed& fixed, RayHit* hit) {
    if (fixed.heights != nullptr) {
      if (fixed.heights->Find(ray.from, ray.direction, &hit->distance,
                              &hit->normal)) {
        hit->thing = fixed.thing;
        hit->reflectivity = fixed.reflectivity;
        hit->movement.setZero();
        hit->is_leaf = false;
      }
      return;
    }
    const Vector3d from = fixed.back * ray.from;
    const Vector3d direction = fixed.back.linear() * ray.direction;
    Vector3d normal;
    if (fixed.shape != nullptr) {
      if (!FindEntry(*fixed.shape, from, direction, &hit->distance, &normal))
        return;
    } else {
      float distance = static_cast<float>(hit->distance);
      const int found = fixed.mesh->Find(from.cast<float>(),
                                         direction.cast<float>(), &distance);
      if (found < 0) return;
      const Triangle& triangle = fixed.mesh->GetTriangles()[found];
      normal = triangle.ab.cross(triangle.ac).cast<double>();
      if (normal.dot(direction) > 0.0) normal = -normal;
      hit->distance = distance;
    }
    // This is right also if the place stretches it
    hit->normal =
        (fixed.back.linear().transpose() * normal).normalized().cast<float>();
    hit->thing = fixed.thing;
    hit->reflectivity = fixed.reflectivity;
    hit->movement.setZero();
    hit->is_leaf = false;
  }

  static void FindMoving(const Ray& ray, const Moving& moving, RayHit* hit) {
    const Eigen::Isometry3d place = moving.view.place.Get(ray.still_to_come);
    const Vector3d from = place.inverse() * ray.from;
    const Vector3d direction = place.linear().transpose() * ray.direction;
    Vector3d normal;
    bool is_found = false;
    for (const ConvexShape& shape : moving.view.shapes) {
      is_found |= FindEntry(shape, from, direction, &hit->distance, &normal);
    }
    if (!is_found) return;
    hit->normal = (place.linear() * normal).cast<float>();
    hit->thing = moving.thing;
    hit->is_leaf = false;
    hit->reflectivity = moving.view.reflectivity;
    hit->movement =
        moving.view.place.GetMovement(from + hit->distance * direction)
            .cast<float>();
  }

  const Obstacles& obstacles_;
  const Movers& movers_;
  VisibleThings* things_;

  int version_ = 0;  // of the obstacles that this knows
  std::map<int, Fixed> fixed_;
  std::map<int, std::weak_ptr<const MeshTree>> meshes_;
  std::vector<const Fixed*> in_tree_;
  RayTree tree_;

  std::map<std::string, int> moving_things_;  // their numbers
  std::vector<Moving> moving_;                // that rays could get to
  std::vector<int> moving_order_;
  RayTree moving_tree_;
};

ObstacleSurfaces::ObstacleSurfaces(const Obstacles& obstacles,
                                   const Movers& movers, VisibleThings* things)
    : impl_(std::make_unique<Impl>(obstacles, movers, things)) {}

ObstacleSurfaces::~ObstacleSurfaces() {}

void ObstacleSurfaces::Prepare(const AlignedBox3d& region) {
  impl_->Prepare(region);
}

void ObstacleSurfaces::Find(const Ray& ray, const HiddenThings& hidden,
                            RayHit* hit) const {
  impl_->Find(ray, hidden, hit);
}

}  // namespace projectairsim
}  // namespace microsoft
