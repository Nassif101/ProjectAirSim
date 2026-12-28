// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_OBSTACLE_SURFACES_HPP_
#define PHYSICS_INCLUDE_OBSTACLE_SURFACES_HPP_

#include <Eigen/Geometry>
#include <memory>

#include "core_sim/rays/surroundings.hpp"
#include "movers.hpp"
#include "obstacles.hpp"

namespace microsoft {
namespace projectairsim {

// Everything that vehicles can hit, and the robots and actors, for the rays of
// sensors. A ray that starts in a solid does not see it. Both sides of a mesh
// can be seen.
class ObstacleSurfaces : public RayTarget {
 public:
  // All of these have to stay as long as this
  ObstacleSurfaces(const Obstacles& obstacles, const Movers& movers,
                   VisibleThings* things);
  ~ObstacleSurfaces() override;

  void Prepare(const Eigen::AlignedBox3d& region) override;
  void Find(const Ray& ray, const HiddenThings& hidden,
            RayHit* hit) const override;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_OBSTACLE_SURFACES_HPP_
