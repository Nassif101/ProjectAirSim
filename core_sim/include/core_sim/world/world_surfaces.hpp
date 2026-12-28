// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_WORLD_WORLD_SURFACES_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_WORLD_WORLD_SURFACES_HPP_

#include <Eigen/Geometry>
#include <functional>
#include <memory>

#include "core_sim/rays/moving_place.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "generated_world.hpp"

namespace microsoft {
namespace projectairsim {

// What a mover did in the last step, from its start to its end
struct MoverStep {
  MovingPlace place;
  double start_time = 0.0, end_time = 0.0;  // s
  double start_way = 0.0, end_way = 0.0;    // m, how far it had gone
};

// Everything in a generated world as it looks in pictures, for the rays of
// sensors: the ground and the plain around it, all things, leaves with their
// holes, and the movers with their legs and rotors. Rays go through glass.
class WorldSurfaces : public RayTarget {
 public:
  using GetMoverStep = std::function<MoverStep(int mover)>;

  WorldSurfaces(std::shared_ptr<const GeneratedWorld> world,
                GetMoverStep get_mover_step, VisibleThings* things);
  ~WorldSurfaces() override;

  void Prepare(const Eigen::AlignedBox3d& region) override;
  void Find(const Ray& ray, const HiddenThings& hidden,
            RayHit* hit) const override;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_WORLD_WORLD_SURFACES_HPP_
