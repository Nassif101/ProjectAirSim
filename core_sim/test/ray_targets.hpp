// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

// Things to see for tests of sensors that shoot rays

#ifndef CORE_SIM_TEST_RAY_TARGETS_HPP_
#define CORE_SIM_TEST_RAY_TARGETS_HPP_

#include <Eigen/Geometry>
#include <cmath>

#include "core_sim/rays/surroundings.hpp"

namespace microsoft {
namespace projectairsim {

// Endless and upright, seen from both sides. Moves north by `way` in each step.
class Wall : public RayTarget {
 public:
  Wall(int thing, double north, float reflectivity, double way = 0.0)
      : thing_(thing), north_(north), reflectivity_(reflectivity), way_(way) {}

  void Find(const Ray& ray, const HiddenThings& hidden,
            RayHit* hit) const override {
    if (hidden.Has(thing_)) return;
    const double north = north_ - way_ * ray.still_to_come;
    const double distance = (north - ray.from.x()) / ray.direction.x();
    if (!(distance > 0.0 && distance < hit->distance)) return;
    hit->distance = distance;
    hit->normal =
        Eigen::Vector3f::UnitX() * (ray.direction.x() > 0 ? -1.0f : 1.0f);
    hit->thing = thing_;
    hit->reflectivity = reflectivity_;
  }

 private:
  int thing_;
  double north_;
  float reflectivity_;
  double way_;
};

inline Pose MakePose(double x, double y, double z, double yaw_deg = 0.0) {
  const double half = yaw_deg * 3.14159265358979323846 / 360.0;
  return Pose(Vector3(x, y, z),
              Quaternion(std::cos(half), 0.0f, 0.0f, std::sin(half)));
}

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_TEST_RAY_TARGETS_HPP_
