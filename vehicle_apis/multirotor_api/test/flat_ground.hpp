// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_TEST_FLAT_GROUND_HPP_
#define MULTIROTOR_API_TEST_FLAT_GROUND_HPP_

#include "core_sim/rays/surroundings.hpp"

// What sensors see that look down: a ground at this depth in m, without an end
class FlatGround : public microsoft::projectairsim::RayTarget {
 public:
  void Find(const microsoft::projectairsim::Ray& ray,
            const microsoft::projectairsim::HiddenThings& /*hidden*/,
            microsoft::projectairsim::RayHit* hit) const override {
    const double distance = (depth - ray.from.z()) / ray.direction.z();
    if (!is_there || !(distance > 0.0 && distance < hit->distance)) return;
    if (ray.from.x() + distance * ray.direction.x() > edge) return;
    *hit = {distance, -Eigen::Vector3f::UnitZ(), 0, 0.5f};
  }

  double depth = 0.0;    // m
  double edge = 1000.0;  // m, it ends there in the north
  bool is_there = true;
};

#endif  // MULTIROTOR_API_TEST_FLAT_GROUND_HPP_
