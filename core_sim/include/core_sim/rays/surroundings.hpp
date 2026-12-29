// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_RAYS_SURROUNDINGS_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_RAYS_SURROUNDINGS_HPP_

#include <Eigen/Geometry>
#include <memory>
#include <vector>

#include "visible_things.hpp"

namespace microsoft {
namespace projectairsim {

// What a sensor sends out to see how far away things are
struct Ray {
  Eigen::Vector3d from = Eigen::Vector3d::Zero();        // m, in the scene
  Eigen::Vector3d direction = Eigen::Vector3d::UnitX();  // 1 long
  double farthest = 0.0;                                 // m
  // How much of the last step was still to come when it started: 1 at the start
  // of the step and 0 at its end. It sees moving things where they were then.
  double still_to_come = 0.0;
};

// Where a ray ends
struct RayHit {
  double distance = 0.0;                             // m
  Eigen::Vector3f normal = Eigen::Vector3f::Zero();  // 1 long, against the ray
  int thing = -1;  // its number in VisibleThings, -1 if there is nothing
  float reflectivity = 0.0f;  // how much infrared light it gives back, 0 to 1
  // m, how far this place on the thing moves during the whole step
  Eigen::Vector3f movement = Eigen::Vector3f::Zero();
  bool is_leaf = false;  // whether radio waves get through, as through leaves
};

// Something that rays get to, or many such things
class RayTarget {
 public:
  virtual ~RayTarget() {}

  // Always called before the rays of a step. They all stay in this region.
  virtual void Prepare(const Eigen::AlignedBox3d& region) {}

  // Changes `hit` if the ray gets to something that is closer. Several threads
  // call this at the same time.
  virtual void Find(const Ray& ray, const HiddenThings& hidden,
                    RayHit* hit) const = 0;
};

// Everything that the rays of sensors get to. Any thread can use it at any
// time.
class Surroundings {
 public:
  // `ids` are the labels of the things
  explicit Surroundings(std::shared_ptr<SegmentationIds> ids =
                            std::make_shared<SegmentationIds>());
  ~Surroundings();

  VisibleThings& GetThings() { return things_; }
  const VisibleThings& GetThings() const { return things_; }

  void Add(std::shared_ptr<RayTarget> target);

  // Whether nobody has told yet what there is
  bool IsEmpty() const;

  // Where each ray ends. If it gets to nothing, this is at its farthest
  // distance.
  std::vector<RayHit> Look(const std::vector<Ray>& rays, HiddenThings* hidden);

 private:
  VisibleThings things_;
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_RAYS_SURROUNDINGS_HPP_
