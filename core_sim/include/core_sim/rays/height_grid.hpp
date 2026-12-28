// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_RAYS_HEIGHT_GRID_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_RAYS_HEIGHT_GRID_HPP_

#include <Eigen/Core>
#include <memory>
#include <vector>

#include "ray_tree.hpp"

namespace microsoft {
namespace projectairsim {

// The surface of the ground for rays that come from above: heights on a grid.
// The four corners of a cell make two triangles, which share the edge from the
// first corner to the last one.
class HeightGrid {
 public:
  HeightGrid() {}

  using Depths = std::shared_ptr<const std::vector<float>>;
  using Holes = std::shared_ptr<const std::vector<bool>>;

  // `place` is the place of the first height, and `step` how far it is to the
  // next ones, in m. The depths have all with the first x first, then all with
  // the next one. Down is positive. Cells next to a depth that is not a number
  // are holes, and also those that `holes` says, which has all cells with the
  // first x first. It can be left out.
  HeightGrid(const Eigen::Vector2d& place, const Eigen::Vector2d& step,
             int count_x, int count_y, Depths depths, Holes holes = nullptr);

  // Returns false if there is no ground within `distance`, which gets smaller
  // otherwise. The normal shows upwards.
  bool Find(const Eigen::Vector3d& from, const Eigen::Vector3d& direction,
            double* distance, Eigen::Vector3f* normal) const;

 private:
  bool IsHole(int x, int y) const;
  float GetDepth(int x, int y) const { return (*depths_)[x * count_y_ + y]; }

  // Goes through the cells of a block in which the ray is
  bool Follow(int block, const Eigen::Vector3d& from,
              const Eigen::Vector3d& direction, double* distance,
              Eigen::Vector2d* slope) const;

  Eigen::Vector2d place_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d step_ = Eigen::Vector2d::Ones();
  int count_x_ = 0;
  int count_y_ = 0;
  Depths depths_;
  Holes holes_;
  std::vector<Eigen::Vector2i> blocks_;  // the first cell of each one
  RayTree tree_;  // of the blocks, in cells from the first height and m down
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_RAYS_HEIGHT_GRID_HPP_
