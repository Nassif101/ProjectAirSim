// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_BOX_TREE_HPP_
#define PHYSICS_INCLUDE_BOX_TREE_HPP_

#include <Eigen/Geometry>
#include <vector>

namespace microsoft {
namespace projectairsim {

// Finds out of many boxes those in a region, without looking at all of them
class BoxTree {
 public:
  BoxTree() {}
  explicit BoxTree(const std::vector<Eigen::AlignedBox3d>& boxes);

  // The numbers of all boxes that reach into the region, smallest first
  std::vector<int> Find(const Eigen::AlignedBox3d& region) const;

 private:
  struct Node {
    Eigen::AlignedBox3d box;  // around everything that belongs to it
    int begin;                // what belongs to it in numbers_
    int end;
    int children;  // the first of the two that share this, 0 for none
  };

  void Add(int begin, int end);
  void Split(int node);

  std::vector<Eigen::AlignedBox3d> boxes_;
  std::vector<int> numbers_;
  std::vector<Node> nodes_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_BOX_TREE_HPP_
