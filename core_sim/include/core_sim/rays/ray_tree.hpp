// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_RAYS_RAY_TREE_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_RAYS_RAY_TREE_HPP_

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace microsoft {
namespace projectairsim {

// Boxes in boxes that say quickly what a ray can get to. This class does not
// know what is in the boxes. Whoever uses it has to look at that.
class RayTree {
 public:
  RayTree() {}

  // `order` gets the numbers of the boxes in the order in which Follow() tells
  // them
  RayTree(const std::vector<Eigen::AlignedBox3f>& boxes,
          std::vector<int>* order);

  // The same if what is in a box has its middle somewhere else
  RayTree(const std::vector<Eigen::AlignedBox3f>& boxes,
          const std::vector<Eigen::Vector3f>& middles, std::vector<int>* order);

  // Calls look(first, end, &farthest) for the groups of boxes that a ray gets
  // to, the closest one first. A group has the boxes order[first] to
  // order[end - 1]. If the ray ends there, `look` makes `farthest` smaller, so
  // that nothing behind this gets looked at. All distances are in lengths of
  // the direction.
  template <typename Look>
  void Follow(const Eigen::Vector3f& from, const Eigen::Vector3f& direction,
              float farthest, const Look& look) const {
    if (nodes_.empty()) return;
    const Eigen::Vector4f start(from.x(), from.y(), from.z(), 0.0f);
    Eigen::Vector4f inverse = Invert(direction, farthest);

    struct {
      int node;
      float entry;
    } waiting[kDeepest];
    int count = 0, number = 0;
    if (GetEntry(nodes_[0], start, inverse) > farthest) return;
    while (true) {
      const Node& node = nodes_[number];
      if (node.count == 0) {
        // The closer one is looked at first
        const int left = number + 1, right = node.first;
        const float to_left = GetEntry(nodes_[left], start, inverse);
        const float to_right = GetEntry(nodes_[right], start, inverse);
        const bool is_left_first = to_left <= to_right;
        const float later = is_left_first ? to_right : to_left;
        if (later <= farthest)
          waiting[count++] = {is_left_first ? right : left, later};
        if (std::min(to_left, to_right) <= farthest) {
          number = is_left_first ? left : right;
          continue;
        }
      } else {
        look(node.first, node.first + node.count, &farthest);
        inverse[3] = farthest;
      }
      do {
        if (count == 0) return;
        --count;
      } while (waiting[count].entry > farthest);
      number = waiting[count].node;
    }
  }

 private:
  static constexpr int kDeepest = 64;  // boxes in each other

  struct Node {
    // The corners of its box. The fourth numbers are 0 and 1, so that a ray
    // starts at 0 and ends at its farthest distance.
    Eigen::Vector4f low, high;
    int first;  // of its boxes, or its second part if it has none itself
    int count;
  };

  static Eigen::Vector4f Invert(const Eigen::Vector3f& direction,
                                float farthest) {
    Eigen::Vector4f inverse;
    for (int i = 0; i < 3; ++i) {
      const bool is_along = std::abs(direction[i]) < 1e-12f;
      inverse[i] = is_along ? 1e12f : 1.0f / direction[i];
    }
    inverse[3] = farthest;
    return inverse;
  }

  // How far a ray gets until it is in a box
  static float GetEntry(const Node& node, const Eigen::Vector4f& from,
                        const Eigen::Vector4f& inverse) {
    const Eigen::Vector4f a = (node.low - from).cwiseProduct(inverse);
    const Eigen::Vector4f b = (node.high - from).cwiseProduct(inverse);
    const float entry = a.cwiseMin(b).maxCoeff();
    return entry <= a.cwiseMax(b).minCoeff()
               ? entry
               : std::numeric_limits<float>::infinity();
  }

  struct Builder;

  std::vector<Node> nodes_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_RAYS_RAY_TREE_HPP_
