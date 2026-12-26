// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "box_tree.hpp"

#include <algorithm>
#include <numeric>

namespace microsoft {
namespace projectairsim {

BoxTree::BoxTree(const std::vector<Eigen::AlignedBox3d>& boxes)
    : boxes_(boxes), numbers_(boxes.size()) {
  std::iota(numbers_.begin(), numbers_.end(), 0);
  if (boxes.empty()) return;
  Add(0, static_cast<int>(boxes.size()));
  Split(0);
}

void BoxTree::Add(int begin, int end) {
  Node node{Eigen::AlignedBox3d(), begin, end, 0};
  for (int i = begin; i < end; ++i) node.box.extend(boxes_[numbers_[i]]);
  nodes_.push_back(node);
}

// Halves it across its longest side
void BoxTree::Split(int node) {
  constexpr int kFew = 4;
  const int begin = nodes_[node].begin, end = nodes_[node].end;
  if (end - begin <= kFew) return;

  Eigen::AlignedBox3d centers;
  for (int i = begin; i < end; ++i)
    centers.extend(boxes_[numbers_[i]].center());
  int axis = 0;
  centers.sizes().maxCoeff(&axis);
  const int middle = begin + (end - begin) / 2;
  std::nth_element(numbers_.begin() + begin, numbers_.begin() + middle,
                   numbers_.begin() + end, [&](int a, int b) {
                     return boxes_[a].center()[axis] < boxes_[b].center()[axis];
                   });

  const int children = static_cast<int>(nodes_.size());
  nodes_[node].children = children;
  Add(begin, middle);
  Add(middle, end);
  Split(children);
  Split(children + 1);
}

std::vector<int> BoxTree::Find(const Eigen::AlignedBox3d& region) const {
  std::vector<int> found;
  std::vector<int> open;
  if (!nodes_.empty()) open.push_back(0);
  while (!open.empty()) {
    const Node& node = nodes_[open.back()];
    open.pop_back();
    if (!region.intersects(node.box)) continue;
    if (node.children > 0) {
      open.push_back(node.children);
      open.push_back(node.children + 1);
      continue;
    }
    for (int i = node.begin; i < node.end; ++i)
      if (region.intersects(boxes_[numbers_[i]])) found.push_back(numbers_[i]);
  }
  std::sort(found.begin(), found.end());
  return found;
}

}  // namespace projectairsim
}  // namespace microsoft
