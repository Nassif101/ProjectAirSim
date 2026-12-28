// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/rays/ray_tree.hpp"

#include <numeric>

namespace microsoft {
namespace projectairsim {

using Eigen::AlignedBox3f;
using Eigen::Vector3f;

struct RayTree::Builder {
  static constexpr int kFew = 3;  // that stay together

  // From here on each part gets half of the boxes, so that it never gets deeper
  // than kDeepest. That is enough for 2^24 boxes.
  static constexpr int kDeep = kDeepest - 24;

  const std::vector<AlignedBox3f>& boxes;
  const std::vector<Vector3f>& middles;
  std::vector<int>& order;
  std::vector<Node>& nodes;

  static float GetSurface(const AlignedBox3f& box) {
    if (box.isEmpty()) return 0.0f;
    const Vector3f size = box.sizes();
    return size.x() * size.y() + size.y() * size.z() + size.z() * size.x();
  }

  int Build(int begin, int end, int depth) {
    AlignedBox3f box, of_middles;
    for (int i = begin; i < end; ++i) {
      box.extend(boxes[order[i]]);
      of_middles.extend(middles[order[i]]);
    }
    const int number = static_cast<int>(nodes.size());
    nodes.emplace_back();
    nodes[number].low << box.min(), 0.0f;
    nodes[number].high << box.max(), 1.0f;
    nodes[number].first = begin;
    nodes[number].count = end - begin;
    if (end - begin <= kFew) return number;

    const int middle =
        depth < kDeep ? Divide(begin, end, of_middles) : (begin + end) / 2;
    Build(begin, middle, depth + 1);
    const int second = Build(middle, end, depth + 1);
    nodes[number].first = second;
    nodes[number].count = 0;
    return number;
  }

  // Sorts some of the boxes into two groups that are as small as possible, and
  // returns where the second one begins
  int Divide(int begin, int end, const AlignedBox3f& of_middles) {
    constexpr int kParts = 12;
    int axis;
    const float length = of_middles.sizes().maxCoeff(&axis);
    if (length <= 0.0f) return (begin + end) / 2;
    const auto get_part = [&](int i) {
      const float along = (middles[i][axis] - of_middles.min()[axis]) / length;
      return std::clamp(static_cast<int>(along * kParts), 0, kParts - 1);
    };
    AlignedBox3f parts[kParts];
    int counts[kParts] = {};
    for (int i = begin; i < end; ++i) {
      const int part = get_part(order[i]);
      parts[part].extend(boxes[order[i]]);
      ++counts[part];
    }
    // How long a ray looks at the parts from this one on
    float after[kParts + 1] = {};
    AlignedBox3f box;
    int count = 0;
    for (int part = kParts - 1; part > 0; --part) {
      box.extend(parts[part]);
      count += counts[part];
      after[part] = GetSurface(box) * count;
    }
    box.setEmpty();
    count = 0;
    int best = 1;
    float least = std::numeric_limits<float>::infinity();
    for (int part = 1; part < kParts; ++part) {
      box.extend(parts[part - 1]);
      count += counts[part - 1];
      const float effort = GetSurface(box) * count + after[part];
      if (effort < least && count > 0 && count < end - begin) {
        least = effort;
        best = part;
      }
    }
    const auto middle =
        std::partition(order.begin() + begin, order.begin() + end,
                       [&](int i) { return get_part(i) < best; });
    return static_cast<int>(middle - order.begin());
  }
};

RayTree::RayTree(const std::vector<AlignedBox3f>& boxes,
                 const std::vector<Vector3f>& middles,
                 std::vector<int>* order) {
  order->resize(boxes.size());
  std::iota(order->begin(), order->end(), 0);
  if (boxes.empty()) return;
  Builder{boxes, middles, *order, nodes_}.Build(
      0, static_cast<int>(boxes.size()), 0);
}

RayTree::RayTree(const std::vector<AlignedBox3f>& boxes,
                 std::vector<int>* order) {
  std::vector<Vector3f> middles;
  for (const AlignedBox3f& box : boxes) middles.push_back(box.center());
  *this = RayTree(boxes, middles, order);
}

}  // namespace projectairsim
}  // namespace microsoft
