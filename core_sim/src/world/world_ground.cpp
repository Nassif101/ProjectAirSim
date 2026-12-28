// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_ground.hpp"

#include <algorithm>
#include <cmath>

#include "for_all.hpp"

namespace microsoft {
namespace projectairsim {

Eigen::AlignedBox2d GetStartBox(const std::vector<Eigen::Vector3d>& robots,
                                double farthest) {
  Eigen::AlignedBox2d box(Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero());
  for (const Eigen::Vector3d& robot : robots)
    if (robot.head<2>().norm() <= farthest) box.extend(robot.head<2>());
  return box;
}

double RiseBetween(double low, double high, double value) {
  const double part =
      std::min(1.0, std::max(0.0, (value - low) / (high - low)));
  return part * part * (3.0 - 2.0 * part);
}

double WorldGround::GetDepth(double north, double east) const {
  if (count < 2) return 0.0;
  const double last = count - 1.0;
  const double x = std::min(last, std::max(0.0, (north - place.x()) / step));
  const double y = std::min(last, std::max(0.0, (east - place.y()) / step));
  const int row = std::min(count - 2, static_cast<int>(x));
  const int column = std::min(count - 2, static_cast<int>(y));
  const auto get_corner = [&](int up, int right) -> double {
    return depths[static_cast<size_t>(row + up) * count + column + right];
  };
  const double in_x = x - row, in_y = y - column;
  const double first = get_corner(0, 0), last_one = get_corner(1, 1);
  if (in_x >= in_y) {
    const double corner = get_corner(1, 0);
    return first + in_x * (corner - first) + in_y * (last_one - corner);
  }
  const double corner = get_corner(0, 1);
  return first + in_y * (corner - first) + in_x * (last_one - corner);
}

Eigen::AlignedBox2d GetGroundBox(const Eigen::AlignedBox2d& area, double margin,
                                 int count) {
  const double size = area.sizes().maxCoeff() + 2.0 * margin;
  const double step = std::ceil(20.0 * size / (count - 1)) / 20.0;
  const Eigen::Vector2d middle = area.center();
  const double half = 0.5 * (count - 1) * step;
  // The origin is one of the heights, so it is exactly as high as it should be
  const Eigen::Vector2d corner(-step * std::round((half - middle.x()) / step),
                               -step * std::round((half - middle.y()) / step));
  return Eigen::AlignedBox2d(
      corner, corner + Eigen::Vector2d::Constant((count - 1) * step));
}

WorldGround MakeGround(
    const Eigen::AlignedBox2d& area, double margin, int count,
    const std::function<double(double north, double east)>& get_height,
    const std::vector<std::string>& materials,
    const std::function<std::vector<double>(double north, double east)>&
        get_shares) {
  const Eigen::AlignedBox2d box = GetGroundBox(area, margin, count);
  WorldGround ground;
  ground.count = count;
  ground.step = box.sizes().x() / (count - 1);
  ground.place = box.min();
  ground.materials = materials;
  ground.depths.resize(static_cast<size_t>(count) * count);
  ground.shares.resize(ground.depths.size() * materials.size());
  ForAll(count, [&](int row) {
    size_t number = static_cast<size_t>(row) * count;
    uint8_t* next_share = &ground.shares[number * materials.size()];
    for (int column = 0; column < count; ++column, ++number) {
      const double north = ground.place.x() + row * ground.step;
      const double east = ground.place.y() + column * ground.step;
      ground.depths[number] = static_cast<float>(-get_height(north, east));

      const std::vector<double> shares = get_shares(north, east);
      double sum = 0.0;
      for (double share : shares) sum += std::max(0.0, share);
      // Rounds the sums and not the parts, so the last sum is 255
      double so_far = 0.0;
      int used = 0;
      for (double share : shares) {
        so_far += std::max(0.0, share);
        const int next =
            sum > 0.0 ? static_cast<int>(std::lround(255.0 * so_far / sum))
                      : 255;
        *next_share++ = static_cast<uint8_t>(next - used);
        used = next;
      }
    }
  });
  return ground;
}

WorldGround MakeFlatGround(const Eigen::AlignedBox2d& area, double margin,
                           double depth, const std::string& material) {
  return MakeGround(
      area, margin, 33, [&](double, double) { return -depth; }, {material},
      [](double, double) { return std::vector<double>{1.0}; });
}

}  // namespace projectairsim
}  // namespace microsoft
