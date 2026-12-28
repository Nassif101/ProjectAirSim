// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <vector>

#include "core_sim/math_utils.hpp"
#include "model_builder.hpp"
#include "nature_models.hpp"
#include "world_filler.hpp"
#include "world_ground.hpp"
#include "world_random.hpp"
#include "world_traffic.hpp"
#include "world_types.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox2d;
using Eigen::Vector2d;
using Eigen::Vector3d;

struct Gap {
  double east, up;       // of its middle, in m
  double width, height;  // m
  double angle;          // rad, clockwise for somebody who looks north
};

// Of an upright box around the gap, half of the width and of the height
Vector2d GetHalfSize(const Gap& gap) {
  const double c = std::abs(std::cos(gap.angle));
  const double s = std::abs(std::sin(gap.angle));
  return 0.5 * Vector2d(c * gap.width + s * gap.height,
                        c * gap.height + s * gap.width);
}

// A wall from west to east with a gap in it. Its southern side is at the
// origin.
WorldModel MakeWall(const Gap& gap, double width, double height,
                    double thickness) {
  ModelBuilder builder("Brickwall");
  const auto add_box = [&](double west, double east, double low, double high) {
    if (east - west < 1e-3 || high - low < 1e-3) return;
    builder.AddBox(
        Vector3d(0.5 * thickness, 0.5 * (west + east), -0.5 * (low + high)),
        Vector3d(thickness, east - west, high - low), "brick");
  };
  // Around the gap is an upright part, and boxes on its four sides
  const Vector2d half = GetHalfSize(gap) + Vector2d::Constant(0.1);
  constexpr double kFoot = -0.5;  // m, the wall goes into the ground
  const double west = gap.east - half.x(), east = gap.east + half.x();
  add_box(-0.5 * width, west, kFoot, height);
  add_box(east, 0.5 * width, kFoot, height);
  add_box(west, east, kFoot, gap.up - half.y());
  add_box(west, east, gap.up + half.y(), height);

  Vector3d outer[4], inner[4];
  const double c = std::cos(gap.angle), s = std::sin(gap.angle);
  const Vector2d corners[4] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
  for (int i = 0; i < 4; ++i) {
    outer[i] = Vector3d(0.0, gap.east + half.x() * corners[i].x(),
                        -(gap.up + half.y() * corners[i].y()));
    const double right = 0.5 * gap.width * corners[i].x();
    const double up = 0.5 * gap.height * corners[i].y();
    inner[i] = Vector3d(0.0, gap.east + c * right + s * up,
                        -(gap.up + c * up - s * right));
  }
  for (int i = 0; i < 4; ++i) {
    const int j = (i + 1) % 4;
    // Two triangles, which meet at the corner of the gap that is closer to this
    // side. With the other one they would reach into the gap.
    const Vector3d side = outer[j] - outer[i];
    const bool is_next = side.cross(inner[j] - outer[i]).norm() <
                         side.cross(inner[i] - outer[i]).norm();
    builder.AddPrism({outer[i], outer[j], is_next ? inner[j] : inner[i]},
                     thickness * kNorth, "brick");
    builder.AddPrism({is_next ? outer[i] : outer[j], inner[j], inner[i]},
                     thickness * kNorth, "brick");
  }
  return builder.Take();
}

}  // namespace

void MakeGaps(const RobotPlaces& robots, WorldSettings* settings,
              GeneratedWorld* world) {
  constexpr double kThickness = 0.24;    // m
  constexpr double kHeight = 5.0;        // m, of a wall, or more
  constexpr double kWidth = 24.0;        // m, of the walls and the area
  constexpr double kBetween = 12.0;      // m, from one wall to the next
  constexpr double kRoomBelow = 0.4;     // m, and above the gap
  constexpr double kFlightHeight = 1.8;  // m
  const uint64_t seed = settings->GetSeed();
  const double width = settings->Get("gap-width", 2.4, 1.2, 0.2, 10.0);
  const double height = settings->Get("gap-height", 2.0, 1.2, 0.2, 4.0);
  const double tilt = settings->Get("gap-angle", 0.0, 25.0, 0.0, 35.0);  // deg
  const int walls = settings->GetCount("walls", 1.0, 3.0, 1, 20);

  const double length = kBetween * walls + 8.0;
  const AlignedBox2d area(Vector2d(-5.0, -0.5 * kWidth),
                          Vector2d(length + 5.0, 0.5 * kWidth));
  const WorldNoise patches(seed, "patches");
  world->ground = MakeGround(
      area, 40.0, 129, [](double, double) { return 0.0; }, {"grass", "soil"},
      [&](double north, double east) {
        // Some grass is left everywhere, or the patches would look like shadows
        const double soil =
            0.6 *
            RiseBetween(0.1, 0.8, patches.GetRough(north / 4.0, east / 4.0, 4));
        return std::vector<double>{1.0 - soil, soil};
      });
  world->area.min() << area.min(), -10.0;
  world->area.max() << area.max(), 0.0;
  world->goal = length * kNorth + kFlightHeight * kUpwards;

  WorldFiller filler(world);
  WorldRandom random(seed, "gaps");
  WorldMeasures& measures = world->measures;
  world->route = {kFlightHeight * kUpwards};
  measures.narrowest_gap = std::min(width, height);
  for (int i = 0; i < walls; ++i) {
    Gap gap;
    gap.width = width;
    gap.height = height;
    // To the left or to the right, but never the same again and again
    gap.angle = random.Get(0.7, 1.0) * tilt * M_PI / 180.0;
    if (random.IsTrue(0.5)) gap.angle = -gap.angle;
    const Vector2d half = GetHalfSize(gap);
    gap.east = random.Get(-0.35 * kWidth, 0.35 * kWidth);
    const double most = 0.5 * kWidth - half.x() - 1.0;
    gap.east = std::max(-most, std::min(most, gap.east));
    // Not every gap fits into a wall of the usual height
    const double above = half.y() + kRoomBelow;
    const double high = std::max(kHeight, 2.0 * above);
    gap.up = random.Get(above, std::min(high - above, above + 2.0));

    const double north = kBetween * (i + 1);
    const int model = filler.AddModel(MakeWall(gap, kWidth, high, kThickness));
    filler.Add(model, north * kNorth);
    // Straight through the middle
    const Vector3d middle(north + 0.5 * kThickness, gap.east, -gap.up);
    for (double before : {-2.0, 2.0})
      world->route.push_back(middle + before * kNorth);
  }
  world->route.push_back(world->goal);
  for (size_t i = 1; i < world->route.size(); ++i) {
    measures.route_length += (world->route[i] - world->route[i - 1]).norm();
  }

  // Trees around the area, so that there is something to see
  std::vector<int> trees;
  for (int i = 0; i < 4; ++i) {
    WorldRandom tree(seed, "tree " + std::to_string(i));
    trees.push_back(filler.AddModel(i < 2 ? MakeConifer("Tree", &tree)
                                          : MakeBroadleaf("Tree", &tree)));
  }
  random = WorldRandom(seed, "trees");
  const Vector2d margin = Vector2d::Constant(35.0);
  const AlignedBox2d around(area.min() - margin, area.max() + margin);
  const Vector2d border = Vector2d::Constant(4.0);
  const AlignedBox2d inner(area.min() - border, area.max() + border);
  for (const Vector3d& robot : robots) filler.KeepFree(robot.head<2>(), 3.0);
  for (int i = 0; i < 90; ++i) {
    Vector2d place;
    if (!filler.TakePlace(around, 2.0, &random, &place)) break;
    const int model = trees[random.GetInt(0, 3)];
    const double heading = random.Get(0.0, 2.0 * M_PI);
    if (inner.contains(place)) continue;
    filler.Add(model, filler.GetGround(place), heading);
  }

  const WorldMap map(*world, kFlightHeight - 0.2, kFlightHeight + 0.2, 0.2,
                     4.0);
  measures.free_distance =
      map.GetFreeDistance(measures.drone_size, world->start.head<2>());
  AddPeople(2.0, 0.2, robots, settings, world);
  AddOtherDrones(2.0, kFlightHeight, map, robots, settings, world);
}

}  // namespace projectairsim
}  // namespace microsoft
