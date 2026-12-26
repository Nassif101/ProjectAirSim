// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_obstacles.hpp"

#include <algorithm>
#include <utility>
#include <vector>

namespace microsoft {
namespace projectairsim {

namespace {

constexpr char kGroundName[] = "Ground";

void AddGround(const WorldGround& ground, Obstacles* obstacles) {
  if (ground.depths.empty()) return;
  HeightField field;
  field.place = ground.place;
  field.step = Eigen::Vector2d::Constant(ground.step);
  field.count_x = field.count_y = ground.count;
  field.depths = ground.depths;
  obstacles->AddHeightField(kGroundName, std::move(field));

  // Whoever gets beyond its edge falls onto a plain that is nowhere above it
  constexpr double kFar = 1e6, kThickness = 1000.0;  // m
  const double lowest =
      *std::max_element(ground.depths.begin(), ground.depths.end());
  std::vector<Eigen::Vector3d> corners;
  for (double north : {-kFar, kFar})
    for (double east : {-kFar, kFar})
      for (double depth : {lowest, lowest + kThickness})
        corners.emplace_back(north, east, depth);
  obstacles->Add(kGroundName, corners);
}

}  // namespace

std::vector<ConvexShape> MakeShapes(const WorldModel& model) {
  std::vector<ConvexShape> shapes;
  for (const WorldSolid& solid : model.solids) {
    shapes.push_back(MakeConvexShape(solid.points, solid.radius));
  }
  return shapes;
}

void AddWorld(const GeneratedWorld& world, Obstacles* obstacles) {
  AddGround(world.ground, obstacles);
  for (const WorldThing& thing : world.things) {
    const Eigen::Affine3d place =
        Eigen::Translation3d(thing.place) * thing.turn.normalized();
    for (const WorldSolid& solid : world.models[thing.model].solids) {
      std::vector<Eigen::Vector3d> points = solid.points;
      for (Eigen::Vector3d& point : points) point *= thing.size;
      obstacles->Add(thing.name, points, thing.size * solid.radius, place);
    }
  }
}

}  // namespace projectairsim
}  // namespace microsoft
