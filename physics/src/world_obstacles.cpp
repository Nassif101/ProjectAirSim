// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_obstacles.hpp"

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>

namespace microsoft {
namespace projectairsim {

namespace {

constexpr char kGroundName[] = "Ground";

// Sensors see the world as it looks, which has more details
void Hide(int obstacle, Obstacles* obstacles) {
  obstacles->SetReflectivity(obstacle, 0.0f);
}

void AddGround(const WorldGround& ground, Obstacles* obstacles) {
  if (ground.depths.empty()) return;
  HeightField field;
  field.place = ground.place;
  field.step = Eigen::Vector2d::Constant(ground.step);
  field.count_x = field.count_y = ground.count;
  field.depths = ground.depths;
  Hide(obstacles->AddHeightField(kGroundName, std::move(field)), obstacles);

  // Whoever gets beyond its edge falls onto a plain that is nowhere above it
  constexpr double kFar = 1e6, kThickness = 1000.0;  // m
  const double lowest =
      *std::max_element(ground.depths.begin(), ground.depths.end());
  std::vector<Eigen::Vector3d> corners;
  for (double north : {-kFar, kFar})
    for (double east : {-kFar, kFar})
      for (double depth : {lowest, lowest + kThickness})
        corners.emplace_back(north, east, depth);
  Hide(obstacles->Add(kGroundName, corners), obstacles);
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
  // Large worlds have ten thousand things, but only a few models
  std::vector<std::vector<std::shared_ptr<const ConvexShape>>> shapes;
  for (const WorldModel& model : world.models) {
    shapes.emplace_back();
    for (ConvexShape& shape : MakeShapes(model)) {
      shapes.back().push_back(
          std::make_shared<const ConvexShape>(std::move(shape)));
    }
  }
  for (const WorldThing& thing : world.things) {
    const Eigen::Affine3d place =
        Eigen::Translation3d(thing.place) * thing.turn.normalized();
    for (const auto& shape : shapes[thing.model])
      Hide(obstacles->Add(thing.name, shape, thing.size, place), obstacles);
  }
}

}  // namespace projectairsim
}  // namespace microsoft
