// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_filler.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "model_builder.hpp"

namespace microsoft {
namespace projectairsim {

using Eigen::Vector2d;
using Eigen::Vector3d;

namespace {

// In which row or column of a grid a place is
int GetCell(double meters) {
  constexpr double kCell = 10.0;  // m
  return static_cast<int>(std::floor(meters / kCell));
}

}  // namespace

int WorldFiller::AddModel(WorldModel model) {
  world_->models.push_back(std::move(model));
  return static_cast<int>(world_->models.size()) - 1;
}

std::vector<int> WorldFiller::AddModels(int count, const std::string& name,
                                        uint64_t seed,
                                        WorldModel (*make)(const std::string&,
                                                           WorldRandom*),
                                        const std::string& part) {
  std::vector<int> models;
  for (int i = 0; i < count; ++i) {
    WorldRandom random(seed, part + " " + std::to_string(i));
    models.push_back(AddModel(make(name, &random)));
  }
  return models;
}

void WorldFiller::Add(int model, const Vector3d& place, double heading,
                      double size) {
  Add(model, place,
      Eigen::Quaterniond(Eigen::AngleAxisd(heading, Vector3d::UnitZ())), size);
}

void WorldFiller::Add(int model, const Vector3d& place,
                      const Eigen::Quaterniond& turn, double size) {
  const std::string& name = world_->models[model].name;
  WorldThing thing;
  thing.name = name + "_" + std::to_string(++counts_[name]);
  thing.model = model;
  thing.place = place;
  thing.turn = turn;
  thing.size = size;
  world_->things.push_back(std::move(thing));
}

void WorldFiller::KeepFree(const Vector2d& place, double radius) {
  taken_[{GetCell(place.x()), GetCell(place.y())}].push_back({place, radius});
  largest_ = std::max(largest_, radius);
}

bool WorldFiller::IsFree(const Vector2d& place, double radius) const {
  const double reach = largest_ + radius;
  const int last_row = GetCell(place.x() + reach);
  for (int row = GetCell(place.x() - reach); row <= last_row; ++row) {
    const auto end = taken_.upper_bound({row, GetCell(place.y() + reach)});
    for (auto cell = taken_.lower_bound({row, GetCell(place.y() - reach)});
         cell != end; ++cell) {
      for (const Circle& circle : cell->second)
        if ((circle.place - place).norm() < circle.radius + radius)
          return false;
    }
  }
  return true;
}

bool WorldFiller::TakePlace(const Eigen::AlignedBox2d& area, double radius,
                            WorldRandom* random, Vector2d* place) {
  constexpr int kMostTries = 50;
  for (int i = 0; i < kMostTries; ++i) {
    place->x() = random->Get(area.min().x(), area.max().x());
    place->y() = random->Get(area.min().y(), area.max().y());
    if (!IsFree(*place, radius)) continue;
    KeepFree(*place, radius);
    return true;
  }
  return false;
}

Vector3d WorldFiller::GetGround(const Vector2d& place) const {
  return Vector3d(place.x(), place.y(), world_->GetFloor(place.x(), place.y()));
}

Eigen::Quaterniond WorldFiller::GetSlope(const Vector2d& place, double heading,
                                         double length) const {
  const Vector2d half = 0.5 * length * GetHeading(heading).head<2>();
  const Vector3d along = GetGround(place + half) - GetGround(place - half);
  const double climb = std::atan2(-along.z(), along.head<2>().norm());
  return Eigen::Quaterniond(Eigen::AngleAxisd(heading, Vector3d::UnitZ()) *
                            Eigen::AngleAxisd(climb, Vector3d::UnitY()));
}

bool WorldFiller::FindRoute(const WorldMap& map, double height, double room) {
  constexpr double kLongest = 5.0;  // m, then it looks at the ground again
  WorldMeasures& measures = world_->measures;
  const auto way = map.FindWay(world_->start.head<2>(), world_->goal.head<2>(),
                               &measures.narrowest_gap, room);
  if (way.empty()) return false;
  world_->route.clear();
  measures.route_length = 0.0;
  for (size_t i = 0; i < way.size(); ++i) {
    const Vector2d from = i > 0 ? way[i - 1] : way[i];
    const double length = (way[i] - from).norm();
    const int parts = 1 + static_cast<int>(length / kLongest);
    for (int part = i > 0 ? 1 : parts; part <= parts; ++part) {
      const Vector2d place =
          from + static_cast<double>(part) / parts * (way[i] - from);
      world_->route.push_back(GetGround(place) + height * kUpwards);
    }
    measures.route_length += length;
  }
  measures.free_distance =
      map.GetFreeDistance(measures.drone_size, world_->start.head<2>());
  return true;
}

}  // namespace projectairsim
}  // namespace microsoft
