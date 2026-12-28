// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_filler.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "core_sim/math_utils.hpp"
#include "model_builder.hpp"

namespace microsoft {
namespace projectairsim {

using Eigen::Vector2d;
using Eigen::Vector3d;

namespace {

constexpr int kMostTries = 50;  // to find a place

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

void WorldFiller::AddPiece(WorldModel model) {
  Eigen::AlignedBox3d box;
  for (const WorldMesh& mesh : model.looks[0])
    for (const Eigen::Vector3f& point : mesh.points)
      box.extend(point.cast<double>());
  const Vector3d middle(box.center().x(), box.center().y(), box.max().z());
  for (auto& look : model.looks)
    for (WorldMesh& mesh : look)
      for (Eigen::Vector3f& point : mesh.points) point -= middle.cast<float>();
  for (WorldSolid& solid : model.solids)
    for (Vector3d& point : solid.points) point -= middle;
  Add(AddModel(std::move(model)), middle);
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
  for (int i = 0; i < kMostTries; ++i) {
    place->x() = random->Get(area.min().x(), area.max().x());
    place->y() = random->Get(area.min().y(), area.max().y());
    if (!IsFree(*place, radius)) continue;
    KeepFree(*place, radius);
    return true;
  }
  return false;
}

bool WorldFiller::TakeLongPlace(const Eigen::AlignedBox2d& area, double length,
                                double radius, WorldRandom* random,
                                Vector2d* place, double* heading) {
  const int parts = static_cast<int>(std::ceil(length / radius));
  for (int i = 0; i < kMostTries; ++i) {
    place->x() = random->Get(area.min().x(), area.max().x());
    place->y() = random->Get(area.min().y(), area.max().y());
    *heading = random->Get(0.0, 2.0 * M_PI);
    const Vector2d half = 0.5 * length * GetHeading(*heading).head<2>();
    std::vector<Vector2d> row;
    for (int part = 0; part <= parts; ++part)
      row.push_back(*place + (2.0 * part / parts - 1.0) * half);
    if (!std::all_of(row.begin(), row.end(), [&](const Vector2d& part) {
          return IsFree(part, radius);
        }))
      continue;
    for (const Vector2d& part : row) KeepFree(part, radius);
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

void WorldFiller::AddToRoute(const Vector2d& from, const Vector2d& to,
                             double height) {
  constexpr double kStep = 0.1;     // m, to look at the ground
  constexpr double kMostOff = 0.2;  // m
  const Vector3d start = GetGround(from), way = GetGround(to) - start;
  const int parts = static_cast<int>((to - from).norm() / kStep);
  for (int part = 1; part < parts; ++part) {
    const Vector3d place = start + static_cast<double>(part) / parts * way;
    if (std::abs(GetGround(place.head<2>()).z() - place.z()) < kMostOff)
      continue;
    const Vector2d middle = 0.5 * (from + to);
    AddToRoute(from, middle, height);
    AddToRoute(middle, to, height);
    return;
  }
  world_->route.push_back(start + way + height * kUpwards);
}

bool WorldFiller::FindRoute(const WorldMap& map, double height, double room) {
  constexpr double kLongest = 5.0;  // m
  WorldMeasures& measures = world_->measures;
  const auto way = map.FindWay(world_->start.head<2>(), world_->goal.head<2>(),
                               &measures.narrowest_gap, room);
  if (way.empty()) return false;
  std::vector<Vector3d>& route = world_->route;
  route = {GetGround(way.front()) + height * kUpwards};
  for (size_t i = 1; i < way.size(); ++i) {
    const Vector2d ahead = way[i] - way[i - 1];
    const int parts = 1 + static_cast<int>(ahead.norm() / kLongest);
    for (int part = 1; part <= parts; ++part) {
      AddToRoute(way[i - 1] + static_cast<double>(part - 1) / parts * ahead,
                 way[i - 1] + static_cast<double>(part) / parts * ahead,
                 height);
    }
  }
  measures.route_length = 0.0;
  for (size_t i = 1; i < route.size(); ++i)
    measures.route_length += (route[i] - route[i - 1]).norm();
  measures.free_distance =
      map.GetFreeDistance(measures.drone_size, world_->start.head<2>());
  return true;
}

}  // namespace projectairsim
}  // namespace microsoft
