// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/world/generated_world.hpp"

#include <algorithm>
#include <cmath>

#include "core_sim/math_utils.hpp"
#include "world_map.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector3d;
using nlohmann::json;

double Round(double number) { return std::round(1000.0 * number) / 1000.0; }

json ToJson(const Vector3d& place) {
  return {Round(place.x()), Round(place.y()), Round(place.z())};
}

}  // namespace

namespace {

// Follows a smooth curve through these numbers. After the last one comes the
// first one again.
double GetBetween(const std::vector<double>& numbers, double part_of_all) {
  const int count = static_cast<int>(numbers.size());
  const int number = static_cast<int>(part_of_all * count);
  const double part = part_of_all * count - number;
  const double before = numbers[(number + count - 1) % count];
  const double from = numbers[number % count];
  const double to = numbers[(number + 1) % count];
  const double after = numbers[(number + 2) % count];
  const double rise_from = 0.5 * (to - before), rise_to = 0.5 * (after - from);
  return from +
         part * (rise_from +
                 part * (3.0 * (to - from) - 2.0 * rise_from - rise_to +
                         part * (2.0 * (from - to) + rise_from + rise_to)));
}

}  // namespace

std::vector<Eigen::Isometry3d> GetPartPlaces(const WorldModel& model,
                                             double way, double time) {
  std::vector<Eigen::Isometry3d> places;
  for (const WorldPart& part : model.parts) {
    const double turns =
        part.start + part.turns_per_m * way + part.turns_per_s * time;
    const double part_of_turn = turns - std::floor(turns);
    const double angle = part.angles.empty()
                             ? 2.0 * M_PI * part_of_turn
                             : GetBetween(part.angles, part_of_turn);
    const Eigen::Isometry3d turn = Eigen::Translation3d(part.pivot) *
                                   Eigen::AngleAxisd(angle, part.axis) *
                                   Eigen::Translation3d(-part.pivot);
    places.push_back(part.parent < 0 ? turn : places[part.parent] * turn);
  }
  return places;
}

float WorldLamp::GetLight(float down) const {
  if (down <= 0.0f) return 0.0f;
  constexpr float kPi = static_cast<float>(M_PI);
  if (angle >= 180.0f) return lumens / kPi * down;
  // It fades out over the last 15 degrees like a spot light in Unity
  const float outer = std::cos(0.5f * angle * kPi / 180.0f);
  const float inner = std::cos((0.5f * angle - 15.0f) * kPi / 180.0f);
  const float fade = inner - outer;
  const float all = kPi * (1.0f - inner * inner) +
                    2.0f * kPi * fade * (outer / 3.0f + fade / 4.0f);
  const float part = std::min(1.0f, std::max(0.0f, (down - outer) / fade));
  return lumens / all * down * part * part;
}

double GeneratedWorld::GetFloor(double north, double east) const {
  return is_indoors ? 0.0 : ground.GetDepth(north, east);
}

std::string GeneratedWorld::FindThingAt(const Vector3d& place,
                                        double width) const {
  constexpr double kAround = 0.1;  // m, above and below
  const double height = GetFloor(place.x(), place.y()) - place.z();
  const Eigen::Vector2d middle = place.head<2>();
  const Eigen::Vector2d half = Eigen::Vector2d::Constant(0.5 * width);
  const WorldMap map(*this, height - kAround, height + kAround, half.x(), width,
                     Eigen::AlignedBox2d(middle - half, middle + half));
  const int thing = map.FindThing(middle, half.x());
  return thing < 0 ? "" : things[thing].name;
}

json GeneratedWorld::Describe() const {
  json description;
  description["type"] = type;
  description["seed"] = seed;
  description["settings"] = settings;
  description["remarks"] = remarks;
  description["is-indoors"] = is_indoors;
  description["area"] = {{"min", ToJson(area.min())},
                         {"max", ToJson(area.max())}};
  description["start"] = ToJson(start);
  description["goal"] = ToJson(goal);
  description["route"] = json::array();
  for (const Vector3d& place : route)
    description["route"].push_back(ToJson(place));

  const double size = measures.drone_size;
  description["measures"] = {{"drone-size", Round(size)},
                             {"free-distance", Round(measures.free_distance)},
                             {"narrowest-gap", Round(measures.narrowest_gap)},
                             {"route-length", Round(measures.route_length)}};
  if (size > 0.0) {
    description["measures"]["traversability"] =
        Round(measures.free_distance / size);
    description["measures"]["relative-gap-size"] =
        Round(measures.narrowest_gap / size);
  }

  description["things"] = json::array();
  for (const WorldThing& thing : things) {
    const WorldModel& model = models[thing.model];
    Eigen::AlignedBox3d box;
    for (const WorldSolid& solid : model.solids) {
      const Vector3d more = Vector3d::Constant(thing.size * solid.radius);
      for (const Vector3d& point : solid.points) {
        const Vector3d place = thing.place + thing.turn * (thing.size * point);
        box.extend(place - more).extend(place + more);
      }
    }
    // Nobody hits a line on the floor, but it can be seen
    if (model.solids.empty()) {
      for (const WorldMesh& mesh : model.looks[0])
        for (const Eigen::Vector3f& point : mesh.points)
          box.extend(thing.place +
                     thing.turn * (thing.size * point.cast<double>()));
    }
    description["things"].push_back({{"name", thing.name},
                                     {"position", ToJson(thing.place)},
                                     {"min", ToJson(box.min())},
                                     {"max", ToJson(box.max())}});
  }

  description["movers"] = json::array();
  for (const WorldMover& mover : movers) {
    Eigen::AlignedBox3d body, box;
    for (const WorldSolid& solid : models[mover.model].solids)
      for (const Vector3d& point : solid.points)
        for (double more : {-solid.radius, solid.radius})
          body.extend(Vector3d(0.0, 0.0, point.z() + more));
    body.min().head<2>().setConstant(-mover.radius);
    body.max().head<2>().setConstant(mover.radius);
    double length = 0.0, speed = 0.0;
    for (size_t i = 0; i < mover.places.size(); ++i) {
      box.extend(mover.places[i] + body.min());
      box.extend(mover.places[i] + body.max());
      if (i == 0) continue;
      const double way = (mover.places[i] - mover.places[i - 1]).norm();
      length += way;
      speed = std::max(speed, way / (mover.times[i] - mover.times[i - 1]));
    }
    description["movers"].push_back({{"name", mover.name},
                                     {"position", ToJson(mover.places[0])},
                                     {"radius", Round(mover.radius)},
                                     {"speed", Round(speed)},
                                     {"path-length", Round(length)},
                                     {"duration", Round(mover.times.back())},
                                     {"min", ToJson(box.min())},
                                     {"max", ToJson(box.max())}});
  }
  return description;
}

}  // namespace projectairsim
}  // namespace microsoft
