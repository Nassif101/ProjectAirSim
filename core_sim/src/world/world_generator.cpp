// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/world/world_generator.hpp"

#include <cmath>
#include <utility>

#include "core_sim/error.hpp"
#include "world_settings.hpp"
#include "world_types.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector3d;
using nlohmann::json;

struct WorldType {
  const char* name;
  void (*make)(const RobotPlaces&, WorldSettings*, GeneratedWorld*);
};

constexpr WorldType kTypes[] = {
    {"forest", MakeForest}, {"gap", MakeGaps}, {"rooms", MakeRooms}};

// To the millimetre
double Round(double number) { return std::round(1000.0 * number) / 1000.0; }

json ToJson(const Vector3d& place) {
  return {Round(place.x()), Round(place.y()), Round(place.z())};
}

}  // namespace

std::vector<std::string> GetWorldTypes() {
  std::vector<std::string> names;
  for (const WorldType& type : kTypes) names.push_back(type.name);
  return names;
}

GeneratedWorld MakeWorld(const json& given,
                         const std::vector<Vector3d>& robot_places,
                         double drone_size) {
  WorldSettings settings(given);
  for (const WorldType& type : kTypes) {
    if (settings.GetType() != type.name) continue;
    GeneratedWorld world;
    world.type = settings.GetType();
    world.seed = settings.GetSeed();
    world.measures.drone_size = drone_size;
    type.make(robot_places, &settings, &world);
    world.settings = settings.Finish();
    return world;
  }
  std::string names;
  for (const std::string& name : GetWorldTypes())
    names += (names.empty() ? "" : ", ") + name;
  throw Error("There is no world '" + settings.GetType() +
              "'. There are these: " + names + ".");
}

json GeneratedWorld::Describe() const {
  json description;
  description["type"] = type;
  description["seed"] = seed;
  description["settings"] = settings;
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
    Eigen::AlignedBox3d box;
    for (const WorldSolid& solid : models[thing.model].solids) {
      const Vector3d more = Vector3d::Constant(thing.size * solid.radius);
      for (const Vector3d& point : solid.points) {
        const Vector3d place = thing.place + thing.turn * (thing.size * point);
        box.extend(place - more).extend(place + more);
      }
    }
    description["things"].push_back({{"name", thing.name},
                                     {"position", ToJson(thing.place)},
                                     {"min", ToJson(box.min())},
                                     {"max", ToJson(box.max())}});
  }
  return description;
}

}  // namespace projectairsim
}  // namespace microsoft
