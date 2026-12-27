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

constexpr WorldType kTypes[] = {{"forest", MakeForest},
                                {"gap", MakeGaps},
                                {"rooms", MakeRooms},
                                {"warehouse", MakeWarehouse},
                                {"field", MakeField}};

// To the millimetre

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

}  // namespace projectairsim
}  // namespace microsoft
