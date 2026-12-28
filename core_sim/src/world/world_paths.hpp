// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_WORLD_PATHS_HPP_
#define CORE_SIM_SRC_WORLD_WORLD_PATHS_HPP_

#include <string>
#include <vector>

#include "core_sim/world/generated_world.hpp"
#include "world_map.hpp"
#include "world_types.hpp"

namespace microsoft {
namespace projectairsim {

// Somebody who is on the way through a world
struct Traveler {
  std::string name;           // gets a number
  double radius = 0.3;        // m, it stays this far away from everything
  double half_length = 0.0;   // m, how far it reaches ahead and back, if more
  double height = 0.0;        // m, over the ground
  double speed = 1.0;         // m/s, where the way is straight
  double turn_rate = 3.0;     // rad/s, at most
  double acceleration = 1.5;  // m/s², at most
  double keeps_right = 0.0;   // m, from the middle of the way, if there is room
  double reach = 8.0;         // m, how far it goes away from the route
  // m, between its wheels. Whoever has some leans like the ground below them.
  double wheelbase = 0.0, track = 0.0;
};

// Sends so many of them on their way. Each one goes around on its own path,
// which crosses the route of the world. They look like these models, one after
// the other. The map has to show what is in their way. Nobody comes close to
// where the robots start, and for two minutes nobody gets into anybody else. If
// there is not enough room for all, there are fewer. Returns how many.
int AddTravelers(const Traveler& traveler, int count,
                 const std::vector<int>& models, const WorldMap& map,
                 const RobotPlaces& robots, GeneratedWorld* world);

// Sends so many vehicles around on a closed road, which is given by places in
// its middle. They keep to the right and drive to both sides, those to the same
// side as far apart as possible. Each one is called like its model. They do not
// use a side that comes close to a robot, and there are fewer if they would get
// too close to each other. Returns how many.
int AddTraffic(const Traveler& traveler, int count,
               const std::vector<int>& models,
               const std::vector<Eigen::Vector2d>& road,
               const RobotPlaces& robots, GeneratedWorld* world);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_WORLD_PATHS_HPP_
