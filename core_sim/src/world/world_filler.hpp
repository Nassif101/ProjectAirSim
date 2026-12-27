// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_WORLD_FILLER_HPP_
#define CORE_SIM_SRC_WORLD_WORLD_FILLER_HPP_

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "core_sim/world/generated_world.hpp"
#include "world_map.hpp"
#include "world_random.hpp"

namespace microsoft {
namespace projectairsim {

// Puts things into a world and keeps some places free
class WorldFiller {
 public:
  explicit WorldFiller(GeneratedWorld* world) : world_(world) {}

  // Returns the number of the model
  int AddModel(WorldModel model);

  // Some models of the same kind, so that not all things look the same. `part`
  // is the part of the world that the random numbers are for.
  std::vector<int> AddModels(int count, const std::string& name, uint64_t seed,
                             WorldModel (*make)(const std::string&,
                                                WorldRandom*),
                             const std::string& part);

  // Adds a thing with the name of its model and the next number
  void Add(int model, const Eigen::Vector3d& place, double heading = 0.0,
           double size = 1.0);
  void Add(int model, const Eigen::Vector3d& place,
           const Eigen::Quaterniond& turn, double size = 1.0);

  void KeepFree(const Eigen::Vector2d& place, double radius);
  bool IsFree(const Eigen::Vector2d& place, double radius) const;

  // Looks for a place in the area that is free and takes it. Returns false if
  // there is none any more.
  bool TakePlace(const Eigen::AlignedBox2d& area, double radius,
                 WorldRandom* random, Eigen::Vector2d* place);

  // On the ground at this place
  Eigen::Vector3d GetGround(const Eigen::Vector2d& place) const;

  // How something lies there that is long in this direction
  Eigen::Quaterniond GetSlope(const Eigen::Vector2d& place, double heading,
                              double length) const;

  // Finds the way from the start to the goal at this height over the ground and
  // measures how hard it is. It stays `room` m away from everything where it
  // can. Returns false if there is none.
  bool FindRoute(const WorldMap& map, double height, double room = 1.0);

 private:
  struct Circle {
    Eigen::Vector2d place;
    double radius;
  };

  GeneratedWorld* world_;
  // What is taken, sorted by the cell of a grid in which its middle is
  std::map<std::pair<int, int>, std::vector<Circle>> taken_;
  double largest_ = 0.0;  // radius
  std::map<std::string, int> counts_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_WORLD_FILLER_HPP_
