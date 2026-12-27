// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_traffic.hpp"

#include <string>
#include <vector>

#include "moving_models.hpp"
#include "world_paths.hpp"
#include "world_random.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

constexpr int kMost = 50;

// Adds so many models and returns their numbers
std::vector<int> AddModels(WorldModel (*make)(WorldRandom*), int count,
                           const std::string& name, GeneratedWorld* world) {
  std::vector<int> numbers;
  for (int i = 1; i <= count; ++i) {
    WorldRandom random(world->seed, name + " " + std::to_string(i));
    numbers.push_back(static_cast<int>(world->models.size()));
    world->models.push_back(make(&random));
  }
  return numbers;
}

}  // namespace

void AddPeople(double most, double step, const RobotPlaces& robots,
               WorldSettings* settings, GeneratedWorld* world) {
  const int count = settings->GetCount("people", 0.0, most, kMost);
  Traveler person;
  person.name = "Person";
  person.radius = 0.3;
  person.speed = settings->Get("people-speed", 0.8, 1.6, 0.1, 4.0);
  person.turn_rate = 3.0;
  person.acceleration = 1.5;
  person.keeps_right = 0.4;
  if (count == 0) return;
  // They step over what is lower than that, and nobody is taller
  constexpr double kLowest = 0.1, kHighest = 1.9;  // m
  const WorldMap map(*world, kLowest, kHighest, step, 2.0);
  AddTravelers(person, count, AddModels(MakePerson, count, "person", world),
               map, robots, world);
}

void AddOtherDrones(double most, double height, const WorldMap& map,
                    const RobotPlaces& robots, WorldSettings* settings,
                    GeneratedWorld* world) {
  const int count = settings->GetCount("other-drones", 0.0, most, kMost);
  Traveler drone;
  drone.name = "OtherDrone";
  drone.radius = 0.35;
  drone.height = height;
  drone.speed = settings->Get("other-drones-speed", 1.0, 3.0, 0.1, 15.0);
  drone.turn_rate = 1.5;
  drone.acceleration = 2.0;
  drone.keeps_right = 0.4;
  if (count == 0) return;
  AddTravelers(drone, count,
               AddModels(MakeOtherDrone, count, "other drone", world), map,
               robots, world);
}

}  // namespace projectairsim
}  // namespace microsoft
