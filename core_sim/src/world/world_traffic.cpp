// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_traffic.hpp"

#include <algorithm>
#include <string>
#include <vector>

#include "moving_models.hpp"
#include "vehicle_models.hpp"
#include "warehouse_models.hpp"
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
               WorldSettings* settings, GeneratedWorld* world,
               const Eigen::AlignedBox2d& area) {
  const int count = settings->GetCount("people", 0.0, most, 0, kMost);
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
  const WorldMap map(*world, kLowest, kHighest, step, 2.0, area);
  const auto models = AddModels(MakePerson, count, "person", world);
  settings->TellIfFewer(
      "people", AddTravelers(person, count, models, map, robots, world), world);
}

void AddForklifts(double most, double step, const RobotPlaces& robots,
                  WorldSettings* settings, GeneratedWorld* world) {
  const int count = settings->GetCount("forklifts", 0.0, most, 0, kMost);
  Traveler forklift;
  forklift.name = "Forklift";
  forklift.radius = 0.5 * kForkliftWidth;
  forklift.half_length = 0.5 * kForkliftLength;
  forklift.reach = 16.0;
  forklift.speed = settings->Get("forklifts-speed", 1.0, 2.5, 0.1, 6.0);
  forklift.turn_rate = 1.2;
  forklift.acceleration = 1.0;
  forklift.keeps_right = 0.3;
  if (count == 0) return;
  constexpr double kLowest = 0.05;  // m
  const WorldMap map(*world, kLowest, kForkliftHeight, step, 2.0);
  const auto models = AddModels(MakeForklift, count, "forklift", world);
  settings->TellIfFewer(
      "forklifts", AddTravelers(forklift, count, models, map, robots, world),
      world);
}

void AddVehicles(double most, const std::vector<Eigen::Vector2d>& road,
                 const RobotPlaces& robots, WorldSettings* settings,
                 GeneratedWorld* world) {
  const int count = settings->GetCount("vehicles", 0.0, most, 0, kMost);
  Traveler vehicle;
  vehicle.radius = 0.5 * kCarWidth;
  vehicle.half_length = 0.5 * kCarLength;
  vehicle.speed = settings->Get("vehicles-speed", 5.0, 12.0, 0.5, 30.0);
  vehicle.acceleration = 2.5;
  vehicle.keeps_right = 1.4;
  vehicle.wheelbase = kCarWheelbase;
  vehicle.track = kCarTrack;
  if (count == 0) return;
  std::vector<int> models = AddModels(MakeCar, count, "car", world);
  for (int i = 1; i < count; i += 3) {  // every third one is a van
    WorldRandom random(world->seed, "van " + std::to_string(i));
    world->models[models[i]] = MakeVan(&random);
  }
  settings->TellIfFewer("vehicles",
                        AddTraffic(vehicle, count, models, road, robots, world),
                        world);
}

void AddOtherDrones(double most, double height, const WorldMap& map,
                    const RobotPlaces& robots, WorldSettings* settings,
                    GeneratedWorld* world) {
  const int count = settings->GetCount("other-drones", 0.0, most, 0, kMost);
  Traveler drone;
  drone.name = "OtherDrone";
  drone.radius = 0.35;
  drone.height = height;
  drone.speed = settings->Get("other-drones-speed", 1.0, 3.0, 0.1, 15.0);
  drone.turn_rate = 1.5;
  drone.acceleration = 2.0;
  drone.keeps_right = 0.4;
  // It cannot turn between two places of a coarse map
  drone.reach = std::max(drone.reach, 15.0 * map.GetStep());
  if (count == 0) return;
  const auto models = AddModels(MakeOtherDrone, count, "other drone", world);
  settings->TellIfFewer("other-drones",
                        AddTravelers(drone, count, models, map, robots, world),
                        world);
}

}  // namespace projectairsim
}  // namespace microsoft
