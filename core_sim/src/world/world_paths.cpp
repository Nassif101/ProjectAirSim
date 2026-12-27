// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_paths.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

#include "world_random.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;

constexpr double kStep = 0.1;        // m, from one place of a path to the next
constexpr double kFromRobots = 2.5;  // m

// All paths here are closed: after the last place comes the first one
using Path = std::vector<Vector2d>;

// The path that goes straight from one of these places to the next
Path Resample(const Path& corners) {
  const size_t count = corners.size();
  std::vector<double> passed{0.0};  // m, until each corner
  for (size_t i = 0; i < count; ++i)
    passed.push_back(passed.back() +
                     (corners[(i + 1) % count] - corners[i]).norm());
  const int steps = static_cast<int>(std::lround(passed.back() / kStep));
  Path path;
  size_t corner = 0;
  for (int i = 0; i < steps; ++i) {
    const double way = i * passed.back() / steps;
    while (passed[corner + 1] <= way) ++corner;
    const double part =
        (way - passed[corner]) / (passed[corner + 1] - passed[corner]);
    path.push_back(corners[corner] +
                   part * (corners[(corner + 1) % count] - corners[corner]));
  }
  return path;
}

// Pulls a path tight like a rope, but not closer to obstacles than this
void Smooth(const WorldMap& map, double least_room, Path* path) {
  constexpr int kRounds = 20;
  const int count = static_cast<int>(path->size());
  for (int round = 0; round < kRounds; ++round) {
    const Path before = *path;
    for (int i = 0; i < count; ++i) {
      const Vector2d place = 0.25 * before[(i + count - 1) % count] +
                             0.5 * before[i] + 0.25 * before[(i + 1) % count];
      if (map.GetRoom(place) >= least_room) (*path)[i] = place;
    }
  }
}

// Moves a path to its right side where there is that much room
void KeepRight(const WorldMap& map, double least_room, double farthest,
               Path* path) {
  constexpr int kReach = 5;
  const Path before = *path;
  const int count = static_cast<int>(path->size());
  for (int i = 0; i < count; ++i) {
    double side = farthest;
    for (int j = i + count - kReach; j <= i + count + kReach; ++j)
      side = std::min(side, map.GetRoom(before[j % count]) - least_room);
    // Shorter where it turns around, so it gets to the other side bit by bit
    const Vector2d ahead =
        (before[(i + kReach) % count] - before[(i + count - kReach) % count]) /
        (2 * kReach * kStep);
    (*path)[i] += std::max(0.0, side) * Vector2d(-ahead.y(), ahead.x());
  }
}

Vector2d PickPlace(const std::vector<Vector3d>& route, WorldRandom* random) {
  double length = 0.0;
  for (size_t i = 1; i < route.size(); ++i)
    length += (route[i] - route[i - 1]).head<2>().norm();
  double way = random->Get(0.0, length);
  for (size_t i = 1; i < route.size(); ++i) {
    const Vector2d side = (route[i] - route[i - 1]).head<2>();
    if (way < side.norm())
      return route[i - 1].head<2>() + way * side.normalized();
    way -= side.norm();
  }
  return route.back().head<2>();
}

// Crosses the route somewhere and turns at two other places. The result is
// empty if these are no good places.
Path FindPath(const Traveler& traveler, const WorldMap& map,
              const std::vector<int>& regions, const RobotPlaces& robots,
              const GeneratedWorld& world, WorldRandom* random) {
  constexpr double kNearest = 3.0, kFarthest = 8.0;  // m, to the other places
  constexpr double kLongest = 60.0;                  // m, once around
  const Eigen::AlignedBox2d area(world.area.min().head<2>(),
                                 world.area.max().head<2>());
  std::vector<Vector2d> stops{PickPlace(world.route, random)};
  const int region = regions[map.GetNode(stops[0])];
  if (region < 0) return {};
  for (int i = 0; i < 100 && stops.size() < 3; ++i) {
    const double direction = random->Get(0.0, 2.0 * M_PI);
    const double distance = random->Get(kNearest, kFarthest);
    const Vector2d stop = stops[0] + distance * Vector2d(std::cos(direction),
                                                         std::sin(direction));
    if (area.contains(stop) && regions[map.GetNode(stop)] == region &&
        map.GetRoom(stop) > traveler.radius + 0.3)
      stops.push_back(stop);
  }
  if (stops.size() < 3) return {};

  Path corners;
  double length = 0.0;
  for (size_t i = 0; i < stops.size(); ++i) {
    const auto way = map.FindShortWay(stops[i], stops[(i + 1) % stops.size()],
                                      traveler.radius);
    if (way.empty()) return {};
    for (size_t j = 1; j < way.size(); ++j) {
      corners.push_back(way[j]);
      length += (way[j] - way[j - 1]).norm();
    }
  }
  if (length > kLongest) return {};

  // The map only knows the room at its nodes
  const double least_room = traveler.radius + map.GetStep();
  Path path = Resample(corners);
  Smooth(map, least_room, &path);
  KeepRight(map, least_room, traveler.keeps_right, &path);
  Smooth(map, least_room, &path);
  path = Resample(path);
  for (size_t i = 0; i < path.size(); ++i) {
    for (const Vector3d& robot : robots)
      if ((robot.head<2>() - path[i]).norm() < kFromRobots) return {};
    if (!area.contains(path[i]) ||
        !map.IsFree(path[i], path[(i + 1) % path.size()], traveler.radius))
      return {};
  }
  return path;
}

// Goes around on this path as fast as it can
WorldMover Travel(const Path& path, const Traveler& traveler,
                  const WorldGround& ground) {
  const int count = static_cast<int>(path.size());
  WorldMover mover;
  mover.radius = traveler.radius;
  for (int i = 0; i <= count; ++i) {
    const Vector2d& place = path[i % count];
    const double depth = ground.GetDepth(place.x(), place.y());
    mover.places.emplace_back(place.x(), place.y(), depth - traveler.height);
    const Vector2d ahead =
        path[(i + 1) % count] - path[(i + count - 1) % count];
    const double heading = std::atan2(ahead.y(), ahead.x());
    const double before = i > 0 ? mover.headings.back() : heading;
    mover.headings.push_back(before +
                             std::remainder(heading - before, 2.0 * M_PI));
  }

  std::vector<double> ways, speeds(count, traveler.speed);
  for (int i = 0; i < count; ++i) {
    ways.push_back((mover.places[i + 1] - mover.places[i]).norm());
    const double turn =
        std::abs(mover.headings[i + 1] - mover.headings[i]) / ways[i];
    if (turn < 1e-9) continue;
    const double fastest = std::min(traveler.turn_rate / turn,
                                    std::sqrt(traveler.acceleration / turn));
    for (int j : {i, (i + 1) % count}) speeds[j] = std::min(speeds[j], fastest);
  }
  // It needs some way to get faster, and slower. Twice around, because each
  // turn also counts for what is before the start.
  const auto limit = [&](int place, int other, double way) {
    speeds[place] =
        std::min(speeds[place], std::sqrt(speeds[other] * speeds[other] +
                                          2.0 * traveler.acceleration * way));
  };
  for (int i = 0; i < 2 * count; ++i)
    limit((i + 1) % count, i % count, ways[i % count]);
  for (int i = 2 * count - 1; i >= 0; --i)
    limit(i % count, (i + 1) % count, ways[i % count]);

  mover.times.push_back(0.0);
  for (int i = 0; i < count; ++i) {
    const double speed = 0.5 * (speeds[i] + speeds[(i + 1) % count]);
    mover.times.push_back(mover.times.back() + ways[i] / speed);
  }
  return mover;
}

Vector2d GetPlace(const WorldMover& mover, double time) {
  time = std::fmod(time, mover.times.back());
  const auto next =
      std::upper_bound(mover.times.begin() + 1, mover.times.end() - 1, time);
  const auto before = std::prev(next);
  const double part = (time - *before) / (*next - *before);
  const Vector3d* const place =
      &mover.places[std::distance(mover.times.begin(), before)];
  return (place[0] + part * (place[1] - place[0])).head<2>();
}

// Do they get into each other in the first minutes?
bool Meet(const WorldMover& a, const WorldMover& b) {
  constexpr double kAlone = 120.0;  // s
  Eigen::AlignedBox2d boxes[2];
  for (const Vector3d& place : a.places) boxes[0].extend(place.head<2>());
  for (const Vector3d& place : b.places) boxes[1].extend(place.head<2>());
  if (boxes[0].exteriorDistance(boxes[1]) > a.radius + b.radius) return false;
  for (double time = 0.0; time < kAlone; time += 0.05)
    if ((GetPlace(a, time) - GetPlace(b, time)).norm() < a.radius + b.radius)
      return true;
  return false;
}

}  // namespace

void AddTravelers(const Traveler& traveler, int count,
                  const std::vector<int>& models, const WorldMap& map,
                  const RobotPlaces& robots, GeneratedWorld* world) {
  constexpr int kTries = 200;
  const std::vector<int> regions = map.FindRegions(traveler.radius);
  std::vector<WorldMover>& movers = world->movers;
  for (int number = 1; number <= count; ++number) {
    const std::string name = traveler.name + std::to_string(number);
    WorldRandom random(world->seed, name);
    bool has_path = false;
    for (int i = 0; i < kTries && !has_path; ++i) {
      Path path = FindPath(traveler, map, regions, robots, *world, &random);
      if (path.empty()) continue;
      const int start = random.GetInt(0, static_cast<int>(path.size()) - 1);
      std::rotate(path.begin(), path.begin() + start, path.end());
      WorldMover mover = Travel(path, traveler, world->ground);
      mover.name = name;
      mover.model = models[(number - 1) % models.size()];
      has_path = std::none_of(
          movers.begin(), movers.end(),
          [&](const WorldMover& other) { return Meet(mover, other); });
      if (has_path) movers.push_back(std::move(mover));
    }
    if (!has_path) return;
  }
}

}  // namespace projectairsim
}  // namespace microsoft
