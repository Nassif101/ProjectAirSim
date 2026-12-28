// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_paths.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

#include "core_sim/math_utils.hpp"
#include "model_builder.hpp"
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

// How much room somebody needs on the way, and to turn around. What is long
// swings out in every bend.
double GetRoomToPass(const Traveler& traveler) {
  return traveler.radius + (traveler.half_length > 0.0 ? 0.2 : 0.0);
}

double GetRoomToTurn(const Traveler& traveler) {
  return std::max(traveler.radius + 0.3,
                  std::hypot(traveler.radius, traveler.half_length) + 0.1);
}

// Crosses the route somewhere and turns at two other places. The result is
// empty if these are no good places.
Path FindPath(const Traveler& traveler, const WorldMap& map,
              const std::vector<int>& regions, const RobotPlaces& robots,
              const GeneratedWorld& world, WorldRandom* random) {
  constexpr double kNearest = 3.0;  // m, to the other places
  // The route also goes where only somebody small gets through, and what is
  // long cannot turn everywhere
  std::vector<Vector2d> stops;
  int region = -1;
  for (int i = 0; i < 100 && stops.empty(); ++i) {
    const Vector2d stop = PickPlace(world.route, random);
    if (!map.GetArea().contains(stop)) continue;
    region = regions[map.GetNode(stop)];
    if (region >= 0 && (traveler.half_length == 0.0 ||
                        map.GetRoom(stop) > GetRoomToTurn(traveler)))
      stops.push_back(stop);
  }
  if (stops.empty()) return {};
  for (int i = 0; i < 100 && stops.size() < 3; ++i) {
    const double direction = random->Get(0.0, 2.0 * M_PI);
    const double distance = random->Get(kNearest, traveler.reach);
    const Vector2d stop = stops[0] + distance * Vector2d(std::cos(direction),
                                                         std::sin(direction));
    if (map.GetArea().contains(stop) && regions[map.GetNode(stop)] == region &&
        map.GetRoom(stop) > GetRoomToTurn(traveler))
      stops.push_back(stop);
  }
  if (stops.size() < 3) return {};

  Path corners;
  double length = 0.0;
  for (size_t i = 0; i < stops.size(); ++i) {
    const auto way = map.FindShortWay(stops[i], stops[(i + 1) % stops.size()],
                                      GetRoomToPass(traveler));
    if (way.empty()) return {};
    for (size_t j = 1; j < way.size(); ++j) {
      corners.push_back(way[j]);
      length += (way[j] - way[j - 1]).norm();
    }
  }
  if (length > 7.5 * traveler.reach) return {};

  // The map only knows the room at its nodes
  const double least_room =
      std::max(traveler.radius + map.GetStep(), GetRoomToPass(traveler));
  Path path = Resample(corners);
  Smooth(map, least_room, &path);
  KeepRight(map, least_room, traveler.keeps_right, &path);
  Smooth(map, least_room, &path);
  path = Resample(path);
  for (size_t i = 0; i < path.size(); ++i) {
    for (const Vector3d& robot : robots)
      if ((robot.head<2>() - path[i]).norm() < kFromRobots) return {};
    if (!map.GetArea().contains(path[i]) ||
        !map.IsFree(path[i], path[(i + 1) % path.size()], traveler.radius))
      return {};
  }
  return path;
}

// Puts a vehicle on its wheels at this place
void AddStand(const Vector2d& place, double heading, const Traveler& traveler,
              const GeneratedWorld& world, WorldMover* mover) {
  const Vector2d ahead =
      0.5 * traveler.wheelbase * GetHeading(heading).head<2>();
  const Vector2d right =
      0.5 * traveler.track * GetHeading(heading + 0.5 * M_PI).head<2>();
  const auto get_depth = [&](const Vector2d& wheel) {
    return world.GetFloor(place.x() + wheel.x(), place.y() + wheel.y());
  };
  const double front_right = get_depth(ahead + right);
  const double front_left = get_depth(ahead - right);
  const double back_right = get_depth(right - ahead);
  const double back_left = get_depth(-ahead - right);
  const double front = 0.5 * (front_right + front_left);
  const double back = 0.5 * (back_right + back_left);
  mover->places.emplace_back(place.x(), place.y(), 0.5 * (front + back));
  mover->pitches.push_back(std::atan2(back - front, traveler.wheelbase));
  mover->rolls.push_back(
      std::atan2(0.5 * (front_right + back_right - front_left - back_left),
                 traveler.track));
}

// Goes around on this path as fast as it can
WorldMover Travel(const Path& path, const Traveler& traveler,
                  const GeneratedWorld& world) {
  const int count = static_cast<int>(path.size());
  WorldMover mover;
  mover.radius = std::hypot(traveler.radius, traveler.half_length);
  mover.half_width = traveler.radius;
  for (int i = 0; i <= count; ++i) {
    const Vector2d& place = path[i % count];
    const Vector2d ahead =
        path[(i + 1) % count] - path[(i + count - 1) % count];
    const double heading = std::atan2(ahead.y(), ahead.x());
    const double before = i > 0 ? mover.headings.back() : heading;
    // Half a circle always goes to the right, whatever the last digits say
    double turn = std::remainder(heading - before, 2.0 * M_PI);
    if (turn < 1e-6 - M_PI) turn += 2.0 * M_PI;
    mover.headings.push_back(before + turn);
    if (traveler.wheelbase > 0.0) {
      AddStand(place, heading, traveler, world, &mover);
    } else {
      const double depth = world.GetFloor(place.x(), place.y());
      mover.places.emplace_back(place.x(), place.y(), depth - traveler.height);
    }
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

// Everything of a mover is close to the line between these two places
struct Body {
  Vector2d back, front;
};

Body GetBody(const WorldMover& mover, double time) {
  time = std::fmod(time, mover.times.back());
  const auto next =
      std::upper_bound(mover.times.begin() + 1, mover.times.end() - 1, time);
  const double before = *std::prev(next);
  const double part = (time - before) / (*next - before);
  const auto i = std::distance(mover.times.begin(), next);
  const Vector3d place =
      mover.places[i - 1] + part * (mover.places[i] - mover.places[i - 1]);
  const double heading = mover.headings[i - 1] +
                         part * (mover.headings[i] - mover.headings[i - 1]);
  const double reach = std::sqrt(std::max(
      0.0, mover.radius * mover.radius - mover.half_width * mover.half_width));
  const Vector2d ahead = reach * GetHeading(heading).head<2>();
  return {place.head<2>() - ahead, place.head<2>() + ahead};
}

// m, 0 if their lines cross
double GetDistance(const Body& a, const Body& b) {
  // Is it on the right side of that line, or on the left one?
  const auto get_side = [](const Body& body, const Vector2d& place) {
    const Vector2d ahead = body.front - body.back, there = place - body.back;
    return ahead.x() * there.y() - ahead.y() * there.x();
  };
  if (get_side(a, b.back) * get_side(a, b.front) < 0.0 &&
      get_side(b, a.back) * get_side(b, a.front) < 0.0)
    return 0.0;
  return std::min({GetDistanceToLine(a.back, a.front, b.back),
                   GetDistanceToLine(a.back, a.front, b.front),
                   GetDistanceToLine(b.back, b.front, a.back),
                   GetDistanceToLine(b.back, b.front, a.front)});
}

// What is long swings out where it turns. Is there enough room everywhere?
bool Fits(const WorldMover& mover, const WorldMap& map,
          const RobotPlaces& robots) {
  constexpr double kLeft = 0.05;  // m, on all sides
  if (mover.half_width == mover.radius) return true;
  for (double time : mover.times) {
    const Body body = GetBody(mover, time);
    for (const Vector3d& robot : robots)
      if (GetDistanceToLine(body.back, body.front, robot.head<2>()) <
          kFromRobots)
        return false;
    const Vector2d ahead = (body.front - body.back).normalized();
    const Vector2d side = mover.half_width * Vector2d(-ahead.y(), ahead.x());
    const Vector2d corners[] = {body.front + side, body.front - side,
                                body.back - side, body.back + side};
    for (int i = 0; i < 4; ++i)
      if (!map.IsFree(corners[i], corners[(i + 1) % 4], kLeft)) return false;
  }
  return true;
}

// Do they come closer to each other than this in the first seconds?
bool Meet(const WorldMover& a, const WorldMover& b, double room,
          double seconds) {
  Eigen::AlignedBox2d boxes[2];
  for (const Vector3d& place : a.places) boxes[0].extend(place.head<2>());
  for (const Vector3d& place : b.places) boxes[1].extend(place.head<2>());
  if (boxes[0].exteriorDistance(boxes[1]) > a.radius + b.radius + room)
    return false;
  for (double time = 0.0; time < seconds; time += 0.05)
    if (GetDistance(GetBody(a, time), GetBody(b, time)) <
        a.half_width + b.half_width + room)
      return true;
  return false;
}

// So many of them on the same way. All need the same time for one round, so
// they never meet if there is enough room between them.
std::vector<WorldMover> Spread(const Path& way, const Traveler& traveler,
                               int count, double start,
                               const GeneratedWorld& world) {
  const std::vector<double> times = Travel(way, traveler, world).times;
  std::vector<WorldMover> movers;
  for (int i = 0; i < count; ++i) {
    const double time =
        std::fmod(start + double(i) / count, 1.0) * times.back();
    Path path = way;
    const auto place = std::upper_bound(times.begin(), times.end() - 1, time);
    std::rotate(path.begin(), path.begin() + (place - times.begin() - 1),
                path.end());
    movers.push_back(Travel(path, traveler, world));
  }
  return movers;
}

bool HaveRoom(const std::vector<WorldMover>& movers) {
  constexpr double kBetween = 2.0;  // m, from one to the next
  for (size_t i = 1; i < movers.size(); ++i)
    if (Meet(movers[i - 1], movers[i], kBetween, movers[i].times.back()))
      return false;
  return movers.size() < 2 || !Meet(movers.back(), movers.front(), kBetween,
                                    movers.front().times.back());
}

}  // namespace

int AddTravelers(const Traveler& traveler, int count,
                 const std::vector<int>& models, const WorldMap& map,
                 const RobotPlaces& robots, GeneratedWorld* world) {
  constexpr int kTries = 200;
  constexpr double kAlone = 120.0;  // s
  const std::vector<int> regions = map.FindRegions(GetRoomToPass(traveler));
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
      WorldMover mover = Travel(path, traveler, *world);
      mover.name = name;
      mover.model = models[(number - 1) % models.size()];
      has_path = Fits(mover, map, robots) &&
                 std::none_of(movers.begin(), movers.end(),
                              [&](const WorldMover& other) {
                                return Meet(mover, other, 0.0, kAlone);
                              });
      if (has_path) movers.push_back(std::move(mover));
    }
    if (!has_path) return number - 1;
  }
  return count;
}

int AddTraffic(const Traveler& traveler, int count,
               const std::vector<int>& models,
               const std::vector<Vector2d>& road, const RobotPlaces& robots,
               GeneratedWorld* world) {
  WorldRandom random(world->seed, "traffic");
  const int first = random.GetInt(0, 1);
  int number = 0;
  for (int side : {first, 1 - first}) {
    // A half of them, or one more
    int many = side == first ? (count + 1) / 2 : count / 2;
    Path middle = road;
    if (side == 1) std::reverse(middle.begin(), middle.end());
    Path lane;
    for (size_t i = 0; i < middle.size(); ++i) {
      const Vector2d ahead = middle[(i + 1) % middle.size()] -
                             middle[(i + middle.size() - 1) % middle.size()];
      const Vector2d right = Vector2d(-ahead.y(), ahead.x()).normalized();
      lane.push_back(middle[i] + traveler.keeps_right * right);
    }
    const bool is_free =
        std::none_of(robots.begin(), robots.end(), [&](const Vector3d& robot) {
          return std::any_of(lane.begin(), lane.end(),
                             [&](const Vector2d& place) {
                               return (robot.head<2>() - place).norm() <
                                      kFromRobots + traveler.radius;
                             });
        });
    if (!is_free) continue;

    const double start = random.Get(0.0, 1.0);
    auto movers = Spread(lane, traveler, many, start, *world);
    while (!HaveRoom(movers))
      movers = Spread(lane, traveler, --many, start, *world);
    for (WorldMover& mover : movers) {
      mover.model = models[number % models.size()];
      mover.name = world->models[mover.model].name + std::to_string(++number);
      world->movers.push_back(std::move(mover));
    }
  }
  return number;
}

}  // namespace projectairsim
}  // namespace microsoft
