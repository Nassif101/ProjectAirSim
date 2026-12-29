// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "sensors/sky_view.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector3d;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegrees = kPi / 180.0;

// Satellites that fly on a few circles around the Earth, evenly spread
struct System {
  int circles;
  int on_each_circle;
  double lean;    // degrees, how far the circles lean against the equator
  double radius;  // km
};
constexpr System kSystems[] = {{6, 4, 55.0, 26560.0},   // GPS
                               {3, 8, 56.0, 29600.0},   // Galileo
                               {3, 8, 64.8, 25510.0},   // GLONASS
                               {3, 8, 55.0, 27906.0}};  // BeiDou

constexpr double kEarthRadius = 6371.0;     // km
constexpr double kEarthPull = 398600.4418;  // km^3/s^2, what keeps them there
constexpr double kEarthSpin = 7.292115e-5;  // rad/s
constexpr double kLowest = 10.0;  // degrees, receivers do not use lower ones

// Signals that lose more than this are too weak (dB)
constexpr double kMostLoss = 25.0;
// What a bunch of leaves takes away. It makes about 11 dB for a whole tree.
constexpr double kLeafLoss = 2.0;   // dB
constexpr double kEchoLoss = 15.0;  // dB, what a wall does not send back

constexpr double kFarthest = 1000.0;    // m, nothing farther away is in the way
constexpr double kFarthestWall = 50.0;  // m, that sends echoes
constexpr double kLongestEcho = 100.0;  // m, from the GPS to the wall

// If a GPS hears a satellite directly and from a wall, it mostly notices what
// comes later than this
constexpr double kLatestMix = 15.0;     // m
constexpr double kWaveLength = 0.1903;  // m, of the signals

// It needs satellites in different directions. If its errors get this many
// times larger than those of the distances, it does not tell a position.
constexpr double kWorstDilution = 25.0;

// What sends signals back: endless, but a ray tells whether it really is there
struct Wall {
  Vector3d normal;  // to the side where the GPS is
  double distance;  // m, from the GPS
};

std::vector<Wall> FindWalls(const Vector3d& place, Surroundings* surroundings,
                            HiddenThings* hidden) {
  constexpr int kDirections = 24;
  constexpr double kUpright = 0.2;
  std::vector<Ray> rays;
  // The steeper ones find houses behind low things
  for (const double tilt : {5.0 * kDegrees, 35.0 * kDegrees}) {
    for (int i = 0; i < kDirections; ++i) {
      const double angle = 2.0 * kPi * i / kDirections;
      Ray ray;
      ray.from = place;
      ray.direction =
          Vector3d(std::cos(tilt) * std::cos(angle),
                   std::cos(tilt) * std::sin(angle), -std::sin(tilt));
      ray.farthest = kFarthestWall;
      rays.push_back(ray);
    }
  }
  const auto hits = surroundings->Look(rays, hidden);

  std::vector<Wall> walls;
  for (size_t i = 0; i < rays.size(); ++i) {
    if (hits[i].thing < 0 || hits[i].is_leaf ||
        std::abs(hits[i].normal.z()) > kUpright)
      continue;
    Wall wall;
    wall.normal = hits[i].normal.cast<double>().normalized();
    wall.distance = -hits[i].distance * rays[i].direction.dot(wall.normal);
    const bool is_known =
        std::any_of(walls.begin(), walls.end(), [&wall](const Wall& other) {
          return wall.normal.dot(other.normal) > 0.9999 &&
                 std::abs(wall.distance - other.distance) < 0.05;
        });
    if (!is_known) walls.push_back(wall);
  }
  return walls;
}

// How much leaves and walls take away from each signal that comes straight from
// a satellite (dB)
std::vector<double> GetLosses(const std::vector<Vector3d>& satellites,
                              const Vector3d& place, Surroundings* surroundings,
                              HiddenThings* hidden) {
  std::vector<double> losses(satellites.size(), 0.0);
  struct Path {
    size_t satellite;
    Ray ray;
  };
  std::vector<Path> paths(satellites.size());
  for (size_t i = 0; i < satellites.size(); ++i) {
    paths[i].satellite = i;
    paths[i].ray.from = place;
    paths[i].ray.direction = satellites[i];
    paths[i].ray.farthest = kFarthest;
  }
  // Behind leaves they go on
  while (!paths.empty()) {
    std::vector<Ray> rays;
    for (const Path& path : paths) rays.push_back(path.ray);
    const auto hits = surroundings->Look(rays, hidden);
    std::vector<Path> longer;
    for (size_t i = 0; i < paths.size(); ++i) {
      if (hits[i].thing < 0) continue;
      double& loss = losses[paths[i].satellite];
      loss +=
          hits[i].is_leaf ? kLeafLoss : std::numeric_limits<double>::infinity();
      if (loss > kMostLoss) continue;
      constexpr double kBehind = 0.01;  // m
      paths[i].ray.from += (hits[i].distance + kBehind) * rays[i].direction;
      longer.push_back(paths[i]);
    }
    paths = std::move(longer);
  }
  return losses;
}

// How much longer the way of each signal is if it comes from the closest wall
// that sends it to the GPS (m), or 0 if there is no such wall
std::vector<double> GetDetours(const std::vector<Vector3d>& satellites,
                               const Vector3d& place,
                               Surroundings* surroundings,
                               HiddenThings* hidden) {
  struct Echo {
    size_t satellite;
    const Wall* wall;
    Ray ray;  // from the GPS to the wall and later from there to the satellite
    double detour;
  };
  // A flat wall works as a mirror
  std::vector<Echo> echoes;
  const auto walls = FindWalls(place, surroundings, hidden);
  for (size_t i = 0; i < satellites.size(); ++i) {
    for (const Wall& wall : walls) {
      const double facing = satellites[i].dot(wall.normal);
      if (facing * kLongestEcho < wall.distance) continue;
      Echo echo;
      echo.satellite = i;
      echo.wall = &wall;
      echo.ray.from = place;
      echo.ray.direction =
          (satellites[i] - 2.0 * facing * wall.normal).normalized();
      echo.ray.farthest = kLongestEcho + 1.0;
      echo.detour = 2.0 * wall.distance * facing;
      echoes.push_back(echo);
    }
  }
  const auto look = [&]() {
    std::vector<Ray> rays;
    for (const Echo& echo : echoes) rays.push_back(echo.ray);
    return surroundings->Look(rays, hidden);
  };

  auto hits = look();
  std::vector<Echo> on_walls;
  for (size_t i = 0; i < echoes.size(); ++i) {
    Echo echo = echoes[i];
    const double facing = -echo.ray.direction.dot(echo.wall->normal);
    const double distance = echo.wall->distance / facing;
    if (hits[i].thing < 0 || std::abs(hits[i].distance - distance) > 0.1 ||
        hits[i].normal.cast<double>().dot(echo.wall->normal) < 0.99)
      continue;
    echo.ray.from +=
        hits[i].distance * echo.ray.direction + 0.01 * echo.wall->normal;
    echo.ray.direction = satellites[echo.satellite];
    echo.ray.farthest = kFarthest;
    on_walls.push_back(echo);
  }
  echoes = std::move(on_walls);

  hits = look();
  std::vector<double> detours(satellites.size(), 0.0);
  for (size_t i = 0; i < echoes.size(); ++i) {
    if (hits[i].thing >= 0) continue;
    double& detour = detours[echoes[i].satellite];
    if (detour == 0.0 || echoes[i].detour < detour) detour = echoes[i].detour;
  }
  return detours;
}

// Where the errors of the distances to the satellites lead (least squares).
// The fourth number is for the clock of the GPS, which is also unknown.
struct Solution {
  bool is_there = false;
  // How far each number spreads if the distances are off by 1 m
  Eigen::Vector4d spread = Eigen::Vector4d::Zero();
  Eigen::Vector4d error = Eigen::Vector4d::Zero();  // m
};

Solution Solve(const std::vector<SatelliteSignal>& signals) {
  Eigen::Matrix4d sum = Eigen::Matrix4d::Zero();
  Eigen::Vector4d errors = Eigen::Vector4d::Zero();
  for (const SatelliteSignal& signal : signals) {
    // The weaker a signal is, the less exact and the less important it is
    const double weight = std::pow(10.0, -signal.loss / 10.0);
    Eigen::Vector4d change;  // of the distance if a number changes
    change << -signal.direction, 1.0;
    sum += weight * change * change.transpose();
    errors += weight * signal.error * change;
  }
  Solution solution;
  Eigen::Matrix4d inverse;
  sum.computeInverseWithCheck(inverse, solution.is_there);
  if (!solution.is_there) return solution;
  solution.spread = inverse.diagonal().cwiseMax(0.0).cwiseSqrt();
  solution.error = inverse * errors;
  return solution;
}

}  // namespace

GpsReception SkyView::Look(const GeoPoint& geo_point, double time,
                           const Vector3d& place, Surroundings* surroundings) {
  const auto satellites = GetSatellites(geo_point, time);
  return FindPosition(satellites, GetSignals(satellites, place, surroundings));
}

std::vector<Vector3d> SkyView::GetSatellites(const GeoPoint& geo_point,
                                             double time) {
  // North, east and down at this place, seen from the middle of the Earth. From
  // there, x points to the equator at 0 degrees and z to the North Pole.
  const double latitude = geo_point.latitude * kDegrees;
  const double longitude = geo_point.longitude * kDegrees;
  Eigen::Matrix3d axes;
  axes = Eigen::AngleAxisd(longitude, Vector3d::UnitZ()) *
         Eigen::AngleAxisd(-latitude - 0.5 * kPi, Vector3d::UnitY());

  std::vector<Vector3d> satellites;
  for (size_t i = 0; i < std::size(kSystems); ++i) {
    const System& system = kSystems[i];
    const double speed =
        std::sqrt(kEarthPull / std::pow(system.radius, 3.0));  // rad/s
    for (int circle = 0; circle < system.circles; ++circle) {
      // Where it crosses the equator. The Earth turns below it. The systems
      // start 30 degrees apart, so that they do not fly side by side.
      const double crossing =
          (30.0 * i + 360.0 * circle / system.circles) * kDegrees -
          kEarthSpin * time;
      for (int number = 0; number < system.on_each_circle; ++number) {
        const double angle =
            (20.0 * i + 360.0 * number / system.on_each_circle +
             360.0 * circle / (system.circles * system.on_each_circle)) *
                kDegrees +
            speed * time;
        const Vector3d satellite =
            Eigen::AngleAxisd(crossing, Vector3d::UnitZ()) *
            (Eigen::AngleAxisd(system.lean * kDegrees, Vector3d::UnitX()) *
             (system.radius * Vector3d(std::cos(angle), std::sin(angle), 0.0)));
        const Vector3d direction =
            (axes.transpose() * satellite + kEarthRadius * Vector3d::UnitZ())
                .normalized();
        if (-direction.z() > std::sin(kLowest * kDegrees))
          satellites.push_back(direction);
      }
    }
  }
  return satellites;
}

std::vector<SatelliteSignal> SkyView::GetSignals(
    const std::vector<Vector3d>& satellites, const Vector3d& place,
    Surroundings* surroundings) {
  const auto losses = GetLosses(satellites, place, surroundings, &hidden_);
  const auto detours = GetDetours(satellites, place, surroundings, &hidden_);
  std::vector<SatelliteSignal> signals;
  for (size_t i = 0; i < satellites.size(); ++i) {
    SatelliteSignal signal;
    signal.direction = satellites[i];
    if (losses[i] <= kMostLoss) {
      // The echo mixes with the direct signal. Whether this makes the way seem
      // longer or shorter depends on how their waves meet.
      signal.loss = losses[i];
      signal.error = std::pow(10.0, -kEchoLoss / 20.0) *
                     std::min(detours[i], kLatestMix) *
                     std::cos(2.0 * kPi * detours[i] / kWaveLength);
    } else if (detours[i] > 0.0) {
      // The GPS does not know that this is only the echo
      signal.loss = kEchoLoss;
      signal.error = detours[i];
    } else {
      continue;
    }
    signals.push_back(signal);
  }
  return signals;
}

GpsReception SkyView::FindPosition(
    const std::vector<Vector3d>& satellites,
    const std::vector<SatelliteSignal>& signals) {
  GpsReception reception;
  reception.satellites = static_cast<int>(signals.size());
  const Solution found = Solve(signals);
  if (!found.is_there || found.spread.head<3>().norm() > kWorstDilution)
    return reception;
  std::vector<SatelliteSignal> all(satellites.size());
  for (size_t i = 0; i < satellites.size(); ++i)
    all[i].direction = satellites[i];
  const Solution best = Solve(all);
  if (!best.is_there) return reception;
  reception.has_fix = true;
  reception.stretch =
      found.spread.head<3>().cwiseQuotient(best.spread.head<3>());
  reception.error = found.error.head<3>();
  return reception;
}

}  // namespace projectairsim
}  // namespace microsoft
