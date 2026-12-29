// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "sensors/distance_meter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace microsoft {
namespace projectairsim {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr TimeNano kSecond = 1000000000;
constexpr double kInfinity = std::numeric_limits<double>::infinity();

double ToRadians(double degrees) { return degrees * kPi / 180.0; }

// The rays of a cone around the x axis, in rings that are about one degree
// apart, but no more than eight
std::vector<Eigen::Vector3d> GetCone(double angle_deg) {
  std::vector<Eigen::Vector3d> directions = {Eigen::Vector3d::UnitX()};
  if (angle_deg <= 0.0) return directions;
  const double edge = 0.5 * angle_deg;
  const int rings = std::max(2, std::min(8, static_cast<int>(std::ceil(edge))));
  for (int ring = 1; ring <= rings; ++ring) {
    const double off = ToRadians(edge * ring / rings);
    const int count = 6 * ring;
    for (int i = 0; i < count; ++i) {
      const double around = 2.0 * kPi * i / count;
      directions.emplace_back(std::cos(off), std::sin(off) * std::cos(around),
                              std::sin(off) * std::sin(around));
    }
  }
  return directions;
}

}  // namespace

DistanceMeter::DistanceMeter(const DistanceSensorSettings& settings,
                             const std::string& path, const std::string& robot)
    : settings_(settings),
      directions_(GetCone(settings.beam_angle_deg)),
      hidden_(settings.hidden_objects) {
  hidden_.Add(robot);
  if (settings.report_frequency >= 0.01f)
    interval_ = static_cast<TimeNano>(kSecond / settings.report_frequency);
  origin_ = Eigen::Translation3d(settings.origin.translation_.cast<double>()) *
            settings.origin.rotation_.cast<double>().normalized();
  LaserEchoes::Settings echoes;
  echoes.range = settings.max_distance;
  echoes.range_at_10_percent = settings.range_at_10_percent;
  echoes.noise_sigma = settings.range_noise_sigma;
  echoes.noise_sigma_max = settings.range_noise_sigma_max;
  echoes_ = LaserEchoes(echoes);
  noise_.Seed(path, settings.noise_seed);
}

std::vector<DistanceSensorMessage> DistanceMeter::Measure(
    TimeNano start, TimeNano end, const MovingPlace& robot,
    Surroundings* surroundings) {
  std::vector<DistanceSensorMessage> measured;
  if (end <= start) return measured;

  std::vector<TimeNano> times;
  if (interval_ > 0) {
    for (auto time = (start / interval_ + 1) * interval_; time <= end;
         time += interval_) {
      times.push_back(time);
    }
  } else {
    times.push_back(end);
  }
  if (times.empty()) return measured;

  std::vector<Eigen::Isometry3d> places;
  std::vector<Ray> rays;
  rays.reserve(times.size() * directions_.size());
  for (const auto time : times) {
    Ray ray;
    ray.farthest = settings_.max_distance;
    ray.still_to_come =
        static_cast<double>(end - time) / static_cast<double>(end - start);
    places.push_back(robot.Get(ray.still_to_come) * origin_);
    ray.from = places.back().translation();
    for (const auto& direction : directions_) {
      ray.direction = (places.back().linear() * direction).normalized();
      rays.push_back(ray);
    }
  }
  const auto hits = surroundings->Look(rays, &hidden_);

  for (size_t i = 0; i < times.size(); ++i) {
    const auto& place = places[i];
    measured.emplace_back(
        times[i], GetDistance(rays, hits, i),
        Pose(place.translation().cast<float>(),
             Eigen::Quaterniond(place.linear()).cast<float>()),
        settings_.min_distance, settings_.max_distance,
        static_cast<float>(ToRadians(settings_.beam_angle_deg)));
  }
  return measured;
}

float DistanceMeter::GetDistance(const std::vector<Ray>& rays,
                                 const std::vector<RayHit>& hits,
                                 size_t measurement) {
  // The nearest thing that sends enough light back counts. All random numbers
  // are taken whatever is there, so the errors do not depend on it.
  double nearest = kInfinity, strength = 0.0;
  const size_t first = measurement * directions_.size();
  for (size_t i = first; i < first + directions_.size(); ++i) {
    const double echo = LaserEchoes::GetStrength(rays[i], hits[i]);
    const bool is_seen = echoes_.IsSeen(hits[i].distance, echo, &noise_);
    if (hits[i].thing >= 0 && is_seen && hits[i].distance < nearest) {
      nearest = hits[i].distance;
      strength = echo;
    }
  }
  const double distance = echoes_.AddError(
      std::min<double>(nearest, settings_.max_distance), strength, &noise_);
  if (nearest == kInfinity || distance > settings_.max_distance)
    return std::numeric_limits<float>::infinity();
  return distance < settings_.min_distance ? 0.0f
                                           : static_cast<float>(distance);
}

}  // namespace projectairsim
}  // namespace microsoft
