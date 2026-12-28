// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "sensors/laser_echoes.hpp"

#include <algorithm>
#include <cmath>

namespace microsoft {
namespace projectairsim {

namespace {

// How much light the surfaces give back for which data sheets tell the range
constexpr double kBrightSurface = 0.8;
constexpr double kDarkSurface = 0.1;

// No two echoes are the same, so there is no sharp limit: a sensor sees 90 % of
// the echoes that have the needed strength, which is what data sheets mean by a
// range, and 50 % of those that have kHalfSeen of it.
constexpr double kEchoNoise = 0.22;
constexpr double kHalfSeen = 1.0 - 1.2816 * kEchoNoise;

}  // namespace

LaserEchoes::LaserEchoes(const Settings& settings) : settings_(settings) {
  if (settings.range_at_10_percent > 0.0 &&
      settings.range_at_10_percent < settings.range) {
    weakening_ = std::log(kBrightSurface / kDarkSurface) /
                 std::log(settings.range / settings.range_at_10_percent);
  }
  dark_range_ = settings.range_at_10_percent > 0.0
                    ? settings.range_at_10_percent
                    : settings.range * std::sqrt(kDarkSurface / kBrightSurface);
}

double LaserEchoes::GetStrength(const Ray& ray, const RayHit& hit) {
  if (hit.thing < 0) return 0.0;
  const double straightness = -ray.direction.dot(hit.normal.cast<double>());
  return hit.reflectivity * std::max(0.0, std::min(1.0, straightness));
}

bool LaserEchoes::IsSeen(double distance, double strength,
                         SensorNoise* noise) const {
  if (settings_.range_at_10_percent <= 0.0) return true;
  const double needed = GetNeededStrength(distance);
  const double error = kEchoNoise * std::min(strength, needed) * noise->Next();
  return strength + error >= needed * kHalfSeen;
}

double LaserEchoes::AddError(double distance, double strength,
                             SensorNoise* noise) const {
  if (settings_.noise_sigma <= 0.0 && settings_.noise_sigma_max <= 0.0)
    return distance;
  const double sigma = GetSigma(distance, strength);
  return std::max(0.0, distance + sigma * noise->Next());
}

double LaserEchoes::GetNeededStrength(double distance) const {
  return kBrightSurface * std::pow(distance / settings_.range, weakening_);
}

double LaserEchoes::GetSigma(double distance, double strength) const {
  // Four times as much at twice the distance, and half as much if a surface
  // gives back twice as much. That fits the curves in data sheets.
  const double part = distance / dark_range_;
  const double weakness = std::min(1.0, part * part * kDarkSurface / strength);
  return settings_.noise_sigma +
         (settings_.noise_sigma_max - settings_.noise_sigma) * weakness;
}

}  // namespace projectairsim
}  // namespace microsoft
