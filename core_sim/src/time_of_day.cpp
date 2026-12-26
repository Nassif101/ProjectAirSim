// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/time_of_day.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <string>

#include "core_sim/earth_celestial.hpp"
#include "core_sim/transforms/transform_utils.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

constexpr int kHour = 3600;  // s

// Since 1970, for a time without a time zone
int64_t ToSeconds(std::tm time) {
#ifdef _WIN32
  return _mkgmtime(&time);
#else
  return timegm(&time);
#endif
}

std::string ToText(int64_t seconds) {
  const auto time = static_cast<std::time_t>(seconds);
  std::tm parts = {};
#ifdef _WIN32
  gmtime_s(&parts, &time);
#else
  gmtime_r(&time, &parts);
#endif
  std::ostringstream text;
  text << std::put_time(&parts, TimeOfDay::kFormat);
  return text.str();
}

Vector3 GetDirection(const EarthCelestial::CelestialLocalCoord& place) {
  const double azimuth = TransformUtils::ToRadians(place.azimuth);
  const double altitude = TransformUtils::ToRadians(place.altitude);
  return Eigen::Vector3d(std::cos(altitude) * std::cos(azimuth),
                         std::cos(altitude) * std::sin(azimuth),
                         -std::sin(altitude))
      .cast<float>();
}

}  // namespace

bool TimeOfDay::Set(const std::string& text, const std::string& format,
                    bool is_summer_time, TimeNano now, double speed) {
  std::tm time = {};
  // The mark makes sure that nothing is missing and that nothing is left over
  std::istringstream stream(text + "|");
  stream >> std::get_time(&time, (format + " |").c_str());
  if (stream.fail()) return false;

  const int64_t seconds = ToSeconds(time);
  if (seconds < 0) return false;  // the formulas start in 1970

  is_set_ = true;
  is_summer_time_ = is_summer_time;
  start_ = seconds;
  sim_start_ = now;
  speed_ = speed;
  return true;
}

void TimeOfDay::Stop(TimeNano now) {
  start_ = GetSeconds(now);
  speed_ = 0;
}

std::string TimeOfDay::GetText(TimeNano now) const {
  return is_set_ ? ToText(GetSeconds(now)) : "";
}

SunAndMoon TimeOfDay::GetSunAndMoon(TimeNano now) const {
  const double ahead =
      place_.longitude / 15 * kHour + (is_summer_time_ ? kHour : 0);
  const auto world_time =
      static_cast<uint64_t>(std::max(0.0, GetSeconds(now) - ahead));

  SunAndMoon sky;
  sky.to_sun = GetDirection(EarthCelestial::getSunCoordinates(
      world_time, place_.latitude, place_.longitude));
  sky.to_moon = GetDirection(EarthCelestial::getMoonCoordinates(
      world_time, place_.latitude, place_.longitude));
  sky.lit_moon =
      static_cast<float>(EarthCelestial::getMoonPhase(world_time).fraction);
  return sky;
}

int64_t TimeOfDay::GetSeconds(TimeNano now) const {
  return start_ + std::llround((now - sim_start_) / 1e9 * speed_);
}

}  // namespace projectairsim
}  // namespace microsoft
