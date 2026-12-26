// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_TIME_OF_DAY_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_TIME_OF_DAY_HPP_

#include <cstdint>
#include <string>

#include "core_sim/clock.hpp"
#include "core_sim/earth_utils.hpp"
#include "core_sim/math_utils.hpp"

namespace microsoft {
namespace projectairsim {

// What gives light from the sky. The directions are in NED and have the
// length 1.
struct SunAndMoon {
  Vector3 to_sun;
  Vector3 to_moon;
  float lit_moon = 0;  // 1 at full moon
};

// The time of day at a place, for worlds in which a day can pass. It is the
// time of the sun there, which is highest at about 12 o'clock, not that of a
// time zone.
class TimeOfDay {
 public:
  static constexpr const char* kFormat = "%Y-%m-%d %H:%M:%S";

  explicit TimeOfDay(const GeoPoint& place) : place_(place) {}

  // In summer time, clocks are an hour ahead of the sun. From the time `now` of
  // the simulation on, the time of day passes `speed` times as fast as that
  // one. Changes nothing and returns false if the text is no time in this
  // format.
  bool Set(const std::string& text, const std::string& format,
           bool is_summer_time, TimeNano now, double speed = 0);

  // From now on, no time passes
  void Stop(TimeNano now);

  // What a clock at the place shows, in the format from above
  std::string GetText(TimeNano now) const;

  SunAndMoon GetSunAndMoon(TimeNano now) const;

 private:
  int64_t GetSeconds(TimeNano now) const;  // since 1970, of the place's clock

  GeoPoint place_;
  bool is_set_ = false;
  bool is_summer_time_ = false;
  int64_t start_ = 0;       // s since 1970, of the place's clock
  TimeNano sim_start_ = 0;  // the time of the simulation then
  double speed_ = 0;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_TIME_OF_DAY_HPP_
