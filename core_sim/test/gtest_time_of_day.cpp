// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <string>

#include "core_sim/time_of_day.hpp"
#include "core_sim/transforms/transform_utils.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

using projectairsim::GeoPoint;
using projectairsim::TimeOfDay;
using projectairsim::TransformUtils;
using projectairsim::Vector3;

namespace {

constexpr TimeNano kSecond = 1000000000;

// Degrees between a direction in NED and one as astronomers give it
double GetAngle(const Vector3& direction, double azimuth, double altitude) {
  const double a = TransformUtils::ToRadians(azimuth);
  const double h = TransformUtils::ToRadians(altitude);
  const Eigen::Vector3d expected(std::cos(h) * std::cos(a),
                                 std::cos(h) * std::sin(a), -std::sin(h));
  const double cosine = direction.cast<double>().dot(expected);
  return TransformUtils::ToDegrees(std::acos(std::clamp(cosine, -1.0, 1.0)));
}

}  // namespace

// The expected values are from the program PyEphem, without the bending of
// light in the air
TEST(TimeOfDay, KnowsWhereSunAndMoonAre) {
  struct Example {
    double latitude, longitude;
    std::string time;
    double sun_azimuth, sun_altitude;
    double moon_azimuth, moon_altitude, lit_moon;
  };
  for (const Example& example : {
           Example{53.55, 10.0, "2026-06-21 12:00:00", 179.17, 59.88, 94.04,
                   2.31, 0.455},
           Example{53.55, 10.0, "2026-06-21 21:00:00", 319.05, -3.58, 231.38,
                   21.56, 0.494},
           Example{47.641468, -122.140165, "2026-12-24 12:00:00", 180.07, 18.95,
                   348.45, -16.71, 0.990},
           Example{47.641468, -122.140165, "2026-03-03 04:00:00", 68.95, -26.78,
                   248.55, 25.62, 1.000},
           Example{-33.9, 151.2, "2026-01-15 09:00:00", 85.58, 46.58, 358.71,
                   83.24, 0.138},
           Example{1.3, 103.8, "2026-08-20 19:30:00", 283.72, -20.82, 217.37,
                   54.73, 0.540},
       }) {
    SCOPED_TRACE(example.time);
    TimeOfDay time(GeoPoint(example.latitude, example.longitude, 0));
    ASSERT_TRUE(time.Set(example.time, TimeOfDay::kFormat, false, 0));

    const auto sky = time.GetSunAndMoon(0);

    EXPECT_NEAR(sky.to_sun.norm(), 1, 1e-5);
    EXPECT_NEAR(sky.to_moon.norm(), 1, 1e-5);
    // The sun itself is 0.5 degrees wide
    EXPECT_LT(GetAngle(sky.to_sun, example.sun_azimuth, example.sun_altitude),
              0.3);
    // The formula leaves out the smaller movements of the moon (2 degrees) and
    // that nobody sees it from the middle of the Earth (1 degree)
    EXPECT_LT(
        GetAngle(sky.to_moon, example.moon_azimuth, example.moon_altitude), 3);
    EXPECT_NEAR(sky.lit_moon, example.lit_moon, 0.02);
  }
}

TEST(TimeOfDay, IsAnHourAheadInSummerTime) {
  TimeOfDay summer(GeoPoint(53.55, 10.0, 0));
  TimeOfDay winter(GeoPoint(53.55, 10.0, 0));
  ASSERT_TRUE(summer.Set("2026-06-21 13:00:00", TimeOfDay::kFormat, true, 0));
  ASSERT_TRUE(winter.Set("2026-06-21 12:00:00", TimeOfDay::kFormat, false, 0));

  EXPECT_EQ(summer.GetSunAndMoon(0).to_sun, winter.GetSunAndMoon(0).to_sun);
  EXPECT_EQ(summer.GetText(0), "2026-06-21 13:00:00");
}

TEST(TimeOfDay, StandsStillOrPassesWithTheSimulation) {
  TimeOfDay time(GeoPoint(53.55, 10.0, 0));
  EXPECT_EQ(time.GetText(5 * kSecond), "");

  ASSERT_TRUE(
      time.Set("2026-12-31 23:59:00", TimeOfDay::kFormat, false, 5 * kSecond));
  const Vector3 before = time.GetSunAndMoon(5 * kSecond).to_sun;
  EXPECT_EQ(time.GetText(7 * kSecond), "2026-12-31 23:59:00");
  EXPECT_EQ(time.GetSunAndMoon(7 * kSecond).to_sun, before);

  ASSERT_TRUE(time.Set("2026-12-31 23:59:00", TimeOfDay::kFormat, false,
                       5 * kSecond, 60));
  EXPECT_EQ(time.GetText(5 * kSecond), "2026-12-31 23:59:00");
  EXPECT_EQ(time.GetText(7 * kSecond), "2027-01-01 00:01:00");
  // The Earth turns 0.25 degrees in a minute. The sun is low in the north.
  EXPECT_NEAR(TransformUtils::ToDegrees(std::acos(
                  before.dot(time.GetSunAndMoon(7 * kSecond).to_sun))),
              0.5 * std::cos(TransformUtils::ToRadians(23.1)), 0.03);

  time.Stop(8 * kSecond);
  EXPECT_EQ(time.GetText(20 * kSecond), "2027-01-01 00:02:00");
}

TEST(TimeOfDay, RefusesWhatIsNoTime) {
  TimeOfDay time(GeoPoint(53.55, 10.0, 0));
  ASSERT_TRUE(time.Set("2026-06-21 12:00:00", TimeOfDay::kFormat, false, 0));

  for (const std::string& text :
       {"", "noon", "2026-06-21", "2026-13-21 12:00:00", "2026-06-21 25:00:00",
        "2026-06-21 12:00:00 CEST", "1950-06-21 12:00:00"}) {
    SCOPED_TRACE(text);
    EXPECT_FALSE(time.Set(text, TimeOfDay::kFormat, false, 0));
    EXPECT_EQ(time.GetText(0), "2026-06-21 12:00:00");
  }

  EXPECT_TRUE(time.Set("22.6.2026 1:30", "%d.%m.%Y %H:%M", false, 0));
  EXPECT_EQ(time.GetText(0), "2026-06-22 01:30:00");
}
