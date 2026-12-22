// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_WIND_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_WIND_HPP_

#include <cstdint>
#include <random>
#include <string>

#include "core_sim/clock.hpp"
#include "core_sim/math_utils.hpp"

namespace microsoft {
namespace projectairsim {

// How the scene's wind changes with height and how gusty it is. The defaults
// give the same steady wind everywhere.
struct WindSettings {
  // Wind at 20 ft (6.1 m) that sets how strong the turbulence is, as defined in
  // MIL-F-8785C (m/s). It doesn't add to the scene's wind. 0 = no turbulence.
  float turbulence_wind_speed = 0.0f;
  uint32_t turbulence_seed = 0;

  // Power law: wind = velocity * (height / reference_height)^height_exponent.
  float height_exponent = 0.0f;
  float reference_height = 10.0f;  // m

  // Wind at 20 ft for a turbulence level: "none", "light", "moderate" or
  // "severe". Throws an Error for any other name.
  static float GetTurbulenceWindSpeed(const std::string& level);

  // Factor on the scene's wind at a height above the scene's origin (m).
  float GetHeightFactor(float height) const;
};

// The gusts that one robot flies through: the Dryden turbulence model with the
// low-altitude strengths and lengths of MIL-F-8785C.
class Turbulence {
 public:
  // Starts new gusts. The same seed and name always give the same gusts.
  void Start(uint32_t seed, const std::string& name);

  // Moves on by dt and returns the gust velocity (NED, m/s).
  //   wind_speed_20ft: strength, see WindSettings::turbulence_wind_speed (m/s)
  //   height: height above the ground (m)
  //   air_velocity: the robot's velocity through the steady wind (NED, m/s)
  const Vector3& Update(float wind_speed_20ft, float height,
                        const Vector3& air_velocity, TimeSec dt);

  const Vector3& GetVelocity() const { return velocity_; }

 private:
  Vector3 RandomVector();

  Vector3 velocity_ = Vector3::Zero();
  Vector3 fast_ = Vector3::Zero();  // Filtered noise with a strength of 1
  Vector3 slow_ = Vector3::Zero();  // `fast_`, filtered once more
  std::mt19937 random_;
  std::normal_distribution<float> normal_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_WIND_HPP_
