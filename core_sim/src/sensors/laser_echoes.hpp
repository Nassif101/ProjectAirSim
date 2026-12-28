// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_SENSORS_LASER_ECHOES_HPP_
#define CORE_SIM_SRC_SENSORS_LASER_ECHOES_HPP_

#include "core_sim/rays/surroundings.hpp"
#include "core_sim/sensors/noise_model_utils.hpp"

namespace microsoft {
namespace projectairsim {

// What a sensor with a laser loses and how exactly it measures. This is made
// from the numbers in data sheets.
class LaserEchoes {
 public:
  struct Settings {
    double range = 0.0;                // m, for bright surfaces
    double range_at_10_percent = 0.0;  // m, for dark ones, 0: as far as others
    double noise_sigma = 0.0;          // m, of strong echoes
    double noise_sigma_max = 0.0;      // m, of the weakest ones that it sees
  };

  LaserEchoes() = default;
  explicit LaserEchoes(const Settings& settings);

  // What comes back of the light, 0 to 1. Less if it falls on something flatly.
  static double GetStrength(const Ray& ray, const RayHit& hit);

  // Whether it sees an echo of this strength from this distance. Takes a random
  // number if it can lose echoes at all, also if there is none.
  bool IsSeen(double distance, double strength, SensorNoise* noise) const;

  // What it measures instead of a distance. Takes a random number if there is
  // noise at all.
  double AddError(double distance, double strength, SensorNoise* noise) const;

 private:
  // How strong an echo has to be from this distance, so that it is seen nine
  // times out of ten
  double GetNeededStrength(double distance) const;
  // The standard deviation of a distance, in m
  double GetSigma(double distance, double strength) const;

  Settings settings_;
  double weakening_ = 2.0;   // how fast an echo gets weaker with the distance
  double dark_range_ = 1.0;  // m, for surfaces that give back 10 %
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_SENSORS_LASER_ECHOES_HPP_
