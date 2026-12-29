// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_SENSORS_SKY_VIEW_HPP_
#define CORE_SIM_SRC_SENSORS_SKY_VIEW_HPP_

#include <Eigen/Dense>
#include <string>
#include <vector>

#include "core_sim/earth_utils.hpp"
#include "core_sim/rays/surroundings.hpp"

namespace microsoft {
namespace projectairsim {

// How a GPS hears a satellite
struct SatelliteSignal {
  // Points to the satellite: north, east, down, and 1 long
  Eigen::Vector3d direction = -Eigen::Vector3d::UnitZ();
  double loss = 0.0;   // dB, how much weaker it is than under an open sky
  double error = 0.0;  // m, how much farther away the satellite seems to be
};

// How well a GPS finds its position. The vectors are north, east, and down.
struct GpsReception {
  int satellites = 0;    // that it uses
  bool has_fix = false;  // whether they are enough for a position
  // How much larger its usual errors are than under an open sky
  Eigen::Vector3d stretch = Eigen::Vector3d::Ones();
  // m, how far off it is because some signals come from walls
  Eigen::Vector3d error = Eigen::Vector3d::Zero();
};

// The satellites that a GPS hears although there are walls, roofs and trees
// around it
class SkyView {
 public:
  SkyView() {}

  // `robot` is the one that carries the GPS. Neither it nor the things with
  // these names are in the way.
  explicit SkyView(const std::string& robot,
                   std::vector<std::string> hidden_objects = {})
      : hidden_(std::move(hidden_objects)) {
    hidden_.Add(robot);
  }

  // `place` is in the scene, and `geo_point` is the same place on the Earth.
  // The satellites move with the time (s).
  GpsReception Look(const GeoPoint& geo_point, double time,
                    const Eigen::Vector3d& place, Surroundings* surroundings);

  // Points to all satellites of GPS, Galileo, GLONASS and BeiDou that are high
  // enough above this place
  static std::vector<Eigen::Vector3d> GetSatellites(const GeoPoint& geo_point,
                                                    double time);

  // Those satellites that a GPS still hears at this place
  std::vector<SatelliteSignal> GetSignals(
      const std::vector<Eigen::Vector3d>& satellites,
      const Eigen::Vector3d& place, Surroundings* surroundings);

  // The position that a GPS works out from these signals, compared to the one
  // that it finds if it hears all satellites well
  static GpsReception FindPosition(
      const std::vector<Eigen::Vector3d>& satellites,
      const std::vector<SatelliteSignal>& signals);

 private:
  HiddenThings hidden_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_SENSORS_SKY_VIEW_HPP_
