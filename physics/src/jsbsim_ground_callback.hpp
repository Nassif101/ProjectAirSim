// Copyright (C) IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef PHYSICS_SRC_JSBSIM_GROUND_CALLBACK_HPP_
#define PHYSICS_SRC_JSBSIM_GROUND_CALLBACK_HPP_

#include <memory>

#include "FGJSBBase.h"
#include "core_sim/actor/robot.hpp"
#include "core_sim/earth_utils.hpp"
#include "core_sim/geodetic_converter.hpp"
#include "input_output/FGGroundCallback.h"
#include "obstacles.hpp"

namespace microsoft {
namespace projectairsim {

class JSBSimConstantGroundCallback final
    : public JSBSim::FGDefaultGroundCallback {
 public:
  explicit JSBSimConstantGroundCallback(double terrain_elevation_asl_m);

  double GetAGLevel(double t, const JSBSim::FGLocation& location,
                    JSBSim::FGLocation& contact,
                    JSBSim::FGColumnVector3& normal,
                    JSBSim::FGColumnVector3& v,
                    JSBSim::FGColumnVector3& w) const override;

 private:
  double terrain_elevation_asl_m_;
};

class JSBSimTerrainGroundCallback final : public JSBSim::FGDefaultGroundCallback {
 public:
  JSBSimTerrainGroundCallback(
      const Robot::TerrainElevationCallback& terrain_elevation_callback,
      const GeoPoint& home_geo_point);

  double GetAGLevel(double t, const JSBSim::FGLocation& location,
                    JSBSim::FGLocation& contact,
                    JSBSim::FGColumnVector3& normal,
                    JSBSim::FGColumnVector3& v,
                    JSBSim::FGColumnVector3& w) const override;

 private:
  Robot::TerrainElevationCallback terrain_elevation_callback_;
  std::unique_ptr<GeodeticConverter> geodetic_converter_;
  double fallback_terrain_elevation_asl_m_;
  mutable double last_valid_terrain_elevation_asl_m_;
};

// The ground is whatever lies below in the scene, with its slope. A wheel lies
// no more than `deepest_wheel` metres in it.
class JSBSimObstacleGroundCallback final
    : public JSBSim::FGDefaultGroundCallback {
 public:
  // `origin` is the place in the scene that has these coordinates
  JSBSimObstacleGroundCallback(const Obstacles* obstacles,
                               const Eigen::Vector3d& origin,
                               const GeoPoint& origin_geo_point,
                               double home_altitude, double deepest_wheel);

  double GetAGLevel(double t, const JSBSim::FGLocation& location,
                    JSBSim::FGLocation& contact,
                    JSBSim::FGColumnVector3& normal, JSBSim::FGColumnVector3& v,
                    JSBSim::FGColumnVector3& w) const override;

 private:
  const Obstacles* obstacles_;
  Eigen::Vector3d origin_;
  std::unique_ptr<GeodeticConverter> geodetic_converter_;
  double home_altitude_;
  double deepest_wheel_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_SRC_JSBSIM_GROUND_CALLBACK_HPP_
