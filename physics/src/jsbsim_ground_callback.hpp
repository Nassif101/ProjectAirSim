// Copyright (C) IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef PHYSICS_SRC_JSBSIM_GROUND_CALLBACK_HPP_
#define PHYSICS_SRC_JSBSIM_GROUND_CALLBACK_HPP_

#include <memory>

#include "core_sim/actor/robot.hpp"
#include "core_sim/earth_utils.hpp"
#include "core_sim/geodetic_converter.hpp"
// Windows headers define ERROR, which collides with JSBSim's LogLevel::ERROR.
#ifdef _WIN32
#pragma push_macro("ERROR")
#undef ERROR
#endif
#include "FGJSBBase.h"
#include "input_output/FGGroundCallback.h"
#include "models/FGGroundReactions.h"
#include "models/FGPropagate.h"
#ifdef _WIN32
#pragma pop_macro("ERROR")
#endif
#include "obstacles.hpp"

namespace microsoft {
namespace projectairsim {

class JSBSimConstantGroundCallback final
    : public JSBSim::FGDefaultGroundCallback {
 public:
  explicit JSBSimConstantGroundCallback(double terrain_elevation_asl_m);

  void SetHeight(double terrain_elevation_asl_m) {
    terrain_elevation_asl_m_ = terrain_elevation_asl_m;
  }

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

// The ground is whatever lies below the airplane in the scene, with its slope
class JSBSimObstacleGroundCallback final
    : public JSBSim::FGDefaultGroundCallback {
 public:
  // Looks from at least `least_above` m above a wheel
  JSBSimObstacleGroundCallback(const Obstacles* obstacles, const GeoPoint& home,
                               const JSBSim::FGPropagate* airplane,
                               double least_above);

  double GetAGLevel(double t, const JSBSim::FGLocation& location,
                    JSBSim::FGLocation& contact,
                    JSBSim::FGColumnVector3& normal, JSBSim::FGColumnVector3& v,
                    JSBSim::FGColumnVector3& w) const override;

 private:
  // How far above a wheel to begin. A wheel can be in the ground, but higher up
  // there may be a ceiling or a bridge.
  double GetStartAbove(const JSBSim::FGLocation& wheel) const;

  const Obstacles* obstacles_;
  std::unique_ptr<GeodeticConverter> geodetic_converter_;
  const JSBSim::FGPropagate* airplane_;
  double least_above_;
};

// JSBSim lets a wheel push along its strut, however flat that lies. The flatter
// it lies the harder this pushes, without any limit. So the wheels only find
// the ground while the airplane stands more or less upright on it.
class JSBSimUprightGroundCallback final : public JSBSim::FGGroundCallback {
 public:
  JSBSimUprightGroundCallback(std::unique_ptr<JSBSim::FGGroundCallback> ground,
                              const JSBSim::FGPropagate* airplane);

  double GetAGLevel(double t, const JSBSim::FGLocation& location,
                    JSBSim::FGLocation& contact,
                    JSBSim::FGColumnVector3& normal, JSBSim::FGColumnVector3& v,
                    JSBSim::FGColumnVector3& w) const override;
  void SetTerrainElevation(double elevation) override;

  // Has to be called after every step. True if the wheels carry the airplane.
  // When it is upright again, they do so as soon as all of them are out of the
  // ground. The one of "constant" may be higher than the real one, and would
  // throw it into the air from below.
  bool UpdateWheels(const JSBSim::FGGroundReactions& wheels);

 private:
  bool IsUpright() const;  // on the ground below it
  bool IsUprightOn(const JSBSim::FGColumnVector3& normal) const;

  std::unique_ptr<JSBSim::FGGroundCallback> ground_;
  const JSBSim::FGPropagate* airplane_;
  bool carries_ = true;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_SRC_JSBSIM_GROUND_CALLBACK_HPP_
