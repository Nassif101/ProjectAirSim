// Copyright (C) IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "jsbsim_ground_callback.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "core_sim/math_utils.hpp"
// Windows headers define ERROR, which collides with JSBSim's LogLevel::ERROR.
#ifdef _WIN32
#pragma push_macro("ERROR")
#undef ERROR
#endif
#include "math/FGLocation.h"
#ifdef _WIN32
#pragma pop_macro("ERROR")
#endif

namespace microsoft {
namespace projectairsim {

namespace {
constexpr double kWgs84SemiMajorFt = 20925646.32546;
constexpr double kWgs84SemiMinorFt = 20855486.5951;
}

JSBSimConstantGroundCallback::JSBSimConstantGroundCallback(
    double terrain_elevation_asl_m)
    : JSBSim::FGDefaultGroundCallback(kWgs84SemiMajorFt, kWgs84SemiMinorFt),
      terrain_elevation_asl_m_(terrain_elevation_asl_m) {
  SetTerrainElevation(terrain_elevation_asl_m_ * MathUtils::meters_to_feets);
}

double JSBSimConstantGroundCallback::GetAGLevel(
    double t, const JSBSim::FGLocation& location, JSBSim::FGLocation& contact,
    JSBSim::FGColumnVector3& normal, JSBSim::FGColumnVector3& v,
    JSBSim::FGColumnVector3& w) const {
  auto* mutable_this = const_cast<JSBSimConstantGroundCallback*>(this);
  mutable_this->SetTerrainElevation(terrain_elevation_asl_m_ *
                                    MathUtils::meters_to_feets);

  return JSBSim::FGDefaultGroundCallback::GetAGLevel(t, location, contact,
                                                     normal, v, w);
}

JSBSimTerrainGroundCallback::JSBSimTerrainGroundCallback(
    const Robot::TerrainElevationCallback& terrain_elevation_callback,
    const GeoPoint& home_geo_point)
    : JSBSim::FGDefaultGroundCallback(kWgs84SemiMajorFt, kWgs84SemiMinorFt),
      terrain_elevation_callback_(terrain_elevation_callback),
      geodetic_converter_(std::make_unique<GeodeticConverter>(
          home_geo_point.latitude, home_geo_point.longitude,
          home_geo_point.altitude)),
      fallback_terrain_elevation_asl_m_(home_geo_point.altitude),
      last_valid_terrain_elevation_asl_m_(home_geo_point.altitude) {}

double JSBSimTerrainGroundCallback::GetAGLevel(
    double t, const JSBSim::FGLocation& location, JSBSim::FGLocation& contact,
    JSBSim::FGColumnVector3& normal, JSBSim::FGColumnVector3& v,
    JSBSim::FGColumnVector3& w) const {
  double terrain_elevation_asl_m = last_valid_terrain_elevation_asl_m_;

  if (terrain_elevation_callback_ != nullptr && geodetic_converter_ != nullptr) {
    JSBSim::FGLocation loc_with_ellipse(location);
    loc_with_ellipse.SetEllipse(kWgs84SemiMajorFt, kWgs84SemiMinorFt);

    const auto latitude_deg = loc_with_ellipse.GetGeodLatitudeDeg();
    const auto longitude_deg = loc_with_ellipse.GetLongitudeDeg();
    const auto altitude_asl_m =
        loc_with_ellipse.GetGeodAltitude() * MathUtils::feets_to_meters;
    double n = 0.0;
    double e = 0.0;
    double d = 0.0;
    geodetic_converter_->geodetic2Ned(latitude_deg, longitude_deg,
                                      altitude_asl_m, &n, &e, &d);

    const auto terrain_cb_val = terrain_elevation_callback_(n, e);
    if (std::isfinite(terrain_cb_val)) {
      terrain_elevation_asl_m = terrain_cb_val;
      last_valid_terrain_elevation_asl_m_ = terrain_cb_val;
    }
  }

  if (!std::isfinite(terrain_elevation_asl_m)) {
    terrain_elevation_asl_m = fallback_terrain_elevation_asl_m_;
  }

  auto* mutable_this = const_cast<JSBSimTerrainGroundCallback*>(this);
  mutable_this->SetTerrainElevation(terrain_elevation_asl_m *
                                    MathUtils::meters_to_feets);

  return JSBSim::FGDefaultGroundCallback::GetAGLevel(t, location, contact,
                                                     normal, v, w);
}

JSBSimObstacleGroundCallback::JSBSimObstacleGroundCallback(
    const Obstacles* obstacles, const GeoPoint& home,
    const JSBSim::FGPropagate* airplane, double least_above)
    : JSBSim::FGDefaultGroundCallback(kWgs84SemiMajorFt, kWgs84SemiMinorFt),
      obstacles_(obstacles),
      geodetic_converter_(std::make_unique<GeodeticConverter>(
          home.latitude, home.longitude, home.altitude)),
      airplane_(airplane),
      least_above_(least_above) {}

double JSBSimObstacleGroundCallback::GetAGLevel(
    double t, const JSBSim::FGLocation& location, JSBSim::FGLocation& contact,
    JSBSim::FGColumnVector3& normal, JSBSim::FGColumnVector3& v,
    JSBSim::FGColumnVector3& w) const {
  JSBSim::FGLocation place(location);
  place.SetEllipse(kWgs84SemiMajorFt, kWgs84SemiMinorFt);
  const auto altitude =
      static_cast<float>(place.GetGeodAltitude() * MathUtils::feets_to_meters);
  Eigen::Vector3d ned;
  geodetic_converter_->geodetic2Ned(place.GetGeodLatitudeDeg(),
                                    place.GetLongitudeDeg(), altitude, &ned.x(),
                                    &ned.y(), &ned.z());

  Ground ground;
  const double above = std::max(least_above_, GetStartAbove(location));
  const bool has_ground =
      obstacles_->FindGround(ned - Eigen::Vector3d(0.0, 0.0, above), &ground);
  // Where nothing is below, the ground is far away. The height of home would
  // throw an airplane into the air that is lower than that, for example in the
  // gap between two parts of a floor.
  constexpr double kFarBelow = 1000.0;  // m
  const double height = has_ground ? ground.depth - above : kFarBelow;

  auto* mutable_this = const_cast<JSBSimObstacleGroundCallback*>(this);
  mutable_this->SetTerrainElevation((altitude - height) *
                                    MathUtils::meters_to_feets);
  const double level = JSBSim::FGDefaultGroundCallback::GetAGLevel(
      t, location, contact, normal, v, w);
  if (has_ground) {
    normal = place.GetTl2ec() * JSBSim::FGColumnVector3(ground.normal.x(),
                                                        ground.normal.y(),
                                                        ground.normal.z());
  }
  return level;
}

double JSBSimObstacleGroundCallback::GetStartAbove(
    const JSBSim::FGLocation& wheel) const {
  constexpr int kDown = JSBSim::FGJSBBase::eZ;
  const JSBSim::FGColumnVector3& centre = airplane_->GetLocation();
  const JSBSim::FGColumnVector3& place = wheel;
  const JSBSim::FGColumnVector3 arm = place - centre;
  // The height of the centre of gravity, or of where the leg of the wheel
  // begins. On a steep slope that can be higher.
  const double centre_above = (airplane_->GetTec2l() * arm)(kDown);
  const double leg_above =
      (airplane_->GetTec2b() * arm)(kDown)*airplane_->GetTb2l()(kDown, kDown);
  return std::max({centre_above, leg_above, 0.0}) * MathUtils::feets_to_meters;
}

JSBSimUprightGroundCallback::JSBSimUprightGroundCallback(
    std::unique_ptr<JSBSim::FGGroundCallback> ground,
    const JSBSim::FGPropagate* airplane)
    : ground_(std::move(ground)), airplane_(airplane) {}

double JSBSimUprightGroundCallback::GetAGLevel(
    double t, const JSBSim::FGLocation& location, JSBSim::FGLocation& contact,
    JSBSim::FGColumnVector3& normal, JSBSim::FGColumnVector3& v,
    JSBSim::FGColumnVector3& w) const {
  const double height = ground_->GetAGLevel(t, location, contact, normal, v, w);
  return carries_ && IsUprightOn(normal) ? height : std::max(height, 0.0);
}

bool JSBSimUprightGroundCallback::UpdateWheels(
    const JSBSim::FGGroundReactions& wheels) {
  constexpr double kDeepest = -0.05 * MathUtils::meters_to_feets;
  const bool carried = carries_;
  carries_ = IsUpright();
  for (int i = 0; carries_ && !carried && i < wheels.GetNumGearUnits(); ++i) {
    JSBSim::FGLocation contact;
    JSBSim::FGColumnVector3 normal, v, w;
    const auto wheel = airplane_->GetLocation().LocalToLocation(
        airplane_->GetTb2l() * wheels.GetGearUnit(i)->GetBodyLocation());
    carries_ =
        ground_->GetAGLevel(0.0, wheel, contact, normal, v, w) > kDeepest;
  }
  return carries_;
}

void JSBSimUprightGroundCallback::SetTerrainElevation(double elevation) {
  ground_->SetTerrainElevation(elevation);
}

bool JSBSimUprightGroundCallback::IsUpright() const {
  JSBSim::FGLocation contact;
  JSBSim::FGColumnVector3 normal, v, w;
  ground_->GetAGLevel(0.0, airplane_->GetLocation(), contact, normal, v, w);
  return IsUprightOn(normal);
}

bool JSBSimUprightGroundCallback::IsUprightOn(
    const JSBSim::FGColumnVector3& normal) const {
  constexpr double kSteepest = 0.5;  // cosine of 60 degrees
  return -(airplane_->GetTec2b() * normal)(JSBSim::FGJSBBase::eZ) >= kSteepest;
}

}  // namespace projectairsim
}  // namespace microsoft
