// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_MESSAGE_GPS_MESSAGE_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_MESSAGE_GPS_MESSAGE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/earth_utils.hpp"
#include "core_sim/math_utils.hpp"
#include "core_sim/message/message.hpp"
#include "json.hpp"

namespace microsoft {
namespace projectairsim {
using json = nlohmann::json;
class GpsMessage : public Message {
 public:
  GpsMessage();

  GpsMessage(TimeNano time_stamp, TimeMilli time_utc_millis, double latitude,
             double longitude, float altitude, float epv, float eph,
             int position_cov_type, int fix_type, Vector3 velocity,
             int satellites_used);

  ~GpsMessage() override;

  TimeNano GetTimeStamp() const;       // When the fix came out
  TimeMilli GetTimeUtcMillis() const;  // When it was measured
  GeoPoint GetGeoPoint() const;
  float GetEph() const;    // Horizontal dilution of precision
  float GetEpv() const;    // Vertical dilution of precision
  int GetFixType() const;  // 3 = 3D fix, less than that is worse
  Vector3 GetVelocity() const;
  int GetSatellitesUsed() const;

  std::string Serialize() const override;

  void Deserialize(const std::string& buffer) override;

  json getData() const;

 private:
  class Impl;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_MESSAGE_GPS_MESSAGE_HPP_
