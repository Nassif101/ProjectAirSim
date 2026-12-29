// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include "core_sim/message/gps_message.hpp"

#include <sstream>
#include <string>

#include "core_sim/message/message.hpp"
#include "json.hpp"
#include "message/common_utils.hpp"
#include "message_impl.hpp"
#include "msgpack.hpp"

namespace microsoft {
namespace projectairsim {

using json = nlohmann::json;
class GpsMessage::Impl : public MessageImpl {
 public:
  Impl();

  Impl(TimeNano time_stamp, TimeMilli time_utc_millis, double latitude,
       double longitude, float altitude, float epv, float eph,
       int position_cov_type, int fix_type, Vector3 velocity,
       int satellites_used);

  ~Impl() override {}

  std::string Serialize() override;

  void Deserialize(const std::string& buffer) override;

  MSGPACK_DEFINE_MAP(time_stamp, time_utc_millis, latitude, longitude, altitude,
                     epv, eph, position_cov_type, fix_type, velocity,
                     satellites_used);
  json getData() const;

  TimeNano GetTimeStamp() const { return time_stamp; }
  TimeMilli GetTimeUtcMillis() const { return time_utc_millis; }
  GeoPoint GetGeoPoint() const {
    return GeoPoint(latitude, longitude, altitude);
  }
  float GetEph() const { return eph; }
  float GetEpv() const { return epv; }
  int GetFixType() const { return fix_type; }
  Vector3 GetVelocity() const { return velocity.ToVector3(); }
  int GetSatellitesUsed() const { return satellites_used; }

 private:
  TimeNano time_stamp;
  TimeMilli time_utc_millis;
  double latitude;
  double longitude;
  float altitude;
  float epv;
  float eph;
  int position_cov_type;  // Position covariance type
  int fix_type;           // GnssFixType Enum
  Vector3Msgpack velocity;
  int satellites_used;
};

GpsMessage::GpsMessage() : Message(std::make_shared<GpsMessage::Impl>()) {}

GpsMessage::GpsMessage(TimeNano time_stamp, TimeMilli time_utc_millis,
                       double latitude, double longitude, float altitude,
                       float epv, float eph, int position_cov_type,
                       int fix_type, Vector3 velocity, int satellites_used)
    : Message(std::make_shared<GpsMessage::Impl>(
          time_stamp, time_utc_millis, latitude, longitude, altitude, epv, eph,
          position_cov_type, fix_type, velocity, satellites_used)) {}

GpsMessage::~GpsMessage() {}

TimeNano GpsMessage::GetTimeStamp() const {
  return static_cast<GpsMessage::Impl*>(pimpl_.get())->GetTimeStamp();
}

TimeMilli GpsMessage::GetTimeUtcMillis() const {
  return static_cast<GpsMessage::Impl*>(pimpl_.get())->GetTimeUtcMillis();
}

GeoPoint GpsMessage::GetGeoPoint() const {
  return static_cast<GpsMessage::Impl*>(pimpl_.get())->GetGeoPoint();
}

float GpsMessage::GetEph() const {
  return static_cast<GpsMessage::Impl*>(pimpl_.get())->GetEph();
}

float GpsMessage::GetEpv() const {
  return static_cast<GpsMessage::Impl*>(pimpl_.get())->GetEpv();
}

int GpsMessage::GetFixType() const {
  return static_cast<GpsMessage::Impl*>(pimpl_.get())->GetFixType();
}

Vector3 GpsMessage::GetVelocity() const {
  return static_cast<GpsMessage::Impl*>(pimpl_.get())->GetVelocity();
}

int GpsMessage::GetSatellitesUsed() const {
  return static_cast<GpsMessage::Impl*>(pimpl_.get())->GetSatellitesUsed();
}

std::string GpsMessage::Serialize() const {
  return static_cast<GpsMessage::Impl*>(pimpl_.get())->Serialize();
}

void GpsMessage::Deserialize(const std::string& buffer) {
  static_cast<GpsMessage::Impl*>(pimpl_.get())->Deserialize(buffer);
}

json GpsMessage::getData() const {
  return static_cast<GpsMessage::Impl*>(pimpl_.get())->getData();
}

GpsMessage::Impl::Impl() : MessageImpl(MessageType::kGps) {}

GpsMessage::Impl::Impl(TimeNano time_stamp, TimeMilli time_utc_millis,
                       double latitude, double longitude, float altitude,
                       float epv, float eph, int position_cov_type,
                       int fix_type, Vector3 velocity, int satellites_used)
    : MessageImpl(MessageType::kGps),
      time_stamp(time_stamp),
      time_utc_millis(time_utc_millis),
      latitude(latitude),
      longitude(longitude),
      altitude(altitude),
      epv(epv),
      eph(eph),
      position_cov_type(position_cov_type),
      fix_type(fix_type),
      velocity(velocity),
      satellites_used(satellites_used) {}

std::string GpsMessage::Impl::Serialize() {
  std::stringstream stream;
  msgpack::packer<std::stringstream> packer(stream);
  this->msgpack_pack(packer);
  return stream.str();
}

void GpsMessage::Impl::Deserialize(const std::string& buffer) {
  auto handle = msgpack::unpack(buffer.data(), buffer.size());
  auto object = handle.get();
  this->msgpack_unpack(object);
}

json GpsMessage::Impl::getData() const {
  json vel = {{"x", velocity.x}, {"y", velocity.y}, {"z", velocity.z}};
  return json({{"time_stamp", time_stamp},
               {"time_utc_millis", time_utc_millis},
               {"latitude", latitude},
               {"longitude", longitude},
               {"altitude", altitude},
               {"epv", epv},
               {"eph", eph},
               {"position_cov_type", position_cov_type},
               {"fix_type", fix_type},
               {"velocity", vel},
               {"satellites_used", satellites_used}});
}

}  // namespace projectairsim
}  // namespace microsoft
