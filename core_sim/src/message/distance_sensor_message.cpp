// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include "core_sim/message/distance_sensor_message.hpp"

#include <limits>
#include <memory>
#include <sstream>

#include "message/common_utils.hpp"
#include "message_impl.hpp"
#include "msgpack.hpp"

namespace microsoft {
namespace projectairsim {

// -----------------------------------------------------------------------------
// Forward declarations

class DistanceSensorMessage::Impl : public MessageImpl {
 public:
  Impl();

  Impl(TimeNano time_stamp_val, float current_distance_val, Pose pose_val,
       float min_distance_val, float max_distance_val, float beam_angle_val);

  ~Impl() override {}

  TimeNano GetTimeStamp() const { return time_stamp; }

  const float GetCurrentDistance() const;

  const Pose GetPose() const;

  float GetMinDistance() const { return min_distance; }

  float GetMaxDistance() const { return max_distance; }

  float GetBeamAngle() const { return beam_angle; }

  std::string Serialize() override;

  void Deserialize(const std::string& buffer) override;

  MSGPACK_DEFINE_MAP(time_stamp, current_distance, pose, min_distance,
                     max_distance, beam_angle);

 private:
  TimeNano time_stamp = 0;
  float current_distance = std::numeric_limits<float>::infinity();
  PoseMsgpack pose = PoseMsgpack(Pose());
  float min_distance = 0.0f;
  float max_distance = 0.0f;
  float beam_angle = 0.0f;
};

// -----------------------------------------------------------------------------
// class DistanceSensorMessage

DistanceSensorMessage::DistanceSensorMessage()
    : Message(std::make_shared<DistanceSensorMessage::Impl>()) {}

DistanceSensorMessage::DistanceSensorMessage(
    TimeNano time_stamp_val, float current_distance_val, Pose pose_val,
    float min_distance_val, float max_distance_val, float beam_angle_val)
    : Message(std::make_shared<DistanceSensorMessage::Impl>(
          time_stamp_val, current_distance_val, pose_val, min_distance_val,
          max_distance_val, beam_angle_val)) {}

DistanceSensorMessage::~DistanceSensorMessage() {}

TimeNano DistanceSensorMessage::GetTimeStamp() const {
  return static_cast<DistanceSensorMessage::Impl*>(pimpl_.get())
      ->GetTimeStamp();
}

const float DistanceSensorMessage::GetCurrentDistance() const {
  return static_cast<DistanceSensorMessage::Impl*>(pimpl_.get())
      ->GetCurrentDistance();
}

const Pose DistanceSensorMessage::GetPose() const {
  return static_cast<DistanceSensorMessage::Impl*>(pimpl_.get())->GetPose();
}

float DistanceSensorMessage::GetMinDistance() const {
  return static_cast<DistanceSensorMessage::Impl*>(pimpl_.get())
      ->GetMinDistance();
}

float DistanceSensorMessage::GetMaxDistance() const {
  return static_cast<DistanceSensorMessage::Impl*>(pimpl_.get())
      ->GetMaxDistance();
}

float DistanceSensorMessage::GetBeamAngle() const {
  return static_cast<DistanceSensorMessage::Impl*>(pimpl_.get())
      ->GetBeamAngle();
}

std::string DistanceSensorMessage::Serialize() const {
  return static_cast<DistanceSensorMessage::Impl*>(pimpl_.get())->Serialize();
}

void DistanceSensorMessage::Deserialize(const std::string& buffer) {
  static_cast<DistanceSensorMessage::Impl*>(pimpl_.get())->Deserialize(buffer);
}

// -----------------------------------------------------------------------------
// class DistanceSensorMessage::Impl

DistanceSensorMessage::Impl::Impl()
    : MessageImpl(MessageType::kDistanceSensor) {}

DistanceSensorMessage::Impl::Impl(TimeNano time_stamp_val,
                                  float current_distance_val, Pose pose_val,
                                  float min_distance_val,
                                  float max_distance_val, float beam_angle_val)
    : MessageImpl(MessageType::kDistanceSensor),
      time_stamp(time_stamp_val),
      current_distance(current_distance_val),
      pose(pose_val),
      min_distance(min_distance_val),
      max_distance(max_distance_val),
      beam_angle(beam_angle_val) {}

const float DistanceSensorMessage::Impl::GetCurrentDistance() const {
  return current_distance;
}

const Pose DistanceSensorMessage::Impl::GetPose() const {
  return pose.ToPose();
}

std::string DistanceSensorMessage::Impl::Serialize() {
  std::stringstream stream;
  msgpack::packer<std::stringstream> packer(stream);
  this->msgpack_pack(packer);
  return stream.str();
}

void DistanceSensorMessage::Impl::Deserialize(const std::string& buffer) {
  auto handle = msgpack::unpack(buffer.data(), buffer.size());
  auto object = handle.get();
  this->msgpack_unpack(object);
}

}  // namespace projectairsim
}  // namespace microsoft
