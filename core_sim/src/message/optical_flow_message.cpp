// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/message/optical_flow_message.hpp"

#include <memory>
#include <sstream>

#include "message_impl.hpp"
#include "msgpack.hpp"

namespace microsoft {
namespace projectairsim {

class OpticalFlowMessage::Impl : public MessageImpl {
 public:
  Impl() : MessageImpl(MessageType::kOpticalFlow) {}

  std::string Serialize() override {
    std::stringstream stream;
    msgpack::pack(stream, *this);
    return stream.str();
  }

  void Deserialize(const std::string& buffer) override {
    const auto handle = msgpack::unpack(buffer.data(), buffer.size());
    handle.get().convert(*this);
  }

  MSGPACK_DEFINE_MAP(time_stamp, integration_time, flow_x, flow_y, quality);

  TimeNano time_stamp = 0;
  float integration_time = 0.0f;
  float flow_x = 0.0f;
  float flow_y = 0.0f;
  int quality = 0;
};

OpticalFlowMessage::OpticalFlowMessage()
    : Message(std::make_shared<OpticalFlowMessage::Impl>()) {}

OpticalFlowMessage::OpticalFlowMessage(TimeNano time_stamp,
                                       float integration_time, float flow_x,
                                       float flow_y, int quality)
    : OpticalFlowMessage() {
  auto& impl = static_cast<Impl&>(*pimpl_);
  impl.time_stamp = time_stamp;
  impl.integration_time = integration_time;
  impl.flow_x = flow_x;
  impl.flow_y = flow_y;
  impl.quality = quality;
}

OpticalFlowMessage::~OpticalFlowMessage() {}

TimeNano OpticalFlowMessage::GetTimeStamp() const {
  return static_cast<const Impl&>(*pimpl_).time_stamp;
}

float OpticalFlowMessage::GetIntegrationTime() const {
  return static_cast<const Impl&>(*pimpl_).integration_time;
}

float OpticalFlowMessage::GetFlowX() const {
  return static_cast<const Impl&>(*pimpl_).flow_x;
}

float OpticalFlowMessage::GetFlowY() const {
  return static_cast<const Impl&>(*pimpl_).flow_y;
}

int OpticalFlowMessage::GetQuality() const {
  return static_cast<const Impl&>(*pimpl_).quality;
}

std::string OpticalFlowMessage::Serialize() const {
  return static_cast<Impl&>(*pimpl_).Serialize();
}

void OpticalFlowMessage::Deserialize(const std::string& buffer) {
  static_cast<Impl&>(*pimpl_).Deserialize(buffer);
}

}  // namespace projectairsim
}  // namespace microsoft
