// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/sensors/optical_flow_sensor.hpp"

#include <memory>
#include <mutex>
#include <string>
#include <type_traits>

#include "constant.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/rays/moving_place.hpp"
#include "json.hpp"
#include "sensor_impl.hpp"
#include "sensors/flow_meter.hpp"

namespace microsoft {
namespace projectairsim {

class OpticalFlowSensor::Impl : public SensorImpl {
 public:
  Impl(const std::string& id, bool is_enabled, const std::string& parent_link,
       const Logger& logger, const TopicManager& topic_manager,
       const std::string& parent_topic_path,
       const ServiceManager& service_manager, const StateManager& state_manager)
      : SensorImpl(SensorType::kOpticalFlow, id, is_enabled, parent_link,
                   Constant::Component::optical_flow, logger, topic_manager,
                   parent_topic_path, service_manager, state_manager) {
    SetTopicPath();
    topic_ = Topic("optical_flow", topic_path_, TopicType::kPublished, 100,
                   MessageType::kOpticalFlow);
  }

  void Load(ConfigJson config_json);

  void LookAt(Surroundings* surroundings, const std::string& robot) {
    surroundings_ = surroundings;
    meter_ = std::make_unique<FlowMeter>(settings_, topic_path_, robot);
  }

  void SetRobotWay(const MovingPlace& way) { robot_way_ = way; }

  void Update(TimeNano sim_time, TimeNano sim_dt_nanos);

  const OpticalFlowSettings& GetSettings() const { return settings_; }

  OpticalFlowMessage GetOutput() {
    std::lock_guard<std::mutex> lock(update_lock_);
    return last_message_;
  }

  void OnBeginUpdate() override { topic_manager_.RegisterTopic(topic_); }
  void OnEndUpdate() override { topic_manager_.UnregisterTopic(topic_); }

 private:
  // The flow to the right and down
  size_t GetDriftValueCount() const override { return 2; }

  // What it tells instead of this if it has a fault
  OpticalFlowMessage AddFault(const OpticalFlowMessage& measured) const;

  OpticalFlowSettings settings_;
  OpticalFlowMessage last_message_;
  Topic topic_;

  std::unique_ptr<FlowMeter> meter_;  // missing if it cannot look around
  Surroundings* surroundings_ = nullptr;
  MovingPlace robot_way_;  // during the last step
  bool has_complained_ = false;
};

void OpticalFlowSensor::Impl::Load(ConfigJson config_json) {
  const nlohmann::json json = config_json;
  const auto read = [&](const char* name, auto& setting) {
    using Setting = std::decay_t<decltype(setting)>;
    setting = JsonUtils::GetNumber<Setting>(json, name, setting);
  };
  if (!JsonUtils::IsEmpty(
          JsonUtils::GetJsonObject(json, Constant::Config::origin)))
    settings_.origin = JsonUtils::GetTransform(json, Constant::Config::origin);
  read(Constant::Config::report_frequency, settings_.report_frequency);
  read(Constant::Config::fov_degrees, settings_.fov_deg);
  read(Constant::Config::min_distance, settings_.min_distance);
  read(Constant::Config::max_flow_rate, settings_.max_flow_rate);
  read(Constant::Config::flow_noise_sigma, settings_.flow_noise_sigma);
  read(Constant::Config::scale_factor, settings_.scale_factor);
  read(Constant::Config::noise_seed, settings_.noise_seed);
  settings_.hidden_objects =
      JsonUtils::GetStrings(json, Constant::Config::hidden_objects);

  if (!(settings_.fov_deg > 0.0f && settings_.fov_deg <= 120.0f)) {
    const float usual = OpticalFlowSettings().fov_deg;
    logger_.LogError(name_,
                     "[%s] 'fov-degrees' has to be more than 0 and not more "
                     "than 120, but is %g. The sensor now has %g degrees.",
                     id_.c_str(), settings_.fov_deg, usual);
    settings_.fov_deg = usual;
  }
  is_loaded_ = true;
}

void OpticalFlowSensor::Impl::Update(TimeNano sim_time, TimeNano sim_dt_nanos) {
  std::lock_guard<std::mutex> lock(update_lock_);
  UpdateFault(sim_time);
  if (meter_ == nullptr) {
    if (!has_complained_) {
      logger_.LogError(name_,
                       "[%s] Optical flow sensors do not work in this program "
                       "yet, so this one tells nothing.",
                       id_.c_str());
      has_complained_ = true;
    }
    return;
  }
  for (const auto& measured : meter_->Measure(sim_time - sim_dt_nanos, sim_time,
                                              robot_way_, surroundings_)) {
    if (HasStopped(measured.GetTimeStamp())) continue;
    last_message_ = AddFault(measured);
    topic_manager_.PublishTopic(topic_, last_message_);
  }
}

OpticalFlowMessage OpticalFlowSensor::Impl::AddFault(
    const OpticalFlowMessage& measured) const {
  const TimeNano time = measured.GetTimeStamp();
  // Without a last reading, it freezes after this one
  const bool is_frozen = IsFrozen(time) && last_message_.GetTimeStamp() != 0;
  const OpticalFlowMessage& told = is_frozen ? last_message_ : measured;
  const float duration = told.GetIntegrationTime();
  return OpticalFlowMessage(
      time, duration, told.GetFlowX() + GetDrift(0, time) * duration,
      told.GetFlowY() + GetDrift(1, time) * duration, told.GetQuality());
}

OpticalFlowSensor::OpticalFlowSensor(const std::string& id, bool is_enabled,
                                     const std::string& parent_link,
                                     const Logger& logger,
                                     const TopicManager& topic_manager,
                                     const std::string& parent_topic_path,
                                     const ServiceManager& service_manager,
                                     const StateManager& state_manager)
    : Sensor(std::make_shared<Impl>(id, is_enabled, parent_link, logger,
                                    topic_manager, parent_topic_path,
                                    service_manager, state_manager)) {}

void OpticalFlowSensor::Load(ConfigJson config_json) {
  static_cast<Impl&>(*pimpl).Load(config_json);
}

void OpticalFlowSensor::Initialize(const Kinematics& /*kinematics*/,
                                   const Environment& /*environment*/) {}

void OpticalFlowSensor::Update(const TimeNano sim_time,
                               const TimeNano sim_dt_nanos) {
  static_cast<Impl&>(*pimpl).Update(sim_time, sim_dt_nanos);
}

void OpticalFlowSensor::LookAt(Surroundings* surroundings,
                               const std::string& robot) {
  static_cast<Impl&>(*pimpl).LookAt(surroundings, robot);
}

void OpticalFlowSensor::SetRobotWay(const MovingPlace& way) {
  static_cast<Impl&>(*pimpl).SetRobotWay(way);
}

const OpticalFlowSettings& OpticalFlowSensor::GetOpticalFlowSettings() const {
  return static_cast<const Impl&>(*pimpl).GetSettings();
}

OpticalFlowMessage OpticalFlowSensor::getOutput() const {
  return static_cast<Impl&>(*pimpl).GetOutput();
}

}  // namespace projectairsim
}  // namespace microsoft
