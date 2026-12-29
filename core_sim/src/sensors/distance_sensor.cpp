// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "core_sim/sensors/distance_sensor.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "algorithms.hpp"
#include "constant.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/rays/moving_place.hpp"
#include "sensor_impl.hpp"
#include "sensors/distance_meter.hpp"

namespace microsoft {
namespace projectairsim {

// forward declarations

class DistanceSensor::Loader {
 public:
  explicit Loader(DistanceSensor::Impl& impl);

  void Load(const nlohmann::json& json);

 private:
  void InitializeDistanceSensorSettings(){};
  void LoadDistanceSensorSettings(const nlohmann::json& json);
  void LoadOriginSetting(const nlohmann::json& json);

  DistanceSensor::Impl& impl;
};

// This measurement with another time or distance
static DistanceSensorMessage Change(const DistanceSensorMessage& measured,
                                    TimeNano time, float distance) {
  return DistanceSensorMessage(
      time, distance, measured.GetPose(), measured.GetMinDistance(),
      measured.GetMaxDistance(), measured.GetBeamAngle());
}

class DistanceSensor::Impl : public SensorImpl {
 public:
  Impl(const std::string& id, bool is_enabled, const std::string& parent_link,
       const Logger& logger, const TopicManager& topic_manager,
       const std::string& parent_topic_path,
       const ServiceManager& service_manager,
       const StateManager& state_manager);

  void Load(ConfigJson config_json);

  void Initialize(const Kinematics&, const Environment&);

  void Update(const TimeNano, const TimeNano);

  void LookAt(Surroundings* surroundings, const std::string& robot);

  void SetRobotWay(const MovingPlace& way) { robot_way_ = way; }

  void CreateTopics();

  const DistanceSensorSettings& GetDistanceSensorSetting() const;

  const Transform& GetOrigin() const;

  void OnBeginUpdate() override;

  void PublishDistanceSensorMsg(
      const DistanceSensorMessage& distance_sensor_msg);

  // Adds what a drifting sensor is off
  DistanceSensorMessage AddDrift(const DistanceSensorMessage& measured) const;

  void OnEndUpdate() override;

  DistanceSensorMessage getOutput();

 private:
  friend class DistanceSensor::Loader;

  size_t GetDriftValueCount() const override { return 1; }

  DistanceSensor::Loader loader;

  DistanceSensorSettings distance_sensor_settings;

  DistanceSensorMessage lastMessage;

  Topic distance_sensor_topic;
  std::vector<Topic> topics;

  // Only if it measures here by itself
  std::unique_ptr<DistanceMeter> meter_;
  Surroundings* surroundings_ = nullptr;
  MovingPlace robot_way_;  // during the last step
};

// class DistanceSensor

DistanceSensor::DistanceSensor()
    : Sensor(std::shared_ptr<SensorImpl>(nullptr)) {}

DistanceSensor::DistanceSensor(const std::string& id, bool is_enabled,
                               const std::string& parent_link,
                               const Logger& logger,
                               const TopicManager& topic_manager,
                               const std::string& parent_topic_path,
                               const ServiceManager& service_manager,
                               const StateManager& state_manager)
    : Sensor(std::shared_ptr<SensorImpl>(new DistanceSensor::Impl(
          id, is_enabled, parent_link, logger, topic_manager, parent_topic_path,
          service_manager, state_manager))) {}

void DistanceSensor::Load(ConfigJson config_json) {
  static_cast<DistanceSensor::Impl*>(pimpl.get())->Load(config_json);
}

void DistanceSensor::Initialize(const Kinematics& kinematics,
                                const Environment& environment) {
  static_cast<DistanceSensor::Impl*>(pimpl.get())
      ->Initialize(kinematics, environment);
}

void DistanceSensor::Update(const TimeNano sim_time,
                            const TimeNano sim_dt_nanos) {
  static_cast<DistanceSensor::Impl*>(pimpl.get())
      ->Update(sim_time, sim_dt_nanos);
}

void DistanceSensor::LookAt(Surroundings* surroundings,
                            const std::string& robot) {
  static_cast<DistanceSensor::Impl*>(pimpl.get())->LookAt(surroundings, robot);
}

void DistanceSensor::SetRobotWay(const MovingPlace& way) {
  static_cast<DistanceSensor::Impl*>(pimpl.get())->SetRobotWay(way);
}

const DistanceSensorSettings& DistanceSensor::GetDistanceSensorSettings()
    const {
  return static_cast<DistanceSensor::Impl*>(pimpl.get())
      ->GetDistanceSensorSetting();
}

void DistanceSensor::BeginUpdate() {
  static_cast<DistanceSensor::Impl*>(pimpl.get())->BeginUpdate();
}

void DistanceSensor::PublishDistanceSensorMsg(
    const DistanceSensorMessage& distance_sensor_msg) {
  static_cast<DistanceSensor::Impl*>(pimpl.get())
      ->PublishDistanceSensorMsg(distance_sensor_msg);
}

void DistanceSensor::EndUpdate() {
  static_cast<DistanceSensor::Impl*>(pimpl.get())->EndUpdate();
}

DistanceSensorMessage DistanceSensor::getOutput() const {
  return static_cast<DistanceSensor::Impl*>(pimpl.get())->getOutput();
}

// class DistanceSensor::impl

DistanceSensor::Impl::Impl(const std::string& id, bool is_enabled,
                           const std::string& parent_link, const Logger& logger,
                           const TopicManager& topic_manager,
                           const std::string& parent_topic_path,
                           const ServiceManager& service_manager,
                           const StateManager& state_manager)
    : SensorImpl(SensorType::kDistanceSensor, id, is_enabled, parent_link,
                 Constant::Component::distance_sensor, logger, topic_manager,
                 parent_topic_path, service_manager, state_manager),
      loader(*this) {
  SetTopicPath();
  CreateTopics();
}

void DistanceSensor::Impl::Load(ConfigJson config_json) {
  nlohmann::json json = config_json;
  loader.Load(json);
}

void DistanceSensor::Impl::Initialize(const Kinematics& kinematics,
                                      const Environment& environment) {
  //! Ground-truth kinematics and environment info insn't used
  //! by the DistanceSensor impl
}

void DistanceSensor::Impl::Update(const TimeNano sim_time,
                                  const TimeNano sim_dt_nanos) {
  {
    std::lock_guard<std::mutex> lock(update_lock_);
    UpdateFault(sim_time);
  }
  if (meter_ == nullptr) return;  // the program that shows the scene does it
  for (const auto& message : meter_->Measure(sim_time - sim_dt_nanos, sim_time,
                                             robot_way_, surroundings_)) {
    PublishDistanceSensorMsg(message);
  }
}

void DistanceSensor::Impl::LookAt(Surroundings* surroundings,
                                  const std::string& robot) {
  surroundings_ = surroundings;
  meter_ = std::make_unique<DistanceMeter>(distance_sensor_settings,
                                           topic_path_, robot);
}

void DistanceSensor::Impl::CreateTopics() {
  distance_sensor_topic =
      Topic("distance_sensor", topic_path_, TopicType::kPublished, 60,
            MessageType::kDistanceSensor);

  topics.push_back(distance_sensor_topic);
}

const DistanceSensorSettings& DistanceSensor::Impl::GetDistanceSensorSetting()
    const {
  return distance_sensor_settings;
}

void DistanceSensor::Impl::OnBeginUpdate() {
  topic_manager_.RegisterTopic(distance_sensor_topic);
}

void DistanceSensor::Impl::PublishDistanceSensorMsg(
    const DistanceSensorMessage& distance_sensor_msg) {
  std::lock_guard<std::mutex> lock(update_lock_);
  const TimeNano time = distance_sensor_msg.GetTimeStamp();
  if (HasStopped(time)) return;
  if (IsFrozen(time) && lastMessage.GetTimeStamp() != 0)
    lastMessage = Change(lastMessage, time, lastMessage.GetCurrentDistance());
  else
    lastMessage = AddDrift(distance_sensor_msg);
  if (IsUpdating()) {
    topic_manager_.PublishTopic(distance_sensor_topic, lastMessage);
  }
}

DistanceSensorMessage DistanceSensor::Impl::AddDrift(
    const DistanceSensorMessage& measured) const {
  const float drift = GetDrift(0, measured.GetTimeStamp());
  const float distance = measured.GetCurrentDistance();
  // It has only measured something if this is neither 0 nor infinite
  if (drift == 0.0f || distance == 0.0f || !std::isfinite(distance))
    return measured;
  return Change(measured, measured.GetTimeStamp(),
                std::clamp(distance + drift, measured.GetMinDistance(),
                           measured.GetMaxDistance()));
}

void DistanceSensor::Impl::OnEndUpdate() {
  topic_manager_.UnregisterTopic(distance_sensor_topic);
}

DistanceSensorMessage DistanceSensor::Impl::getOutput() {
  // Lock updates coming from renderer while the output message is copied and
  // returned
  std::lock_guard<std::mutex> lock(update_lock_);
  return DistanceSensorMessage(lastMessage);
}

// class DistanceSensor::loader

DistanceSensor::Loader::Loader(DistanceSensor::Impl& impl) : impl(impl) {}

void DistanceSensor::Loader::Load(const nlohmann::json& json) {
  impl.logger_.LogVerbose(
      impl.name_, "[%s] Loading 'distance_sensor_settings'.", impl.id_.c_str());

  LoadDistanceSensorSettings(json);

  impl.is_loaded_ = true;

  impl.logger_.LogVerbose(impl.name_, "[%s] 'distance_sensor_settings' loaded.",
                          impl.id_.c_str());
}

void DistanceSensor::Loader::LoadDistanceSensorSettings(
    const nlohmann::json& json) {
  LoadOriginSetting(json);

  impl.distance_sensor_settings.report_frequency =
      JsonUtils::GetNumber(json, Constant::Config::report_frequency,
                           impl.distance_sensor_settings.report_frequency);

  impl.distance_sensor_settings.min_distance =
      JsonUtils::GetNumber(json, Constant::Config::min_distance,
                           impl.distance_sensor_settings.min_distance);

  impl.distance_sensor_settings.max_distance =
      JsonUtils::GetNumber(json, Constant::Config::max_distance,
                           impl.distance_sensor_settings.max_distance);

  auto& settings = impl.distance_sensor_settings;
  settings.draw_debug_points = JsonUtils::GetInteger(
      json, Constant::Config::draw_debug_points, settings.draw_debug_points);

  settings.beam_angle_deg = JsonUtils::GetNumber<float>(
      json, Constant::Config::beam_angle_deg, settings.beam_angle_deg);
  settings.range_at_10_percent =
      JsonUtils::GetNumber<float>(json, Constant::Config::range_at_10_percent,
                                  settings.range_at_10_percent);
  settings.range_noise_sigma = JsonUtils::GetNumber<float>(
      json, Constant::Config::range_noise_sigma, settings.range_noise_sigma);
  settings.range_noise_sigma_max =
      JsonUtils::GetNumber<float>(json, Constant::Config::range_noise_sigma_max,
                                  settings.range_noise_sigma_max);
  settings.noise_seed = JsonUtils::GetNumber<uint32_t>(
      json, Constant::Config::noise_seed, settings.noise_seed);
  settings.hidden_objects =
      JsonUtils::GetStrings(json, Constant::Config::hidden_objects);

  if (settings.range_at_10_percent > settings.max_distance) {
    impl.logger_.LogError(
        impl.name_,
        "[%s] 'range-at-10-percent' (%g m) is more than 'max-distance' (%g m), "
        "which is for bright surfaces. The sensor now sees dark surfaces as "
        "far as bright ones.",
        impl.id_.c_str(), settings.range_at_10_percent, settings.max_distance);
    settings.range_at_10_percent = 0.0f;
  }
}

void DistanceSensor::Loader::LoadOriginSetting(const nlohmann::json& json) {
  impl.logger_.LogVerbose(impl.name_, "Loading 'origin'.");

  auto origin_json = JsonUtils::GetJsonObject(json, Constant::Config::origin);
  if (JsonUtils::IsEmpty(origin_json)) {
    impl.logger_.LogVerbose(impl.name_,
                            "'origin' missing or empty. Using default.");
  } else {
    impl.distance_sensor_settings.origin =
        JsonUtils::GetTransform(json, Constant::Config::origin);
  }
  impl.logger_.LogVerbose(impl.name_, "'origin' loaded.");
}

}  // namespace projectairsim
}  // namespace microsoft
