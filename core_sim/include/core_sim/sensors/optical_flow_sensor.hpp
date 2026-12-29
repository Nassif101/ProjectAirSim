// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SENSORS_OPTICAL_FLOW_SENSOR_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SENSORS_OPTICAL_FLOW_SENSOR_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "core_sim/message/optical_flow_message.hpp"
#include "core_sim/sensors/sensor.hpp"
#include "core_sim/transforms/transform.hpp"

namespace microsoft {
namespace projectairsim {

class ConfigJson;
class Logger;
class ServiceManager;
class StateManager;
class TopicManager;

struct OpticalFlowSettings {
  // Where it is on the robot. It looks along its x axis.
  Transform origin = Transform(Vector3::Zero(), Quaternion::Identity());
  float report_frequency = 100.0f;  // Hz, 0 means in every step
  float fov_deg = 42.0f;            // from one edge of its picture to the other
  float min_distance = 0.08f;       // m, what is closer is only a blur
  float max_flow_rate = 7.4f;       // rad/s, it loses track of a faster picture
  // The errors of a real sensor, none by default
  float flow_noise_sigma = 0.0f;  // rad/s, of each measurement
  float scale_factor = 1.0f;      // what it tells if the real flow is 1
  uint32_t noise_seed = 0;

  // The names of things that it doesn't see, in which a * stands for any
  // letters
  std::vector<std::string> hidden_objects;
};

// A small camera that only tells how far its picture moves. If it looks at the
// ground, a drone can find out from this how fast it flies.
class OpticalFlowSensor : public Sensor {
 public:
  const OpticalFlowSettings& GetOpticalFlowSettings() const;

  bool LooksAround() const override { return true; }
  void LookAt(Surroundings* surroundings, const std::string& robot) override;
  void SetRobotWay(const MovingPlace& way) override;

  // The latest measurement. Its time is 0 if there is none yet.
  OpticalFlowMessage getOutput() const;

 private:
  friend class Robot;
  friend class SensorImpl;

  OpticalFlowSensor(const std::string& id, bool is_enabled,
                    const std::string& parent_link, const Logger& logger,
                    const TopicManager& topic_manager,
                    const std::string& parent_topic_path,
                    const ServiceManager& service_manager,
                    const StateManager& state_manager);

  void Load(ConfigJson config_json) override;

  void Initialize(const Kinematics&, const Environment&) override;

  void Update(const TimeNano, const TimeNano) override;

  class Impl;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SENSORS_OPTICAL_FLOW_SENSOR_HPP_
