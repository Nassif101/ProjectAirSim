// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SENSORS_GPS_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SENSORS_GPS_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "core_sim/earth_utils.hpp"
#include "core_sim/message/gps_message.hpp"
#include "core_sim/sensors/sensor.hpp"

namespace microsoft {
namespace projectairsim {

class ConfigJson;
class Logger;
class SensorImpl;
class TopicManager;
class ServiceManager;
class StateManager;

//! GPS parameters
struct GpsParams {
  float eph_time_constant = 0.9f, epv_time_constant = 0.9f;
  float eph_initial = 100.0f,
        epv_initial = 100.0f;  // initially fully diluted precision
  float eph_final = 0.1f,
        epv_final = 0.1f;  // PX4 won't converge GPS sensor fusion until we get
                           // to 10% accuracty.
  float eph_min_3d = 3.0f, eph_min_2d = 4.0f;

  // The defaults below give the exact position and velocity in every step.
  float update_frequency = 0.0f;  // Fixes per second, 0 = one in every step
  float update_latency = 0.0f;    // Age of a fix when it comes out (s)

  // Standard deviations of the errors that are new in every fix (m, m/s)
  float horizontal_noise_sigma = 0.0f, vertical_noise_sigma = 0.0f;
  float velocity_noise_sigma = 0.0f;

  // Standard deviations of the position error that changes slowly (m), and
  // the times over which it does (s)
  float horizontal_drift_sigma = 0.0f, vertical_drift_sigma = 0.0f;
  float horizontal_drift_time_constant = 900.0f;
  float vertical_drift_time_constant = 400.0f;

  // Whether walls, roofs and trees keep its signals away
  bool needs_open_sky = false;
  // The names of things that let them pass, in which a * stands for any letters
  std::vector<std::string> hidden_objects;

  uint32_t noise_seed = 0;
};

//! GPS sensor

class Gps : public Sensor {
 public:
  Gps();

  const GpsParams& GetGpsSettings() const;

  void BeginUpdate();
  void Update(const TimeNano, const TimeNano) override;
  GpsMessage getOutput() const;
  void EndUpdate();

  bool LooksAround() const override;
  void LookAt(Surroundings* surroundings, const std::string& robot) override;

 private:
  friend class Robot;
  friend class SensorImpl;

  Gps(const std::string& id, bool is_enabled, const std::string& parent_link,
      const Logger& logger, const TopicManager& topic_manager,
      const std::string& parent_topic_path,
      const ServiceManager& service_manager, const StateManager& state_manager);

  void Load(ConfigJson config_json) override;

  void Initialize(const Kinematics&, const Environment&) override;

  class Impl;
  class Loader;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SENSORS_GPS_HPP_
