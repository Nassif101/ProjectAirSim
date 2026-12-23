// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SENSORS_IMU_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SENSORS_IMU_HPP_

#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "core_sim/message/imu_message.hpp"
#include "core_sim/sensors/sensor.hpp"
#include "core_sim/transforms/transform.hpp"

namespace microsoft {
namespace projectairsim {

class ConfigJson;
class Logger;
class SensorImpl;
class TopicManager;
class StateManager;
class ServiceManager;

//! IMU parameters
// See docs/sensors/imu.md for info

struct ImuParams {
  struct Accelerometer {
    float gravity =
        9.80665f;  // m/s^2  TODO: Use value def by phy engine
    float velocity_random_walk = 0.24f * gravity / 1.0E3f;
    float tau = 800;
    float bias_stability = 36.0f * 1E-6f * gravity;
    Vector3 turn_on_bias = Vector3(0, 0, 0);
    float turn_on_bias_sigma = 0.0f;  // m/s^2, different for each IMU and seed
  } accelerometer;

  struct Gyroscope {
    float angle_random_walk =
        0.3 / sqrt(3600.f) * M_PI / 180;  // deg/sqrt(hr) --> rad/sqrt(sec)
    float tau = 500;
    float bias_stability = 4.6f / 3600 * M_PI / 180;  // deg/hr --> rad/sec
    Vector3 turn_on_bias = Vector3(0, 0, 0);
    float turn_on_bias_sigma = 0.0f;  // rad/s, different for each IMU and seed
  } gyro;

  // How strongly the spinning motors shake the IMU on each axis. The strength
  // grows with their speed squared, as the force of an unbalanced propeller.
  struct Vibration {
    float accelerometer = 0.0f;  // m/s^2 (rms) at `motor_speed`
    float gyroscope = 0.0f;      // rad/s (rms) at `motor_speed`
    float motor_speed = 0.0f;    // revolutions per minute
    int propeller_blades = 2;
  } vibration;

  // The slowly changing error of the reported orientation
  struct Orientation {
    float tilt_error = 0.0f;     // Standard deviation of roll and pitch (rad)
    float heading_error = 0.0f;  // Standard deviation of the heading (rad)
    float error_time_constant = 60.0f;  // Time over which they change (s)
  } orientation;

  float update_frequency = 0.0f;  // Readings per second, 0 = one in every step
  float update_latency = 0.0f;    // Age of a reading when it comes out (s)

  uint32_t noise_seed = 0;  // Other seeds give other errors

  float min_sample_time = 1 / 1000.0f;  // Internal IMU frequency
};

//! IMU sensor type

class Imu : public Sensor {
 public:
  Imu();

  const ImuParams& GetImuSettings() const;

  void BeginUpdate();
  void Update(const TimeNano, const TimeNano) override;

  // Rotation speeds of the robot's motors (rad/s), which make the IMU shake
  void SetMotorSpeeds(const std::vector<float>& motor_speeds);

  ImuMessage getOutput() const;
  void EndUpdate();

 private:
  friend class Robot;
  friend class SensorImpl;

  Imu(const std::string& id, bool is_enabled, const std::string& parent_link,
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

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SENSORS_IMU_HPP_
