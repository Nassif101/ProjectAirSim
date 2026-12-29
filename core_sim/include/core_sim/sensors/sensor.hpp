// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SENSORS_SENSOR_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SENSORS_SENSOR_HPP_

#include <memory>
#include <string>
#include <vector>

#include "core_sim/environment.hpp"
#include "core_sim/physics_common_types.hpp"
#include "core_sim/transforms/transform.hpp"

namespace microsoft {
namespace projectairsim {

class SensorImpl;
class ConfigJson;
class logger;
class MovingPlace;
class Surroundings;

enum class SensorType {
  kCamera = 0,
  kBarometer = 1,
  kImu = 2,
  kGps = 3,
  kMagnetometer = 4,
  kDistanceSensor = 5,
  kLidar = 6,
  kRadar = 7,
  kAirspeed = 8,
  kBattery = 9,
  kOpticalFlow = 10,
};

// abstract base class
class Sensor {
 public:
  virtual ~Sensor() {}

  bool IsLoaded() const;

  void BeginUpdate();

  void EndUpdate();

  const std::string& GetId() const;
  SensorType GetType() const;
  bool IsEnabled() const;
  void SetEnabled(bool is_enabled);
  bool IsUpdating() const;
  const std::string& GetParentLink() const;

  // Makes the sensor fail from the next step on: "stop", "freeze" or "drift".
  // With "none" it works again. See docs/faults.md
  void SetFault(const std::string& fault, double seconds = 0.0,
                const std::vector<float>& drift = {});

  // Whether it tells nothing at the moment because of a fault
  bool HasStopped() const;

  virtual void Initialize(const Kinematics&, const Environment&) = 0;

  virtual void Update(const TimeNano, const TimeNano) = 0;

  // Whether it shoots rays to find out what is around it
  virtual bool LooksAround() const { return false; }

  // Lets a sensor that looks around do that here by itself, on this robot.
  // Until then, the program that shows the scene has to do it.
  virtual void LookAt(Surroundings* /*surroundings*/,
                      const std::string& /*robot*/) {}

  // How its robot moved in the step that its next update is for
  virtual void SetRobotWay(const MovingPlace& /*way*/) {}

 protected:
  explicit Sensor(const std::shared_ptr<SensorImpl>& pimpl);

  virtual void Load(ConfigJson config_json) = 0;

  std::shared_ptr<SensorImpl> pimpl;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SENSORS_SENSOR_HPP_
