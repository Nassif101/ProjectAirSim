// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_SENSORS_SENSOR_FAULT_HPP_
#define CORE_SIM_SRC_SENSORS_SENSOR_FAULT_HPP_

#include <string>
#include <vector>

#include "core_sim/clock.hpp"

namespace microsoft {
namespace projectairsim {

// What a sensor does wrong because a client wants to see what happens then.
// See docs/faults.md
class SensorFault {
 public:
  enum class Type {
    kNone,
    kStop,    // It tells nothing any more
    kFreeze,  // It tells its last reading again and again
    kDrift,   // Its readings run away
    kBlock    // Its tube is blocked, only for airspeed sensors
  };

  // The new fault starts with the next step and ends the last one. It stays for
  // so many simulated seconds, or with 0 until there is another one. `drift` is
  // what a drifting sensor adds to each of its values per second. It has
  // `value_count` values that can drift. `has_tube` tells whether it can be
  // blocked. Throws an Error that tells what is wrong with this.
  void Set(const std::string& type, double seconds,
           const std::vector<float>& drift, size_t value_count,
           bool has_tube = false);

  // To be called in every step before the sensor tells something
  void Update(TimeNano now);

  // What is wrong with a reading of this time. It may also be from before the
  // last change, because some readings take a while, such as pictures.
  Type GetType(TimeNano time) const;

  // How much this value of a reading is off
  float GetDrift(size_t value, TimeNano time) const;

 private:
  struct Fault {
    Type type = Type::kNone;
    std::vector<float> drift;
    TimeNano duration = 0;
    TimeNano start = 0;
  };

  const Fault& GetFault(TimeNano time) const {
    return time < now_.start ? before_ : now_;
  }

  Fault before_, now_, next_;
  bool has_next_ = false;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_SENSORS_SENSOR_FAULT_HPP_
