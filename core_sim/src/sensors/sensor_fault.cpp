// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "sensor_fault.hpp"

#include <cmath>

#include "core_sim/error.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

SensorFault::Type GetTypeFromName(const std::string& name) {
  if (name == "none") return SensorFault::Type::kNone;
  if (name == "stop") return SensorFault::Type::kStop;
  if (name == "freeze") return SensorFault::Type::kFreeze;
  if (name == "drift") return SensorFault::Type::kDrift;
  if (name == "block") return SensorFault::Type::kBlock;
  throw Error("A sensor cannot have the fault '" + name +
              "', only 'stop', 'freeze', 'drift', 'block' or 'none'.");
}

void CheckDrift(const std::vector<float>& drift, size_t value_count) {
  if (value_count == 0) throw Error("This kind of sensor cannot drift.");
  if (drift.empty() || drift.size() > value_count) {
    throw Error("The drift of this sensor needs 1 to " +
                std::to_string(value_count) + " numbers, but got " +
                std::to_string(drift.size()) + ".");
  }
  for (const float value : drift) {
    if (!std::isfinite(value))
      throw Error("The drift of a sensor has to be finite.");
  }
}

}  // namespace

void SensorFault::Set(const std::string& name, double seconds,
                      const std::vector<float>& drift, size_t value_count,
                      bool has_tube) {
  const Type type = GetTypeFromName(name);
  if (type == Type::kBlock && !has_tube)
    throw Error("Only the tube of an airspeed sensor can be blocked.");
  // The clock cannot count more than 292 years
  if (!(seconds >= 0.0 && seconds < 9e9))
    throw Error("A fault cannot last " + std::to_string(seconds) + " s.");
  if (type == Type::kDrift) {
    CheckDrift(drift, value_count);
  } else if (!drift.empty()) {
    throw Error("Only the fault 'drift' takes numbers for it, not '" + name +
                "'.");
  }

  next_.type = type;
  next_.drift = drift;
  next_.duration = static_cast<TimeNano>(std::llround(seconds * 1e9));
  has_next_ = true;
}

void SensorFault::Update(TimeNano now) {
  if (!has_next_) return;
  before_ = now_;
  now_ = next_;
  now_.start = now;
  has_next_ = false;
}

SensorFault::Type SensorFault::GetType(TimeNano time) const {
  const Fault& fault = GetFault(time);
  const TimeNano age = time - fault.start;
  const bool is_over = fault.duration > 0 && age >= fault.duration;
  return age < 0 || is_over ? Type::kNone : fault.type;
}

float SensorFault::GetDrift(size_t value, TimeNano time) const {
  const Fault& fault = GetFault(time);
  if (GetType(time) != Type::kDrift || value >= fault.drift.size()) return 0.0f;
  return static_cast<float>((time - fault.start) * 1e-9 * fault.drift[value]);
}

}  // namespace projectairsim
}  // namespace microsoft
