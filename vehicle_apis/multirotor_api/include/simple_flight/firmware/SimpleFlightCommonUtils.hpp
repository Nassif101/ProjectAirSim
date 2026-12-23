// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_SIMPLEFLIGHTCOMMONUTILS_HPP_
#define MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_SIMPLEFLIGHTCOMMONUTILS_HPP_

#include <algorithm>
#include <cmath>

#include "interfaces/CommonStructs.hpp"

// Call this on a function parameter to suppress the unused paramter warning
template <class T>
inline void unused_simpleflight(T const& result) {
  static_cast<void>(result);
}

namespace simple_flight {

// How fast to approach a goal at this distance: near it, `gain` for each unit
// of distance. Further away, or without a gain, as fast as braking with
// `braking` still stops it in time.
inline float GetApproachSpeed(float distance, float gain, float braking) {
  const float near = gain > 0 ? braking / (gain * gain) : 0;
  return distance < near ? gain * distance
                         : std::sqrt(braking * (2 * distance - near));
}

// How much of the thrust holds a drone up that leans by these angles. Beyond 60
// degrees it can't keep its height anyway, so the share never gets below 0.5.
inline float GetUpwardShare(const Axis3r& angles) {
  return std::max(std::cos(angles.Roll()) * std::cos(angles.Pitch()), 0.5f);
}

}  // namespace simple_flight

#endif  // MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_SIMPLEFLIGHTCOMMONUTILS_HPP_