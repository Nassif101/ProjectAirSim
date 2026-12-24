// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_INTERFACES_IGOAL_HPP_
#define MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_INTERFACES_IGOAL_HPP_

#include "CommonStructs.hpp"
#include "IUpdatable.hpp"

namespace simple_flight {

class IGoal {
 public:
  virtual const Axis4r& GetGoalValue() const = 0;
  virtual const GoalMode& GetGoalMode() const = 0;
  virtual bool IsOnGround() const { return false; }
  // True while it stands on the ground although it should climb. It must not
  // lean then, because that takes the power that it needs to lift off.
  virtual bool MustLiftOff() const { return false; }

  virtual ~IGoal() = default;
};

}  // namespace simple_flight

#endif  // MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_INTERFACES_IGOAL_HPP_