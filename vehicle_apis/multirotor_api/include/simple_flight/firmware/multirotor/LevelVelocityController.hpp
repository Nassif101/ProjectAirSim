// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_LEVELVELOCITYCONTROLLER_HPP_
#define MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_LEVELVELOCITYCONTROLLER_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "../Params.hpp"
#include "../PidController.hpp"
#include "../interfaces/CommonStructs.hpp"
#include "../interfaces/IAxisController.hpp"
#include "../interfaces/IBoardClock.hpp"
#include "../interfaces/IGoal.hpp"
#include "../interfaces/IUpdatable.hpp"
#include "AngleLevelController.hpp"
#include "VelocityController.hpp"

namespace simple_flight {

// The push that turned out to be needed against wind, drag and weight, along
// north, east and down: how far to lean (radians), and for the throttle 1 is
// none and -1 is full.
using LearnedPush = Axis3r;

// Controls the speed along level axes: forward, right and down for someone who
// turns with the drone but does not lean with it. Used for precise control
// instead of VelocityController, which has these weaknesses:
// - It measures along the leaning drone's own axes, so flying forward looks
//   like sinking and it climbs.
// - It only leans while there is a speed error, so with wind or drag an error
//   always remains. This one adds up the error until none is left.
class LevelVelocityController : public IAxisController,
                                public IGoal  // for internal child controller
{
 public:
  // `learned` belongs to the caller, so that it outlives this controller. The
  // controllers of all axes share it.
  LevelVelocityController(Params* params, const IBoardClock* clock,
                          LearnedPush* learned,
                          VelocityFrameType frame = VelocityFrameType::kWorld)
      : params_(params), clock_(clock), learned_(learned), frame_(frame) {}

  void Initialize(unsigned int axis, const IGoal* goal,
                  const IStateEstimator* state_estimator) override {
    if (axis != 0 && axis != 1 && axis != 3)
      throw std::invalid_argument(
          "LevelVelocityController only supports axis 0, 1 and 3 but it was " +
          std::to_string(axis));

    axis_ = axis;
    goal_ = goal;
    state_estimator_ = state_estimator;

    // Leaning forward and sideways share one limit, so both of their
    // controllers need to know both pushes.
    for (unsigned int i = 0; i < Axis4r::AxisCount(); ++i) {
      pids_[i].reset();
      if (i != axis && !(axis < 2 && i < 2)) continue;
      // The error is added up in Learn(), not here
      const float unit = GetUnit(i);
      PidConfig<float> config(params_->velocity_pid.p[i] * unit, 0.0f,
                              params_->velocity_pid.d[i] * unit);
      config.output_bias = params_->velocity_pid.output_bias[i] * unit;
      config.min_output = std::numeric_limits<float>::lowest();
      config.max_output = std::numeric_limits<float>::max();
      pids_[i].reset(new PidController<float>(clock_, config));
    }

    child_mode_ = GoalMode::GetUnknown();
    child_controller_.reset();
    if (axis_ != 3) {
      child_mode_[axis_] = GoalModeType::kAngleLevel;
      child_controller_.reset(new AngleLevelController(params_, clock_));
      child_controller_->Initialize(axis_, this, state_estimator_);
    }
  }

  void Reset() override {
    IAxisController::Reset();

    for (auto& pid : pids_) {
      if (pid != nullptr) pid->Reset();
    }
    if (child_controller_ != nullptr) child_controller_->Reset();
    child_goal_ = Axis4r();
    output_ = TReal();
    last_time_ = clock_->Micros();
  }

  void Update() override {
    IAxisController::Update();

    const Axis3r angles = state_estimator_->GetAngles();
    const TReal heading = angles.Yaw();
    const Axis4r goal = GetGoalLevel(heading);
    const Axis4r measured =
        ToLevel(state_estimator_->GetLinearVelocity(), heading);
    const Axis4r learned = ToLevel(*learned_, heading);

    Axis4r push;
    for (unsigned int i = 0; i < Axis4r::AxisCount(); ++i) {
      if (pids_[i] == nullptr) continue;
      pids_[i]->SetGoal(goal[i]);
      pids_[i]->SetMeasured(measured[i]);
      pids_[i]->Update();
      push[i] = pids_[i]->GetOutput() + learned[i];
    }

    const TReal error = goal[axis_] - measured[axis_];
    const bool is_at_limit = axis_ == 3
                                 ? SetThrottle(push[axis_], error, angles)
                                 : SetLean(push, error);
    Learn(error, heading, is_at_limit);
  }

  TReal GetOutput() override { return output_; }

  /********************  IGoal ********************/
  const Axis4r& GetGoalValue() const override { return child_goal_; }

  const GoalMode& GetGoalMode() const override { return child_mode_; }

 private:
  // From north, east, down to this order: right, forward, unused, down
  static Axis4r ToLevel(const Axis3r& world, TReal heading) {
    const TReal c = std::cos(heading), s = std::sin(heading);
    return Axis4r(c * world.Y() - s * world.X(), c * world.X() + s * world.Y(),
                  0, world.Z());
  }

  Axis4r GetGoalLevel(TReal heading) const {
    const Axis4r& goal = goal_->GetGoalValue();
    // What the API calls the body frame is level already
    return frame_ == VelocityFrameType::kBody
               ? goal
               : ToLevel(Axis4r::Axis4ToXyz(goal, true), heading);
  }

  // What an output of 1 means: the largest lean in radians, or no throttle
  TReal GetUnit(unsigned int axis) const {
    return axis == 3
               ? 1
               : std::max(params_->angle_level_pid.max_limit[axis], 0.001f);
  }

  // These two return true if there is no more they can do about the error.

  bool SetLean(const Axis4r& push, TReal error) {
    // Limit the whole lean, not each direction: diagonally the drone would
    // lean so far that the rotors can no longer hold it up.
    const TReal size = std::hypot(push[0] / GetUnit(0), push[1] / GetUnit(1));
    const bool can_lean = !goal_->MustLiftOff();
    const TReal limited =
        can_lean ? push[axis_] / std::max(size, TReal(1)) : TReal(0);
    // Rolling right moves it right, but pitching up moves it back
    child_goal_[axis_] = axis_ == 0 ? limited : -limited;
    child_controller_->Update();
    output_ = child_controller_->GetOutput();
    return size > 1 && error * push[axis_] > 0;
  }

  bool SetThrottle(TReal push, TReal error, const Axis3r& angles) {
    const TReal upwards = (1 - push) / 2;  // 1 to -1 --> 0 to 1
    const TReal lowest = params_->velocity_pid.min_throttle;
    output_ =
        std::min(std::max(upwards, lowest) / GetUpwardShare(angles), TReal(1));
    return error < 0 ? output_ >= 1 : upwards <= lowest;
  }

  void Learn(TReal error, TReal heading, bool is_at_limit) {
    const int64_t now = clock_->Micros();
    const TReal dt = (now - last_time_) * 1E-6f;
    last_time_ = now;
    // Otherwise it would save up push that it has to get rid of again later
    if (is_at_limit) return;

    const TReal more =
        params_->velocity_pid.i[axis_] * GetUnit(axis_) * error * dt;
    switch (axis_) {
      case 0:  // to the right
        learned_->X() -= std::sin(heading) * more;
        learned_->Y() += std::cos(heading) * more;
        break;
      case 1:  // forward
        learned_->X() += std::cos(heading) * more;
        learned_->Y() += std::sin(heading) * more;
        break;
      default:
        learned_->Z() += more;
    }
  }

  unsigned int axis_;
  const IGoal* goal_;
  const IStateEstimator* state_estimator_;

  Params* params_;
  const IBoardClock* clock_;
  LearnedPush* learned_;
  const VelocityFrameType frame_;

  GoalMode child_mode_;
  Axis4r child_goal_;
  TReal output_;
  int64_t last_time_ = 0;

  std::unique_ptr<PidController<float>> pids_[4];  // only those it needs
  std::unique_ptr<IAxisController> child_controller_;
};

}  // namespace simple_flight

#endif  // MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_LEVELVELOCITYCONTROLLER_HPP_
