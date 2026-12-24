// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_POSITIONCONTROLLER_HPP_
#define MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_POSITIONCONTROLLER_HPP_

#include "../Params.hpp"
#include "../PidController.hpp"
#include "../interfaces/CommonStructs.hpp"
#include "../interfaces/IAxisController.hpp"
#include "../interfaces/IBoardClock.hpp"
#include "../interfaces/IGoal.hpp"
#include "../interfaces/IUpdatable.hpp"
#include "LevelVelocityController.hpp"
#include "VelocityController.hpp"

namespace simple_flight {

class PositionController : public IAxisController,
                           public IGoal  // for internal child controller
{
 public:
  // `learned` is only needed for precise control, see LevelVelocityController
  PositionController(Params* params, const IBoardClock* clock = nullptr,
                     LearnedPush* learned = nullptr)
      : params_(params), clock_(clock), learned_(learned) {}

  void Initialize(unsigned int axis, const IGoal* goal,
                  const IStateEstimator* state_estimator) override {
    if (axis == 2)
      throw std::invalid_argument(
          "PositionController does not support yaw axis i.e. " +
          std::to_string(axis));

    axis_ = axis;
    goal_ = goal;
    state_estimator_ = state_estimator;

    // we will be setting goal for child controller so we need these two things
    velocity_mode_ = GoalMode::GetUnknown();

    // initialize parent PIDs. Rolling and pitching each need the velocities
    // along both horizontal world axes, because it depends on the heading which
    // of them they work along.
    for (unsigned int i = 0; i < Axis4r::AxisCount(); ++i) {
      const bool is_needed = i == axis || (axis < 2 && i < 2);
      if (!is_needed) {
        pids_[i].reset();
        continue;
      }
      pids_[i].reset(new PidController<float>(
          clock_, PidConfig<float>(params_->position_pid.p[i],
                                   params_->position_pid.i[i],
                                   params_->position_pid.d[i])));
      velocity_mode_[i] = GoalModeType::kVelocityWorld;
    }

    // initialize child controller
    if (params_->precise_control)
      velocity_controller_.reset(
          new LevelVelocityController(params_, clock_, learned_));
    else
      velocity_controller_.reset(new VelocityController(params_, clock_));
    velocity_controller_->Initialize(axis, this, state_estimator_);
  }

  void Reset() override {
    IAxisController::Reset();

    for (auto& pid : pids_) {
      if (pid != nullptr) pid->Reset();
    }
    velocity_controller_->Reset();
    velocity_goal_ = Axis4r();
    output_ = TReal();
  }

  void Update() override {
    IAxisController::Update();

    const Axis4r& goal_position_world = goal_->GetGoalValue();
    const Axis4r& measured_position_world =
        Axis4r::XyzToAxis4(state_estimator_->GetPosition(), true);
    for (unsigned int i = 0; i < Axis4r::AxisCount(); ++i) {
      if (pids_[i] == nullptr) continue;
      pids_[i]->SetGoal(goal_position_world[i]);
      pids_[i]->SetMeasured(measured_position_world[i]);
      pids_[i]->Update();
      velocity_goal_[i] =
          pids_[i]->GetOutput() * params_->velocity_pid.max_limit[i];
    }

    // use this to drive child controller
    velocity_controller_->Update();

    // final output
    output_ = velocity_controller_->GetOutput();
  }

  TReal GetOutput() override { return output_; }

  /********************  IGoal ********************/
  const Axis4r& GetGoalValue() const override { return velocity_goal_; }

  const GoalMode& GetGoalMode() const override { return velocity_mode_; }

  bool MustLiftOff() const override { return goal_->MustLiftOff(); }

 private:
  unsigned int axis_;
  const IGoal* goal_;
  const IStateEstimator* state_estimator_;

  GoalMode velocity_mode_;
  Axis4r velocity_goal_;

  TReal output_;

  Params* params_;
  const IBoardClock* clock_;
  LearnedPush* learned_;
  std::unique_ptr<PidController<float>> pids_[4];  // only those it needs
  std::unique_ptr<IAxisController> velocity_controller_;
};

}  // namespace simple_flight

#endif  // MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_POSITIONCONTROLLER_HPP_