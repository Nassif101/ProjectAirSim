// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_CASCADECONTROLLER_HPP_
#define MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_CASCADECONTROLLER_HPP_

#include <array>
#include <exception>
#include <string>

#include "../interfaces/ICommLink.hpp"
#include "../interfaces/IController.hpp"
#include "../interfaces/IGoal.hpp"
#include "../interfaces/IStateEstimator.hpp"
#include "AngleLevelController.hpp"
#include "AngleRateController.hpp"
#include "ConstantOutputController.hpp"
#include "LevelVelocityController.hpp"
#include "PassthroughController.hpp"
#include "PositionController.hpp"
#include "VelocityController.hpp"

namespace simple_flight {

class CascadeController : public IController {
 public:
  CascadeController(Params* params, const IBoardClock* clock,
                    ICommLink* comm_link)
      : params_(params), clock_(clock), comm_link_(comm_link) {}

  void Initialize(const IGoal* goal,
                  const IStateEstimator* state_estimator) override {
    goal_ = goal;
    state_estimator_ = state_estimator;
  }

  void Reset() override {
    IController::Reset();

    last_goal_mode_ = GoalMode::GetUnknown();
    // It starts with the throttle that it needs to hover, see SetThrottle()
    learned_push_ = LearnedPush(0, 0, 1 - 2 * params_->hover_throttle);
    output_ = AxisNr();

    for (unsigned int axis = 0; axis < Axis4r::AxisCount(); ++axis) {
      if (axis_controllers_[axis] != nullptr) axis_controllers_[axis]->Reset();
    }
  }

  void Update() override {
    IController::Update();

    const auto& goal_mode = goal_->GetGoalMode();
    const auto& goal_val = goal_->GetGoalValue();

    // common_utils::Utils::log(common_utils::Utils::stringf("Pos: %s",
    // state_estimator_->getPosition().toString().c_str()));

    // if (!goal_mode.equals4(last_goal_mode_)) {
    //    common_utils::Utils::log(common_utils::Utils::stringf("GoalMode: %s",
    //    goal_mode.toString().c_str()));
    //}
    if (!goal_val.Equals4(last_goal_val_)) {
      // common_utils::Utils::log(common_utils::Utils::stringf("GoalVal : %s",
      // goal_val.toString().c_str()));
      last_goal_val_ = goal_val;
    }

    // On the ground it can't lean into the wind. Trying to would take so much
    // power that it might not lift off again.
    if (goal_->IsOnGround()) learned_push_.X() = learned_push_.Y() = 0;

    const bool gains_changed = params_->HaveGainsChanged(seen_gains_);
    for (unsigned int axis = 0; axis < Axis4r::AxisCount(); ++axis) {
      const bool must_keep_level = MustKeepLevel(axis);
      // re-create axis controllers if goal mode was changed since last time
      if (goal_mode[axis] != last_goal_mode_[axis] || gains_changed ||
          must_keep_level != keeps_level_[axis]) {
        switch (must_keep_level ? GoalModeType::kAngleLevel : goal_mode[axis]) {
          case GoalModeType::kAngleRate:
            axis_controllers_[axis].reset(
                new AngleRateController(params_, clock_));
            break;
          case GoalModeType::kAngleLevel:
            axis_controllers_[axis].reset(
                new AngleLevelController(params_, clock_));
            break;
          case GoalModeType::kVelocityWorld:
            axis_controllers_[axis] =
                MakeVelocityController(VelocityFrameType::kWorld);
            break;
          case GoalModeType::kVelocityBody:
            axis_controllers_[axis] =
                MakeVelocityController(VelocityFrameType::kBody);
            break;
          case GoalModeType::kPositionWorld:
            axis_controllers_[axis].reset(
                new PositionController(params_, clock_, &learned_push_));
            break;
          case GoalModeType::kPassthrough:
            axis_controllers_[axis].reset(new PassthroughController());
            break;
          case GoalModeType::kUnknown:
            axis_controllers_[axis].reset(nullptr);
            break;
          case GoalModeType::kConstantOutput:
            axis_controllers_[axis].reset(new ConstantOutputController());
            break;
          default:
            throw std::invalid_argument(
                "Axis controller type is not yet implemented for axis " +
                std::to_string(axis));
        }
        last_goal_mode_[axis] = goal_mode[axis];
        keeps_level_[axis] = must_keep_level;

        // initialize axis controller
        if (axis_controllers_[axis] != nullptr) {
          axis_controllers_[axis]->Initialize(
              axis, must_keep_level ? &level_goal_ : goal_, state_estimator_);
          axis_controllers_[axis]->Reset();
        }
      }

      // update axis controller
      if (axis_controllers_[axis] != nullptr) {
        axis_controllers_[axis]->Update();
        output_[axis] = axis_controllers_[axis]->GetOutput();
      } else
        comm_link_->Log(std::string("Axis controller type is not set for axis ")
                            .append(std::to_string(axis)),
                        ICommLink::kLogLevelInfo);
    }
  }

  const AxisNr& GetOutput() override { return output_; }

 private:
  // Tells a controller not to lean
  class LevelGoal : public IGoal {
   public:
    const Axis4r& GetGoalValue() const override { return angles_; }
    const GoalMode& GetGoalMode() const override { return modes_; }

   private:
    Axis4r angles_ = Axis4r(0, 0, 0, 0);
    GoalMode modes_ = GoalMode::GetUnknown();
  };

  // A drone that does not know how fast it moves would soon race off if it
  // tried to hold its speed. If it keeps level, only the wind carries it away.
  bool MustKeepLevel(unsigned int axis) const {
    const GoalModeType mode = goal_->GetGoalMode()[axis];
    return axis < 2 && !state_estimator_->KnowsSpeed() &&
           (mode == GoalModeType::kVelocityWorld ||
            mode == GoalModeType::kVelocityBody ||
            mode == GoalModeType::kPositionWorld);
  }

  std::unique_ptr<IAxisController> MakeVelocityController(
      VelocityFrameType frame) {
    if (params_->precise_control)
      return std::unique_ptr<IAxisController>(
          new LevelVelocityController(params_, clock_, &learned_push_, frame));
    return std::unique_ptr<IAxisController>(
        new VelocityController(params_, clock_, frame));
  }

  Params* params_;
  const IBoardClock* clock_;

  const IGoal* goal_;
  const IStateEstimator* state_estimator_;
  ICommLink* comm_link_;

  AxisNr output_;
  LearnedPush learned_push_;  // kept when the goal mode changes

  GoalMode last_goal_mode_;
  int seen_gains_ = 0;  // see Params::HaveGainsChanged()
  Axis4r last_goal_val_;

  std::unique_ptr<IAxisController> axis_controllers_[Axis4r::AxisCount()];
  LevelGoal level_goal_;
  std::array<bool, Axis4r::AxisCount()> keeps_level_ = {};
};

}  // namespace simple_flight

#endif  // MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_CASCADECONTROLLER_HPP_