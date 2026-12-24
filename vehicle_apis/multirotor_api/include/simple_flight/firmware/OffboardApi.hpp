// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_OFFBOARDAPI_HPP_
#define MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_OFFBOARDAPI_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>

#include "Params.hpp"
#include "RemoteControl.hpp"
#include "interfaces/CommonStructs.hpp"
#include "interfaces/ICommLink.hpp"
#include "interfaces/IGoal.hpp"
#include "interfaces/IOffboardApi.hpp"
#include "interfaces/IStateEstimator.hpp"
#include "interfaces/IUpdatable.hpp"

namespace simple_flight {

class OffboardApi : public IUpdatable, public IOffboardApi {
 public:
  OffboardApi(const Params* params, const IBoardClock* clock,
              const IBoardInputPins* board_inputs,
              IStateEstimator* state_estimator,
              IStateEstimator* state_estimator_fw, ICommLink* comm_link)
      : params_(params),
        rc_(params, clock, board_inputs, &vehicle_state_, state_estimator,
            comm_link),
        state_estimator_(state_estimator),
        state_estimator_fw_(state_estimator_fw),
        comm_link_(comm_link),
        clock_(clock),
        landed_(true) {}

  void Reset() override {
    IUpdatable::Reset();

    vehicle_state_.SetState(params_->default_vehicle_state);
    rc_.Reset();
    has_api_control_ = false;
    landed_ = true;
    takenoff_ = false;
    UpdateGoalFromRc();
    Ask(goal_, goal_mode_);
    TakeOverAskedGoal();
    is_first_update_ = true;
    has_left_ground_ = false;
    is_heading_kept_ = false;
    asked_throttle_ = 0;
    standing_since_ = goal_timestamp_;
    falls_since_ = goal_timestamp_;
    last_sinking_ = 0;
  }

  void Update() override {
    IUpdatable::Update();

    rc_.Update();
    const bool is_new_goal = TakeOverAskedGoal();
    const bool was_moved = params_->precise_control && WatchMotion();
    if (!has_api_control_)
      UpdateGoalFromRc();
    else if (params_->precise_control) {
      AdaptGoal(is_new_goal, was_moved);
    } else {
      if (takenoff_ && !waits_for_command_ &&
          (clock_->Millis() - goal_timestamp_ > params_->api_goal_timeout)) {
        if (!is_api_timedout_) {
          comm_link_->Log(
              "API call was not received, entering hover mode for safety");
          goal_mode_ = GoalMode::GetPositionMode();
          goal_ = Axis4r::XyzToAxis4(state_estimator_->GetPosition(), true);
          is_api_timedout_ = true;
        }
        // do not update goal_timestamp_
      }
    }
    // else leave the goal set by IOffboardApi API

    DetectLanding();
    DetectTakingOff();
  }

  /**************** IOffboardApi ********************/

  const Axis4r& GetGoalValue() const override { return goal_; }

  const GoalMode& GetGoalMode() const override { return goal_mode_; }

  bool IsOnGround() const override { return !has_left_ground_; }

  bool MustLiftOff() const override {
    return !has_left_ground_ && GetAskedSinking() < -kHeld;
  }

  // The controllers ask for this much throttle. The rotors may work harder than
  // that on average, if the drone wants to lean at the same time.
  void SetAskedThrottle(TReal throttle) { asked_throttle_ = throttle; }

  bool CanRequestApiControl(std::string& message) override {
    if (rc_.AllowApiControl())
      return true;
    else {
      message = "Remote Control switch position disallows API control";
      comm_link_->Log(message, ICommLink::kLogLevelError);
      return false;
    }
  }
  bool HasApiControl() override { return has_api_control_; }
  bool RequestApiControl(std::string& message) override {
    if (CanRequestApiControl(message)) {
      // initial value from RC for smooth transition
      if (!has_api_control_) Ask(rc_.GetGoalValue(), rc_.GetGoalMode());
      has_api_control_ = true;

      comm_link_->Log("requestApiControl was successful",
                      ICommLink::kLogLevelInfo);

      return true;
    } else {
      comm_link_->Log("requestApiControl failed", ICommLink::kLogLevelError);
      return false;
    }
  }
  void ReleaseApiControl() override {
    has_api_control_ = false;
    comm_link_->Log("releaseApiControl was successful",
                    ICommLink::kLogLevelInfo);
  }
  bool SetGoalAndMode(const Axis4r* goal, const GoalMode* goal_mode,
                      std::string& message) override {
    if (has_api_control_) {
      std::lock_guard<std::mutex> lock(asked_mutex_);
      if (goal != nullptr) asked_goal_ = *goal;
      if (goal_mode != nullptr) asked_goal_mode_ = *goal_mode;
      asked_timestamp_ = clock_->Millis();
      asked_to_wait_ = false;
      is_asked_ = true;
      return true;
    } else {
      message = "requestApiControl() must be called before using API control";
      comm_link_->Log(message, ICommLink::kLogLevelError);
      return false;
    }
  }

  bool Arm(std::string& message) override {
    if (has_api_control_) {
      if (vehicle_state_.GetState() == VehicleStateType::kArmed) {
        message = "Vehicle is already armed";
        comm_link_->Log(message, ICommLink::kLogLevelInfo);
        return true;
      } else if ((vehicle_state_.GetState() == VehicleStateType::kInactive ||
                  vehicle_state_.GetState() == VehicleStateType::kDisarmed ||
                  vehicle_state_.GetState() ==
                      VehicleStateType::kBeingDisarmed)) {
        vehicle_state_.SetState(VehicleStateType::kArmed);
        Ask(Axis4r(0, 0, 0, params_->rc.min_angling_throttle),
            GoalMode::GetAllRateMode(), true);

        message = "Vehicle is armed";
        comm_link_->Log(message, ICommLink::kLogLevelInfo);
        return true;
      } else {
        message =
            "Vehicle cannot be armed because it is not in Inactive, Disarmed "
            "or BeingDisarmed state";
        comm_link_->Log(message, ICommLink::kLogLevelError);
        return false;
      }
    } else {
      message =
          "Vehicle cannot be armed via API because API has not been given "
          "control";
      comm_link_->Log(message, ICommLink::kLogLevelError);
      return false;
    }
  }

  bool Disarm(std::string& message) override {
    if (has_api_control_ &&
        (vehicle_state_.GetState() == VehicleStateType::kActive ||
         vehicle_state_.GetState() == VehicleStateType::kArmed ||
         vehicle_state_.GetState() == VehicleStateType::kBeingArmed)) {
      vehicle_state_.SetState(VehicleStateType::kDisarmed);
      Ask(Axis4r(0, 0, 0, 0), GoalMode::GetAllRateMode(), true);

      message = "Vehicle is disarmed";
      comm_link_->Log(message, ICommLink::kLogLevelInfo);
      return true;
    } else {
      message =
          "Vehicle cannot be disarmed because it is not in Active, Armed or "
          "BeingArmed state";
      comm_link_->Log(message, ICommLink::kLogLevelError);
      return false;
    }
  }

  VehicleStateType GetVehicleState() const override {
    return vehicle_state_.GetState();
  }

  const IStateEstimator& GetStateEstimator() override {
    return (params_->vtol.in_fixed_wing_mode ? *state_estimator_fw_
                                             : *state_estimator_);
  }

  bool GetLandedState() const override { return landed_; }

 private:
  void UpdateGoalFromRc() {
    goal_ = rc_.GetGoalValue();
    goal_mode_ = rc_.GetGoalMode();
  }

  // The API is called from other threads than Update(). A goal must not change
  // while the controllers work with it, or they could mix the value of one
  // command with the mode of another. So the API only asks for a goal, and
  // Update() takes it over in one piece.
  void Ask(const Axis4r& goal, const GoalMode& goal_mode,
           bool waits_for_command = false) {
    std::lock_guard<std::mutex> lock(asked_mutex_);
    asked_goal_ = goal;
    asked_goal_mode_ = goal_mode;
    asked_timestamp_ = clock_->Millis();
    asked_to_wait_ = waits_for_command;
    is_asked_ = true;
  }

  bool TakeOverAskedGoal() {
    std::lock_guard<std::mutex> lock(asked_mutex_);
    if (!is_asked_) return false;
    goal_ = asked_goal_;
    goal_mode_ = asked_goal_mode_;
    goal_timestamp_ = asked_timestamp_;
    waits_for_command_ = asked_to_wait_;
    is_api_timedout_ = false;
    is_asked_ = false;
    return true;
  }

  // Precise control: what it makes of the goal between and after the commands
  void AdaptGoal(bool is_new_goal, bool was_moved) {
    // On the ground it can't turn. It keeps the heading that it takes off with.
    if (was_moved || landed_) is_heading_kept_ = false;

    const bool is_quiet =
        clock_->Millis() - goal_timestamp_ > params_->api_goal_timeout;
    // A goal from before it was moved does not count anymore
    if (!waits_for_command_ && (is_quiet || (was_moved && !is_new_goal)))
      ContinueAlone(was_moved);

    if (is_new_goal || (takenoff_ && goal_mode_[2] == GoalModeType::kAngleRate))
      KeepHeading();
  }

  // Turning at 0 rad/s means to keep the heading. Otherwise every gust would
  // turn the drone a little further. But whoever asks for all three turn rates
  // takes care of the angles.
  void KeepHeading() {
    if (goal_mode_[2] != GoalModeType::kAngleRate || goal_[2] != 0 ||
        goal_mode_[0] == GoalModeType::kAngleRate) {
      is_heading_kept_ = false;
      return;
    }
    if (!is_heading_kept_) {
      // It has to stop turning first
      if (std::abs(state_estimator_->GetAngularVelocity().Yaw()) > kNotTurning)
        return;
      is_heading_kept_ = true;
      heading_ = state_estimator_->GetAngles().Yaw();
    }
    goal_mode_[2] = GoalModeType::kAngleLevel;
    goal_[2] = heading_;
  }

  // Without commands, the drone rests on the ground. In the air it finishes the
  // last bit to its goal and stays there. If the goal is far away, as after a
  // cancelled move, or if the drone was moved by hand, it brakes and stays
  // where it comes to a stop.
  void ContinueAlone(bool was_moved) {
    const bool is_armed = vehicle_state_.GetState() == VehicleStateType::kArmed;
    if (landed_ && is_armed && clock_->Millis() - falls_since_ >= kFallTime) {
      // The ground is gone, for example because set_pose() put it in the air
      SetFlying();
      is_api_timedout_ = false;
    }
    if (landed_) {
      goal_ =
          Axis4r(0, 0, 0, is_armed ? params_->rc.min_angling_throttle : 0.0f);
      goal_mode_ = GoalMode::GetAllRateMode();
      return;
    }
    // Perhaps it has just touched the ground. That will be clear in a moment.
    if (!was_moved && IsStanding()) return;

    const Axis4r position =
        Axis4r::XyzToAxis4(state_estimator_->GetPosition(), true);
    if (!is_api_timedout_ || was_moved) {
      if (!was_moved)
        comm_link_->Log("API call was not received, staying in place");
      is_api_timedout_ = true;
      // North and east belong together. Its controllers can't take one of them
      // for a place and the other for a speed.
      const bool is_near =
          std::hypot(goal_[0] - position[0], goal_[1] - position[1]) < kNear;
      const bool is_height_near = std::abs(goal_[3] - position[3]) < kNear;
      for (const int axis : {0, 1, 3}) {
        if (goal_mode_[axis] == GoalModeType::kPositionWorld && !was_moved &&
            (axis == 3 ? is_height_near : is_near))
          continue;
        goal_mode_[axis] = GoalModeType::kVelocityWorld;
        goal_[axis] = 0;
      }
      const TReal turn = GetTurn(state_estimator_->GetAngles().Yaw(), goal_[2]);
      if (goal_mode_[2] != GoalModeType::kAngleLevel || was_moved ||
          (!is_heading_kept_ && std::abs(turn) > kNearHeading)) {
        goal_mode_[2] = GoalModeType::kAngleRate;
        goal_[2] = 0;
      }
    }

    if (GetSpeed() > kStopped) return;
    for (const int axis : {0, 1, 3}) {
      if (goal_mode_[axis] == GoalModeType::kPositionWorld) continue;
      goal_mode_[axis] = GoalModeType::kPositionWorld;
      goal_[axis] = position[axis];
    }
  }

  // Notices when the drone leaves the ground. Returns true if it is suddenly
  // somewhere else or faces another way, as after set_pose().
  bool WatchMotion() {
    const Axis3r position = state_estimator_->GetPosition();
    const Axis3r spin = state_estimator_->GetAngularVelocity();
    const TReal heading = state_estimator_->GetAngles().Yaw();
    const TReal speed = GetSpeed();
    const int64_t now = clock_->Micros();
    if (is_first_update_) {
      is_first_update_ = false;
      stood_at_ = position.Z();
      last_position_ = position;
      last_heading_ = heading;
      last_time_ = stuck_since_ = now;
    }

    // It can have flown this far and turned this much by itself
    const TReal dt = (now - last_time_) * 1E-6f;
    const TReal way = speed * dt;
    const TReal turn = std::hypot(spin.X(), spin.Y(), spin.Z()) * dt;
    const bool was_moved =
        GetDistance(position, last_position_) > way + kJump ||
        std::abs(GetTurn(last_heading_, heading)) > turn + kTurnJump;
    last_position_ = position;
    last_heading_ = heading;
    last_time_ = now;

    // Only the height counts, because the rest of the position can drift while
    // it stands there, if it comes from a GPS
    if (was_moved && landed_) stood_at_ = position.Z();
    if (speed > kMoving || std::abs(position.Z() - stood_at_) > kAway)
      has_left_ground_ = true;
    // It can also touch the ground without landing there. Then it should climb
    // but does not move.
    if (speed > kMoving || GetAskedSinking() > -kMoving - kHeld)
      stuck_since_ = now;
    if (now - stuck_since_ > kStuckTime) {
      has_left_ground_ = false;
      stood_at_ = position.Z();
    }

    // A ship or a car that it stands on does not speed up downwards like this
    const TReal sinking = state_estimator_->GetLinearVelocity().Z();
    if (sinking - last_sinking_ <= kFalling * dt) falls_since_ = now / 1000;
    last_sinking_ = sinking;
    return was_moved;
  }

  static TReal GetDistance(const Axis3r& a, const Axis3r& b) {
    return std::hypot(a.X() - b.X(), a.Y() - b.Y(), a.Z() - b.Z());
  }

  // The shorter way round, to the right if it is positive
  static TReal GetTurn(TReal from_heading, TReal to_heading) {
    return std::remainder(to_heading - from_heading, 2 * kPI);
  }

  TReal GetSpeed() const {
    const Axis3r velocity = state_estimator_->GetLinearVelocity();
    return std::hypot(velocity.X(), velocity.Y(), velocity.Z());
  }

  bool IsStill() const {
    // and we are not currently moving (based on current velocities)
    auto angular = state_estimator_->GetAngularVelocity();
    auto velocity = state_estimator_->GetLinearVelocity();
    const bool is_moving = !IsAlmostZero(velocity.X()) ||
                           !IsAlmostZero(velocity.Y()) ||
                           !IsAlmostZero(velocity.Z());
    const bool is_turning = !IsAlmostZero(angular.Roll()) ||
                            !IsAlmostZero(angular.Pitch()) ||
                            !IsAlmostZero(angular.Yaw());
    // With precise control, turning does not count: with the noise of a gyro, a
    // drone that stands on the ground seems to turn all the time.
    return !is_moving && (params_->precise_control || !is_turning);
  }

  // Precise control: how fast it should go down
  TReal GetAskedSinking() const {
    switch (goal_mode_[3]) {
      case GoalModeType::kPositionWorld:
        return (goal_[3] - state_estimator_->GetPosition().Z()) *
               params_->position_pid.p.Throttle() *
               params_->velocity_pid.max_limit.Throttle();
      case GoalModeType::kVelocityWorld:
      case GoalModeType::kVelocityBody:
        return goal_[3];
      default:
        return 0;
    }
  }

  // Precise control: true if the drone is sent down, but does not sink as fast
  // as it should. If this lasts, the ground holds it.
  bool IsStanding() const {
    const TReal sinking = state_estimator_->GetLinearVelocity().Z();
    return GetAskedSinking() > kHeld + std::max(sinking, TReal(0)) && IsStill();
  }

  void DetectLanding() {
    // if we are not trying to move by setting motor outputs
    if (takenoff_) {
      // if (!isGreaterThanArmedThrottle(goal_.throttle())) {
      float checkThrottle = rc_.GetMotorOutput();
      bool is_landed = !IsGreaterThanArmedThrottle(checkThrottle) && IsStill();
      if (params_->precise_control) {
        // It could also be about to fall
        const uint64_t now = clock_->Millis();
        if (!is_landed && !IsStanding()) standing_since_ = now;
        // Coming down slowly in rising air looks the same for a moment, but
        // hardly ever with the lowest throttle
        const bool is_sure =
            is_landed ||
            asked_throttle_ < 1.01f * params_->velocity_pid.min_throttle;
        is_landed = now - standing_since_ >=
                    (is_sure ? kStandingTime : kLongStandingTime);
      }
      if (is_landed) {
        // then we must be landed...
        landed_ = true;
        takenoff_ = false;
        has_left_ground_ = false;
        stood_at_ = state_estimator_->GetPosition().Z();
      }
    }
  }

  void DetectTakingOff() {
    // if we are not trying to move by setting motor outputs
    if (!takenoff_) {
      float checkThrottle = rc_.GetMotorOutput();
      // TODO: better handling of landed & takenoff states
      // With precise control, it must have moved away or be about to lift off.
      // Shaking a little on the ground is not enough, or it would never stay
      // landed.
      const bool is_moving =
          params_->precise_control
              ? has_left_ground_ ||
                    asked_throttle_ >
                        std::max(0.9f * params_->hover_throttle,
                                 1.2f * params_->velocity_pid.min_throttle)
              : std::abs(state_estimator_->GetLinearVelocity().Z()) > 0.01f;
      if (IsGreaterThanArmedThrottle(checkThrottle) && is_moving) SetFlying();
    }
  }

  void SetFlying() {
    takenoff_ = true;
    landed_ = false;
    standing_since_ = clock_->Millis();
  }

  bool IsAlmostZero(float v) const { return std::abs(v) < kMovementTolerance; }
  bool IsGreaterThanArmedThrottle(float throttle) {
    return throttle > params_->MinArmedThrottle();
  }

 private:
  const TReal kMovementTolerance = (TReal)0.08;
  // With precise control:
  static constexpr TReal kStopped = 0.3f;         // m/s
  static constexpr TReal kNotTurning = 0.1f;      // rad/s
  static constexpr TReal kNear = 1.0f;            // m, moves end 0.5 m before
  static constexpr TReal kNearHeading = 0.3f;     // rad
  static constexpr TReal kJump = 0.1f;            // m
  static constexpr TReal kTurnJump = 0.05f;       // rad
  static constexpr TReal kMoving = 0.1f;          // m/s
  static constexpr TReal kAway = 0.1f;            // m
  static constexpr TReal kHeld = 0.02f;           // m/s, too slow by this much
  static constexpr int64_t kStuckTime = 200'000;  // microseconds
  static constexpr uint64_t kStandingTime = 500;  // milliseconds
  static constexpr uint64_t kLongStandingTime = 3000;
  static constexpr TReal kFalling = 5.0f;     // m/s^2, half of gravity
  static constexpr uint64_t kFallTime = 100;  // milliseconds
  const Params* params_;
  RemoteControl rc_;
  IStateEstimator* state_estimator_;
  IStateEstimator* state_estimator_fw_;
  ICommLink* comm_link_;
  const IBoardClock* clock_;

  VehicleState vehicle_state_;

  Axis4r goal_;
  GoalMode goal_mode_;
  uint64_t goal_timestamp_;

  // What the API asks for, until Update() takes it over
  std::mutex asked_mutex_;
  Axis4r asked_goal_;
  GoalMode asked_goal_mode_;
  uint64_t asked_timestamp_;
  bool asked_to_wait_;
  bool is_asked_ = false;

  // Only used with precise control
  bool is_heading_kept_;
  TReal heading_;  // the one it keeps
  bool is_first_update_;
  Axis3r last_position_;
  TReal last_heading_;
  int64_t last_time_;
  TReal last_sinking_;
  uint64_t falls_since_;
  int64_t stuck_since_;
  TReal stood_at_;  // height (down) before it left the ground
  bool has_left_ground_;
  uint64_t standing_since_;
  TReal asked_throttle_;

  bool has_api_control_;
  bool is_api_timedout_;
  bool waits_for_command_;  // the goal stays until then
  bool landed_, takenoff_;
};

}  // namespace simple_flight

#endif  // MULTIROTOR_API_SIMPLE_FLIGHT_FIRMWARE_OFFBOARDAPI_HPP_