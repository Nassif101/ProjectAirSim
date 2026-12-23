// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_TEST_FLOWN_QUAD_HPP_
#define MULTIROTOR_API_TEST_FLOWN_QUAD_HPP_

#include <algorithm>
#include <functional>
#include <memory>
#include <string>

#include "core_sim/clock.hpp"
#include "core_sim/physics_common_types.hpp"
#include "core_sim/transforms/transform_utils.hpp"
#include "simple_flight/AirSimSimpleFlightBoard.hpp"
#include "simple_flight/AirSimSimpleFlightCommLink.hpp"
#include "simple_flight/AirSimSimpleFlightEstimator.hpp"
#include "simple_flight/AirSimSimpleFlightEstimatorFW.hpp"
#include "simple_flight/firmware/Firmware.hpp"
#include "simple_flight/firmware/Params.hpp"

// A quadcopter that is really flown by the Simple Flight firmware: a rigid body
// with four rotors and drag from the air around it, in the size of the sample
// drone. North, east, down.
class FlownQuad {
 public:
  using Vector3 = microsoft::projectairsim::Vector3;
  using Quaternion = microsoft::projectairsim::Quaternion;
  using Mode = simple_flight::GoalModeType;

  static constexpr float kStep = 0.003f;              // s
  static constexpr float kMass = 1.22f;               // kg
  static constexpr float kGravity = 9.81f;            // m/s^2
  static constexpr float kMaxThrust = 4.179f;         // N, each rotor
  static constexpr float kArm = 0.253f;               // m, forward and sideways
  static constexpr float kTorquePerThrust = 0.0133f;  // m
  static constexpr float kDrag = 0.4f;  // N per m/s of air moving past

  explicit FlownQuad(
      float heading = 0.0f,
      const simple_flight::Params& settings = simple_flight::Params())
      : params(settings),
        board_(&params),
        firmware_(&params, &board_, &comm_link_, &estimator_, &estimator_fw_) {
    microsoft::projectairsim::SimClock::Get(clock_);
    state.pose.position = Vector3(0, 0, -20);
    state.pose.orientation =
        microsoft::projectairsim::TransformUtils::ToQuaternion(0, 0, heading);
    board_.SetGroundTruthKinematics(&state);
    estimator_.SetGroundTruthKinematics(&state);
    firmware_.Reset();
    std::string message;
    Api().RequestApiControl(message);
    Api().Arm(message);
  }

  ~FlownQuad() {
    microsoft::projectairsim::SimClock::Get(
        std::make_shared<microsoft::projectairsim::RealTimeClock>());
  }

  simple_flight::IOffboardApi& Api() { return firmware_.OffboardApi(); }

  // The arguments are along north, east and down
  void AskForVelocity(const Vector3& v, float yaw_rate = 0.0f) {
    Ask(v, yaw_rate, Mode::kVelocityWorld);
  }
  void AskForPosition(const Vector3& p, float yaw_rate = 0.0f) {
    Ask(p, yaw_rate, Mode::kPositionWorld);
  }

  // Fly on while the last goal is repeated, as a running move command does.
  // `after_step` is called after every step.
  void Fly(float seconds, std::function<void()> after_step = [] {}) {
    for (int i = 0, n = Steps(seconds); i < n; ++i) {
      Ask();
      Step();
      after_step();
    }
  }

  // Fly on without a word from outside, as after the end of a command
  void FlyAlone(float seconds, std::function<void()> after_step = [] {}) {
    for (int i = 0, n = Steps(seconds); i < n; ++i) {
      Step();
      after_step();
    }
  }

  Vector3 Position() const { return state.pose.position; }
  Vector3 Velocity() const { return state.twist.linear; }
  float Heading() const {
    return microsoft::projectairsim::TransformUtils::ToRPY(
        state.pose.orientation)[2];
  }
  // Mean power of the rotors, 0 to 1
  float Throttle() const { return board_.GetAvgMotorOutput(); }

  simple_flight::Params params;
  microsoft::projectairsim::Kinematics state;
  Vector3 wind = Vector3::Zero();
  bool held = false;  // true: something stops it from moving

 private:
  class ManualClock : public microsoft::projectairsim::ClockBase {
   public:
    TimeNano NowSimNanos() const override { return now; }
    TimeNano now = 0;
  };

  static int Steps(float seconds) {
    return static_cast<int>(seconds / kStep + 0.5f);
  }

  void Ask(const Vector3& along, float yaw_rate, Mode mode) {
    goal_ = simple_flight::Axis4r(along.y(), along.x(), yaw_rate, along.z());
    modes_ = simple_flight::GoalMode(mode, mode, Mode::kAngleRate, mode);
    Ask();
  }
  void Ask() {
    std::string message;
    Api().SetGoalAndMode(&goal_, &modes_, message);
  }

  void Step() {
    clock_->now += static_cast<TimeNano>(kStep * 1e9f + 0.5f);
    firmware_.Update();

    float thrust[4];
    for (int i = 0; i < 4; ++i)
      thrust[i] =
          kMaxThrust * std::clamp(board_.GetMotorControlSignal(i), 0.0f, 1.0f);
    const float front_right = thrust[0], rear_left = thrust[1],
                front_left = thrust[2], rear_right = thrust[3];
    const Vector3 torque(
        kArm * (rear_left + front_left - front_right - rear_right),
        kArm * (front_right + front_left - rear_left - rear_right),
        kTorquePerThrust * (front_right + rear_left - front_left - rear_right));
    const Vector3 inertia(0.0152f, 0.0169f, 0.0319f);

    auto& spin = state.twist.angular;  // along the drone's own axes
    const Vector3 momentum = inertia.cwiseProduct(spin);
    state.accels.angular =
        (torque - spin.cross(momentum)).cwiseQuotient(inertia);
    spin += state.accels.angular * kStep;

    auto& attitude = state.pose.orientation;
    const float angle = spin.norm() * kStep;
    if (angle > 0.0f)
      attitude = (attitude * Quaternion(Eigen::AngleAxisf(
                                 angle, Vector3(spin.normalized()))))
                     .normalized();

    const Vector3 lift(0, 0, -(thrust[0] + thrust[1] + thrust[2] + thrust[3]));
    auto& velocity = state.twist.linear;
    state.accels.linear =
        (attitude * lift - kDrag * (velocity - wind)) / kMass +
        Vector3(0, 0, kGravity);
    if (held) {
      state.accels.linear = velocity = Vector3::Zero();
      return;
    }
    velocity += state.accels.linear * kStep;
    state.pose.position += velocity * kStep;
  }

  std::shared_ptr<ManualClock> clock_ = std::make_shared<ManualClock>();
  microsoft::projectairsim::AirSimSimpleFlightBoard board_;
  microsoft::projectairsim::AirSimSimpleFlightCommLink comm_link_;
  microsoft::projectairsim::AirSimSimpleFlightEstimator estimator_;
  microsoft::projectairsim::AirSimSimpleFlightEstimatorFW estimator_fw_;
  simple_flight::Firmware firmware_;
  simple_flight::Axis4r goal_;
  simple_flight::GoalMode modes_ = simple_flight::GoalMode::GetUnknown();
};

#endif  // MULTIROTOR_API_TEST_FLOWN_QUAD_HPP_
