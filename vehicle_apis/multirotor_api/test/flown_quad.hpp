// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_TEST_FLOWN_QUAD_HPP_
#define MULTIROTOR_API_TEST_FLOWN_QUAD_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/physics_common_types.hpp"
#include "core_sim/transforms/transform_utils.hpp"
#include "simple_flight/AirSimSimpleFlightBoard.hpp"
#include "simple_flight/AirSimSimpleFlightCommLink.hpp"
#include "simple_flight/AirSimSimpleFlightEstimator.hpp"
#include "simple_flight/AirSimSimpleFlightEstimatorFW.hpp"
#include "simple_flight/firmware/Firmware.hpp"
#include "simple_flight/firmware/Params.hpp"

// A quadcopter in the size of the sample drone: a rigid body with four rotors
// and drag from the air around it. North, east, down.
class QuadBody {
 public:
  using Vector3 = microsoft::projectairsim::Vector3;
  using Quaternion = microsoft::projectairsim::Quaternion;

  static constexpr float kStep = 0.003f;              // s
  static constexpr float kMass = 1.22f;               // kg
  static constexpr float kGravity = 9.81f;            // m/s^2
  static constexpr float kMaxThrust = 4.179f;         // N, each rotor
  static constexpr float kArm = 0.253f;               // m, forward and sideways
  static constexpr float kTorquePerThrust = 0.0133f;  // m
  static constexpr float kDrag = 0.4f;  // N per m/s of air moving past

  Vector3 Position() const { return state.pose.position; }
  Vector3 Velocity() const { return state.twist.linear; }
  float Heading() const {
    return microsoft::projectairsim::TransformUtils::ToRPY(
        state.pose.orientation)[2];
  }
  // How far its top points away from straight up, radians
  float Lean() const {
    const Vector3 down = state.pose.orientation * Vector3(0, 0, 1);
    return std::acos(std::clamp(down.z(), -1.0f, 1.0f));
  }

  struct Rotor {
    float forward, right;  // its place, m
    float turns;           // 1 if it turns the drone to the right, else -1
  };
  // In the order of Simple Flight
  static std::vector<Rotor> FourRotors() {
    const float a = kArm;
    return {{a, a, 1}, {-a, -a, 1}, {a, -a, -1}, {-a, a, -1}};
  }
  static std::vector<Rotor> SixRotors() {
    const float a = std::sqrt(2.0f) * kArm, half = a / 2,
                b = std::sqrt(0.75f) * a;
    return {{b, -half, -1}, {b, half, 1},    {0, a, -1},
            {-b, half, 1},  {-b, -half, -1}, {0, -a, 1}};
  }

  // Moves on by kStep. `power` is that of each rotor, from 0 to 1.
  void Move(const std::vector<float>& power) {
    float thrust = 0;
    Vector3 torque = Vector3::Zero();
    for (std::size_t i = 0; i < rotors.size(); ++i) {
      const float share = std::clamp(power[i], 0.0f, 1.0f);
      const float push = strength * kMaxThrust * share;
      thrust += push;
      torque += push * Vector3(-rotors[i].right, rotors[i].forward,
                               turning * kTorquePerThrust * rotors[i].turns);
      // When the drone turns, its rotors move sideways through the air
      const float distance = std::hypot(rotors[i].forward, rotors[i].right);
      torque.z() -= rotor_drag * std::sqrt(share) * distance * distance *
                    state.twist.angular.z();
    }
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

    const Vector3 lift(0, 0, -thrust);
    auto& velocity = state.twist.linear;
    const Vector3 last_velocity = velocity;
    state.contact_accels = microsoft::projectairsim::Accelerations::Zero();
    state.contact_spin = Vector3::Zero();
    const float knocked = knock.norm();
    if (knocked > 0.0f) {
      attitude = attitude * Quaternion(Eigen::AngleAxisf(
                                knocked, Vector3(knock / knocked)));
      state.contact_spin = knock / kStep;
      knock = Vector3::Zero();
    }
    state.accels.linear =
        (attitude * lift - kDrag * (velocity - wind)) / kMass +
        Vector3(0, 0, kGravity);
    if (held) {
      state.accels.linear = velocity = Vector3::Zero();
      return;
    }
    velocity += state.accels.linear * kStep;
    state.pose.position += velocity * kStep;
    if (state.pose.position.z() >= ground) {
      // Stands level on the ground
      state.pose.position.z() = ground;
      attitude = microsoft::projectairsim::TransformUtils::ToQuaternion(
          0, 0, Heading());
      velocity = spin = state.accels.linear = Vector3::Zero();
      if (tells_hits) state.contact_accels.linear = -last_velocity / kStep;
    }
  }

  microsoft::projectairsim::Kinematics state;
  Vector3 wind = Vector3::Zero();
  bool held = false;     // true: something stops it from moving
  bool tells_hits = true;  // false: like physics that don't report them
  // How far a hit turns it in the next step, around its own axes (rad)
  Vector3 knock = Vector3::Zero();
  float turning = 1;     // how strongly it turns compared with the sample drone
  float strength = 1;    // the same for its rotors
  float rotor_drag = 0;  // N for each m/s of a rotor sideways, at full power
  float ground = 1e6f;   // where the ground is, down
  std::vector<Rotor> rotors = FourRotors();
};

// This quadcopter, really flown by the Simple Flight firmware
class FlownQuad : public QuadBody {
 public:
  using Mode = simple_flight::GoalModeType;

  explicit FlownQuad(
      float heading = 0.0f,
      const simple_flight::Params& settings = simple_flight::Params())
      : params(settings),
        board_(&params),
        firmware_(&params, &board_, &comm_link_, &estimator_, &estimator_fw_) {
    microsoft::projectairsim::SimClock::Get(clock_);
    if (params.motor.motor_count == 6) rotors = SixRotors();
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
  void AskForVelocityAndHeading(const Vector3& v, float heading) {
    Ask(v, heading, Mode::kVelocityWorld, Mode::kAngleLevel);
  }
  // Stays level
  void AskForThrottle(float throttle) {
    goal_ = simple_flight::Axis4r(0, 0, 0, throttle);
    modes_ = simple_flight::GoalMode(Mode::kAngleLevel, Mode::kAngleLevel,
                                     Mode::kAngleRate, Mode::kPassthrough);
    Ask();
  }
  // Along forward, right and down
  void AskForBodyVelocity(const Vector3& v) { Ask(v, 0, Mode::kVelocityBody); }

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

  // Mean power of the rotors, 0 to 1
  float Throttle() const { return board_.GetAvgMotorOutput(); }

  simple_flight::Params params;

 private:
  class ManualClock : public microsoft::projectairsim::ClockBase {
   public:
    TimeNano NowSimNanos() const override { return now; }
    TimeNano now = 0;
  };

  static int Steps(float seconds) {
    return static_cast<int>(seconds / kStep + 0.5f);
  }

  void Ask(const Vector3& along, float yaw, Mode mode,
           Mode yaw_mode = Mode::kAngleRate) {
    goal_ = simple_flight::Axis4r(along.y(), along.x(), yaw, along.z());
    modes_ = simple_flight::GoalMode(mode, mode, yaw_mode, mode);
    Ask();
  }
  void Ask() {
    std::string message;
    Api().SetGoalAndMode(&goal_, &modes_, message);
  }

  void Step() {
    clock_->now += static_cast<TimeNano>(kStep * 1e9f + 0.5f);
    firmware_.Update();
    std::vector<float> power;
    for (std::size_t i = 0; i < rotors.size(); ++i)
      power.push_back(board_.GetMotorControlSignal(i));
    Move(power);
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
