// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include "simple_flight_api.hpp"

#ifdef LVMON_REPORTING
#include <LVMon/lvmon.h>
#endif  // LVMON_REPORTING

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>

#include "core_sim/actuators/rotor.hpp"
#include "core_sim/error.hpp"
#include "core_sim/message/flight_control_rc_input_message.hpp"
#include "core_sim/message/flight_control_setpoint_message.hpp"
#include "core_sim/transforms/transform_tree.hpp"
#include "core_sim/transforms/transform_utils.hpp"
#include "json.hpp"
#include "simple_flight/firmware/SimpleFlightCommonUtils.hpp"

namespace microsoft {
namespace projectairsim {

// How long the simulation waits for the running move at most
static constexpr std::chrono::seconds kMaxTurn(1);

// -----------------------------------------------------------------------------
// class SimpleFlightApi

SimpleFlightApi::SimpleFlightApi(const Robot& robot,
                                 TransformTree* ptransformtree)
    : VTOLFWApiBase(robot, ptransformtree) {
  LoadSettings(robot);
}

void SimpleFlightApi::LoadSettings(const Robot& robot) {
  const std::string controller_settings = robot.GetControllerSettings();
  const json& controller_settings_json = json::parse(controller_settings);

  const std::string airframe_setup =
      controller_settings_json.value("airframe-setup", "");

  if (airframe_setup == "quadrotor-x") {
    num_motors_ = 4;
    vehicle_kind_ = VehicleKind::Multirotor;
  } else if (airframe_setup == "hexarotor-x") {
    num_motors_ = 6;
    vehicle_kind_ = VehicleKind::Multirotor;
  } else if (airframe_setup == "vtol-quad-x-tailsitter") {
    num_motors_ = 7;
    vehicle_kind_ = VehicleKind::VTOLTailsitter;
  } else if (airframe_setup == "vtol-quad-tiltrotor") {
    num_motors_ = 12;
    vehicle_kind_ = VehicleKind::VTOLTiltrotor;
  }

  // GetJsonObject
  const json& simple_flight_api_settings_json =
      controller_settings_json.value("simple-flight-api-settings", "{ }"_json);

  precise_control_ =
      simple_flight_api_settings_json.value("precise-control", false);
  if (precise_control_ && vehicle_kind_ != VehicleKind::Multirotor) {
    robot.GetLogger().LogWarning(
        GetControllerName(),
        "'precise-control' only works for multirotors, ignoring it for '%s'.",
        airframe_setup.c_str());
    precise_control_ = false;
  }

  const auto position_source =
      simple_flight_api_settings_json.value("position-source", "gps");
  if (position_source == "external") {
    position_source_ = PositionSource::kExternal;
  } else if (position_source == "optical-flow") {
    position_source_ = PositionSource::kOpticalFlow;
  } else if (position_source != "gps") {
    throw Error("The 'position-source' of Simple Flight is '" +
                position_source +
                "', but has to be 'gps', 'external', or 'optical-flow'.");
  }
  if (simple_flight_api_settings_json.value("fly-on-sensors", false)) {
    sensor_estimator_ =
        std::make_unique<SensorEstimator>(sim_robot_, position_source_);
  } else if (position_source_ != PositionSource::kGps) {
    throw Error("Simple Flight only uses the 'position-source' '" +
                position_source +
                "' if 'fly-on-sensors' is true. Otherwise it knows the truth.");
  }

  // Get SimpleFlight parameters and store in map
  const json& params_json =
      simple_flight_api_settings_json.value("parameters", "{ }"_json);
  for (json::const_iterator it = params_json.begin(); it != params_json.end();
       ++it) {
    params_map_[it.key()] = it.value();
  }

  // GetArray
  const json& actuator_order_json =
      simple_flight_api_settings_json.value("actuator-order", "[ ]"_json);

  try {
    int output_idx = 0;
    for (auto& actuator_json : actuator_order_json) {
      std::string id = actuator_json.value("id", "");
      actuator_id_to_output_idx_map_.insert({id, output_idx});
      output_idx++;
    }
  } catch (...) {
    throw;
  }
}

//---------------------------------------------------------------------------
// IController overrides

void SimpleFlightApi::BeginUpdate() {
  MultirotorApiBase::BeginUpdate();

  params_.reset(new simple_flight::Params);
  params_->motor.motor_count = num_motors_;
  if (precise_control_) {
    // It needs to know the limits. They are loaded again below, together with
    // the gains, because gains in the settings come first.
    params_->LoadParams(params_map_);
    const float turning_power = GetTurningPower();
    const float hover_throttle = GetHoverThrottle();
    if (turning_power > 0 && hover_throttle > 0)
      params_->UsePreciseControl(turning_power, hover_throttle,
                                 GetTurningDrag(hover_throttle));
    else
      params_->UsePreciseControl();
  }

  if (!params_map_.empty()) {
    params_->LoadParams(params_map_);
    MultirotorApiBase::LoadParams(params_map_);
    safety_params_.LoadParams(params_map_);
  }

  if (vehicle_kind_ == VehicleKind::VTOLTailsitter)
    params_->controller_type =
        simple_flight::Params::ControllerType::kVFWTCascade;
  else if (vehicle_kind_ == VehicleKind::VTOLTiltrotor)
    params_->controller_type =
        simple_flight::Params::ControllerType::kVTRCascade;

  board_.reset(new AirSimSimpleFlightBoard(params_.get()));
  comm_link_.reset(new AirSimSimpleFlightCommLink());
  estimator_.reset(new AirSimSimpleFlightEstimator());
  estimator_fw_.reset(new AirSimSimpleFlightEstimatorFW());
  estimator_fw_->Initialize(estimator_.get());
  firmware_.reset(
      new simple_flight::Firmware(params_.get(), board_.get(), comm_link_.get(),
                                  estimator_.get(), estimator_fw_.get()));

  // Reset RC input timestamp--use uint64_t so wrap-around delta calculations
  // work
  {
    auto millis_cur = board_->Millis();

    millis_rc_input_last_update_ = *reinterpret_cast<uint64_t*>(&millis_cur);
  }

  Reset();
  GetCancelToken().BeginSteps();

#ifdef LVMON_REPORTING
  LVMon::Set("Params/vtol/enable_fixed_wing",
             params_->vtol.enable_fixed_wing_mode ? "true" : "false");
#endif  // LVMON_REPORTING
}

void SimpleFlightApi::EndUpdate() {
  // A move must not go on when the drone is gone
  if (!GetCancelToken().EndSteps(kMaxTurn)) {
    GetLogger().LogWarning(GetControllerName(),
                           "The last move command has not ended in time.");
  }
  MultirotorApiBase::EndUpdate();
  // TODO: Do we need any clean-up of the board, firmware?
}

void SimpleFlightApi::Reset() { firmware_->Reset(); }

void SimpleFlightApi::SetKinematics(const Kinematics* kinematics) {
  true_kinematics_ = kinematics;
  if (sensor_estimator_ != nullptr) {
    sensor_estimator_->Start(*kinematics);
    kinematics = &sensor_estimator_->GetKinematics();
  }
  board_->SetGroundTruthKinematics(kinematics);
  estimator_->SetGroundTruthKinematics(kinematics);
}

void SimpleFlightApi::Update() {
  if (sensor_estimator_ != nullptr) {
    sensor_estimator_->Update(*true_kinematics_);
    estimator_->SetKnowsSpeed(sensor_estimator_->KnowsSpeed());
  }

  // The running move gives its commands here, so they come in the same steps in
  // every flight, however busy the computer is
  if (!GetCancelToken().RunInStep(kMaxTurn)) {
    GetLogger().LogWarning(GetControllerName(),
                           "A move command takes too long, the simulation goes "
                           "on without waiting for it.");
  }

  std::lock_guard<std::mutex> lock(update_lock_);

  // If RC is connected, mark as disconnected if there's no update
  // before the timeout
  if (board_->IsRcConnected()) {
    auto millis_cur = board_->Millis();

    if ((*reinterpret_cast<uint64_t*>(&millis_cur) -
         millis_rc_input_last_update_) >= params_->rc.connection_update_timeout)
      board_->SetIsRcConnected(false);
  }

  firmware_->Update();
};

int SimpleFlightApi::GetControlSignalIndex(const std::string& actuator_id) {
  auto actuator_map_itr = actuator_id_to_output_idx_map_.find(actuator_id);
  if (actuator_map_itr == actuator_id_to_output_idx_map_.end()) {
    GetLogger().LogWarning(
        GetControllerName(),
        "SimpleFlightApi::GetControlSignal() called for invalid actuator: %s",
        actuator_id.c_str());
    return -1;
  }

  return actuator_map_itr->second;
}

void SimpleFlightApi::GetControlSignalSnapshot(
    std::vector<float>& control_signals) {
  control_signals.resize(actuator_id_to_output_idx_map_.size());
  for (size_t signal_index = 0; signal_index < control_signals.size();
       ++signal_index) {
    control_signals[signal_index] = board_->GetMotorControlSignal(signal_index);
  }
}

std::vector<float> SimpleFlightApi::GetControlSignals(int signal_index) {
  if (signal_index < 0) return std::vector<float>(1, 0.f);

  return std::vector<float>(1, board_->GetMotorControlSignal(signal_index));
}

std::vector<float> SimpleFlightApi::GetControlSignals(
    const std::string& actuator_id) {
  return GetControlSignals(GetControlSignalIndex(actuator_id));
}

//---------------------------------------------------------------------------
// IMultirotorApi overrides

bool SimpleFlightApi::EnableApiControl() {
  std::string dummy_message;
  return firmware_->OffboardApi().RequestApiControl(dummy_message);
}

bool SimpleFlightApi::DisableApiControl() {
  firmware_->OffboardApi().ReleaseApiControl();
  return true;
}

bool SimpleFlightApi::IsApiControlEnabled() {
  return firmware_->OffboardApi().HasApiControl();
}

bool SimpleFlightApi::Arm(int64_t /*command_start_time_nanos*/) {
  std::string message;
  return firmware_->OffboardApi().Arm(message);
}

bool SimpleFlightApi::Disarm() {
  std::string message;
  return firmware_->OffboardApi().Disarm(message);
}

bool SimpleFlightApi::SetVTOLMode(VTOLMode vtolmode) {
  if ((vehicle_kind_ == VehicleKind::VTOLTailsitter) ||
      (vehicle_kind_ == VehicleKind::VTOLTiltrotor)) {
    params_->vtol.enable_fixed_wing_mode = (vtolmode == VTOLMode::FixedWing);

#ifdef LVMON_REPORTING
    LVMon::Set("Params/vtol/enable_fixed_wing",
               params_->vtol.enable_fixed_wing_mode ? "true" : "false");
#endif  // LVMON_REPORTING
    return (true);
  }

  return (false);
}

bool SimpleFlightApi::CanArm() const { return true; }

ReadyState SimpleFlightApi::GetReadyState() const {
  ReadyState state;
  state.ReadyVal = sensor_estimator_ == nullptr || sensor_estimator_->IsReady();
  if (!state.ReadyVal) {
    switch (position_source_) {
      case PositionSource::kGps:
        state.ReadyMessage = "The GPS does not tell a position.";
        break;
      case PositionSource::kExternal:
        state.ReadyMessage = "No program sends positions.";
        break;
      case PositionSource::kOpticalFlow:
        state.ReadyMessage =
            "The optical flow and distance sensors do not see the ground.";
        break;
    }
  }
  return state;
}

bool SimpleFlightApi::SendExternalPosition(const std::vector<double>& position,
                                           const std::vector<double>& heading,
                                           int64_t time_stamp,
                                           double position_noise,
                                           double heading_noise) {
  if (position_source_ != PositionSource::kExternal) {
    throw Error(
        "Simple Flight only takes positions from other programs if "
        "'position-source' is 'external' in its settings.");
  }
  const auto are_finite = [](const std::vector<double>& numbers) {
    return std::all_of(numbers.begin(), numbers.end(),
                       [](double number) { return std::isfinite(number); });
  };
  if (position.size() < 2 || position.size() > 3 || !are_finite(position))
    throw Error("A position has to be 2 or 3 numbers: north, east, and down.");
  if (heading.size() > 1 || !are_finite(heading))
    throw Error("A heading has to be one number, or none if it is not known.");
  if (!(position_noise > 0) || !(heading_noise > 0) ||
      !are_finite({position_noise, heading_noise}))
    throw Error("The noise of a position and of a heading has to be above 0.");

  SensorEstimator::ExternalPosition found;
  found.time = time_stamp < 0 ? SimClock::Get()->NowSimNanos() : time_stamp;
  found.position = position;
  if (!heading.empty()) found.heading = heading[0];
  found.position_noise = position_noise;
  found.heading_noise = heading_noise;
  return sensor_estimator_->AddExternalPosition(found);
}

//---------------------------------------------------------------------------
// MultirotorApiBase overrides
void SimpleFlightApi::CreateTopics(void) {
  // Call superclass
  VTOLFWApiBase::CreateTopics();

  // Add rc_input topic for RC-vehicle-style remote control input
  rc_input_topic_ = sim_robot_.CreateTopic(
      "simple_flight/rc_input", TopicType::kSubscribed, 60,
      MessageType::kFlightControlRCInput,
      [this](const Topic& topic, const Message& message) {
        OnTopicRCInput(topic, message);
      });
  topics_.push_back(rc_input_topic_);
}

//---------------------------------------------------------------------------
// Implementation for MultirotorApiBase

void SimpleFlightApi::CommandMotorPWMs(float front_right_pwm,
                                       float rear_left_pwm,
                                       float front_left_pwm,
                                       float rear_right_pwm) {
  if (num_motors_ != 4)
    throw std::invalid_argument(
        "MoveByMotorPWMs is only for drones with four motors");

  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kPassthrough, GoalModeType::kPassthrough,
      GoalModeType::kPassthrough, GoalModeType::kPassthrough);

  simple_flight::Axis4r goal(front_right_pwm, rear_left_pwm, front_left_pwm,
                             rear_right_pwm);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandRollPitchYawZ(float roll, float pitch, float yaw,
                                           float z) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kAngleLevel, GoalModeType::kAngleLevel,
      GoalModeType::kAngleLevel, GoalModeType::kPositionWorld);

  simple_flight::Axis4r goal(roll, pitch, yaw, z);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandRollPitchYawThrottle(float roll, float pitch,
                                                  float yaw, float throttle) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kAngleLevel, GoalModeType::kAngleLevel,
      GoalModeType::kAngleLevel, GoalModeType::kPassthrough);

  simple_flight::Axis4r goal(roll, pitch, yaw, throttle);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandRollPitchYawrateThrottle(float roll, float pitch,
                                                      float yaw_rate,
                                                      float throttle) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kAngleLevel, GoalModeType::kAngleLevel,
      GoalModeType::kAngleRate, GoalModeType::kPassthrough);

  simple_flight::Axis4r goal(roll, pitch, yaw_rate, throttle);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandRollPitchYawrateZ(float roll, float pitch,
                                               float yaw_rate, float z) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kAngleLevel, GoalModeType::kAngleLevel,
      GoalModeType::kAngleRate, GoalModeType::kPositionWorld);

  simple_flight::Axis4r goal(roll, pitch, yaw_rate, z);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandAngleRatesZ(float roll_rate, float pitch_rate,
                                         float yaw_rate, float z) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kAngleRate, GoalModeType::kAngleRate,
      GoalModeType::kAngleRate, GoalModeType::kPositionWorld);

  simple_flight::Axis4r goal(roll_rate, pitch_rate, yaw_rate, z);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandAngleRatesThrottle(float roll_rate,
                                                float pitch_rate,
                                                float yaw_rate,
                                                float throttle) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kAngleRate, GoalModeType::kAngleRate,
      GoalModeType::kAngleRate, GoalModeType::kPassthrough);

  simple_flight::Axis4r goal(roll_rate, pitch_rate, yaw_rate, throttle);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandVelocity(float vx, float vy, float vz,
                                      bool yaw_is_rate, float yaw) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kVelocityWorld, GoalModeType::kVelocityWorld,
      yaw_is_rate ? GoalModeType::kAngleRate : GoalModeType::kAngleLevel,
      GoalModeType::kVelocityWorld);

  simple_flight::Axis4r goal(vy, vx, yaw, vz);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandVelocityZ(float vx, float vy, float z,
                                       bool yaw_is_rate, float yaw) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kVelocityWorld, GoalModeType::kVelocityWorld,
      yaw_is_rate ? GoalModeType::kAngleRate : GoalModeType::kAngleLevel,
      GoalModeType::kPositionWorld);

  simple_flight::Axis4r goal(vy, vx, yaw, z);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandVelocityBody(float vx, float vy, float vz,
                                          bool yaw_is_rate, float yaw) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kVelocityBody, GoalModeType::kVelocityBody,
      yaw_is_rate ? GoalModeType::kAngleRate : GoalModeType::kAngleLevel,
      GoalModeType::kVelocityBody);

  simple_flight::Axis4r goal(vy, vx, yaw, vz);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandVelocityZBody(float vx, float vy, float z,
                                           bool yaw_is_rate, float yaw) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kVelocityBody, GoalModeType::kVelocityBody,
      yaw_is_rate ? GoalModeType::kAngleRate : GoalModeType::kAngleLevel,
      GoalModeType::kPositionWorld);

  simple_flight::Axis4r goal(vy, vx, yaw, z);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

void SimpleFlightApi::CommandPosition(float x, float y, float z,
                                      bool yaw_is_rate, float yaw) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kPositionWorld, GoalModeType::kPositionWorld,
      yaw_is_rate ? GoalModeType::kAngleRate : GoalModeType::kAngleLevel,
      GoalModeType::kPositionWorld);

  // user cmd : {x,y,z,yaw} in NED frame ->
  // simple_flight goal : {roll,pitch,yaw,z} in body FRD (FrontRightDown)frame
  // x -> pitching, y -> rolling ; swap (yaw, z).
  simple_flight::Axis4r goal(y, x, yaw, z);

  std::string message;
  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

const MultirotorApiBase::MultirotorApiParams&
SimpleFlightApi::GetMultirotorApiParams() const {
  return safety_params_;
}

void SimpleFlightApi::SetControllerGains(uint8_t controller_type,
                                         const std::vector<float>& kp,
                                         const std::vector<float>& ki,
                                         const std::vector<float>& kd) {
  simple_flight::GoalModeType controller_type_enum =
      static_cast<simple_flight::GoalModeType>(controller_type);

  std::vector<float> kp_axis4(4);
  std::vector<float> ki_axis4(4);
  std::vector<float> kd_axis4(4);

  std::lock_guard<std::mutex> lock(update_lock_);
  switch (controller_type_enum) {
    // roll gain, pitch gain, yaw gain, and no gains in throttle / z axis
    case simple_flight::GoalModeType::kAngleRate:
      kp_axis4 = {kp[0], kp[1], kp[2], 1.0};
      ki_axis4 = {ki[0], ki[1], ki[2], 0.0};
      kd_axis4 = {kd[0], kd[1], kd[2], 0.0};
      params_->angle_rate_pid.p.SetValues(kp_axis4);
      params_->angle_rate_pid.i.SetValues(ki_axis4);
      params_->angle_rate_pid.d.SetValues(kd_axis4);
      break;
    case simple_flight::GoalModeType::kAngleLevel:
      kp_axis4 = {kp[0], kp[1], kp[2], 1.0};
      ki_axis4 = {ki[0], ki[1], ki[2], 0.0};
      kd_axis4 = {kd[0], kd[1], kd[2], 0.0};
      params_->angle_level_pid.p.SetValues(kp_axis4);
      params_->angle_level_pid.i.SetValues(ki_axis4);
      params_->angle_level_pid.d.SetValues(kd_axis4);
      break;
    case simple_flight::GoalModeType::kVelocityWorld:
      kp_axis4 = {kp[1], kp[0], 0.0, kp[2]};
      ki_axis4 = {ki[1], ki[0], 0.0, ki[2]};
      kd_axis4 = {kd[1], kd[0], 0.0, kd[2]};
      params_->velocity_pid.p.SetValues(kp_axis4);
      params_->velocity_pid.i.SetValues(ki_axis4);
      params_->velocity_pid.d.SetValues(kd_axis4);
      break;
    case simple_flight::GoalModeType::kPositionWorld:
      kp_axis4 = {kp[1], kp[0], 0.0, kp[2]};
      ki_axis4 = {ki[1], ki[0], 0.0, ki[2]};
      kd_axis4 = {kd[1], kd[0], 0.0, kd[2]};
      params_->position_pid.p.SetValues(kp_axis4);
      params_->position_pid.i.SetValues(ki_axis4);
      params_->position_pid.d.SetValues(kd_axis4);
      break;
    default:
      // Utils::Log("Unimplemented controller type");
      sim_robot_.GetLogger().LogError(GetControllerName(),
                                      "Unimplemented controller type");
      return;
  }
  ++params_->gains_version;
}

bool SimpleFlightApi::GetEstimatedKinematics(Kinematics* kinematics) const {
  *kinematics = GetKinematicsEstimated();
  return true;
}

Kinematics SimpleFlightApi::GetKinematicsEstimated() const {
  return AirSimSimpleFlightCommon::ToKinematicsState3r(
      firmware_->OffboardApi().GetStateEstimator().GetKinematicsEstimated());
}

Vector3 SimpleFlightApi::GetAngles() const {
  const auto& val = firmware_->OffboardApi().GetStateEstimator().GetAngles();
  return AirSimSimpleFlightCommon::ToVector3(val);
}

Vector3 SimpleFlightApi::GetPosition() const {
  const auto& val = firmware_->OffboardApi().GetStateEstimator().GetPosition();
  return AirSimSimpleFlightCommon::ToVector3(val);
}

Vector3 SimpleFlightApi::GetVelocity() const {
  const auto& val =
      firmware_->OffboardApi().GetStateEstimator().GetLinearVelocity();
  return AirSimSimpleFlightCommon::ToVector3(val);
}

Quaternion SimpleFlightApi::GetOrientation() const {
  const auto& val =
      firmware_->OffboardApi().GetStateEstimator().GetOrientation();
  return AirSimSimpleFlightCommon::ToQuaternion(val);
}

LandedState SimpleFlightApi::GetLandedState() const {
  return firmware_->OffboardApi().GetLandedState() ? LandedState::Landed
                                                   : LandedState::Flying;
}

GeoPoint SimpleFlightApi::GetGpsLocationEstimated() const {
  const Environment& environment = sim_robot_.GetEnvironment();
  if (sensor_estimator_ == nullptr) return environment.env_info.geo_point;
  return EarthUtils::NedToGeodetic(
      sensor_estimator_->GetKinematics().pose.position,
      environment.home_geo_point);
}

float SimpleFlightApi::GetCommandPeriod() const {
  return 1.0f / 50;  // 50hz
}

float SimpleFlightApi::GetTakeoffZ() const {
  return params_->takeoff.takeoff_z;
}

float SimpleFlightApi::GetDistanceAccuracy() const {
  const auto wanted = params_map_.find("MC_DIST_ACC");
  if (wanted != params_map_.end())
    return std::max(0.01f, wanted->second);  // nobody gets exactly there
  return 0.5f;  // measured in simulator by firing commands "MoveToLocation -x 0
                // -y 0" multiple times and looking at distance traveled
}

float SimpleFlightApi::GetApproachVelocity(float distance, float down) const {
  // Near the end as fast as the position controller, which takes over there
  const float gain = params_->position_pid.p.X() *
                     params_->velocity_pid.max_limit.X();  // m/s for each m
  // Before that it brakes with half of the lean it may use. The other half is
  // left for wind.
  const auto& max_lean = params_->angle_level_pid.max_limit;
  const float lean = std::min({max_lean.Roll(), max_lean.Pitch(), 1.0f});
  float braking = std::tan(lean) / 2;  // in g
  if (down > 0) {
    // On the way down it brakes with the thrust that its weight leaves over. A
    // quarter of it stays in reserve.
    const float upwards =
        0.75f * std::max(1 / params_->hover_throttle - 1, 0.02f);
    braking = std::min(braking, upwards * std::max(distance / down, 1.0f));
  }
  return simple_flight::GetApproachSpeed(distance, gain,
                                         EarthUtils::kGravity * braking);
}

float SimpleFlightApi::GetApproachYawRate(float angle) const {
  return simple_flight::AngleLevelController::GetApproachYawRate(
      angle, *params_, estimator_->GetAngles());
}

float SimpleFlightApi::GetAirDensityRatio() const {
  const float ratio = sim_robot_.GetEnvironment().env_info.air_density /
                      EarthUtils::kSeaLevelAirDensity;
  return ratio > 0 ? ratio : 1;
}

float SimpleFlightApi::GetHoverThrottle() const {
  float thrust = 0;
  for (const auto& actuator_ref : sim_robot_.GetActuators()) {
    const Actuator& actuator = actuator_ref.get();
    if (actuator.GetType() == ActuatorType::kRotor)
      thrust +=
          static_cast<const Rotor&>(actuator).GetRotorSettings().max_thrust;
  }
  thrust *= GetAirDensityRatio();

  float mass = 0;
  for (const auto& link : sim_robot_.GetLinks())
    mass += link.GetInertial().GetMass();
  return thrust > 0 ? mass * EarthUtils::kGravity / thrust : 0;
}

float SimpleFlightApi::GetTurningPower() const {
  float torque = 0;
  for (const auto& actuator_ref : sim_robot_.GetActuators()) {
    const Actuator& actuator = actuator_ref.get();
    if (actuator.GetType() == ActuatorType::kRotor)
      torque +=
          static_cast<const Rotor&>(actuator).GetRotorSettings().max_torque;
  }

  // The same as FastPhysicsBody::CalculateInertia()
  float inertia = 0;
  const auto& links = sim_robot_.GetLinks();
  for (const auto& link : links) {
    const auto& inertial = link.GetInertial();
    Pose pose;
    if (&link != &links.front() && psim_transformtree_ != nullptr)
      psim_transformtree_->Convert(pose, link, sim_robot_, &pose);
    inertia += inertial.GetInertia()(2, 2) +
               inertial.GetMass() * pose.position.head<2>().squaredNorm();
  }
  return inertia > 0 ? torque * GetAirDensityRatio() / inertia : 0;
}

float SimpleFlightApi::GetTurningDrag(float hover_throttle) const {
  // Turning at 1 rad/s moves the rotors sideways through the air. In thin air
  // that takes less, but then the rotors also turn the drone less strongly.
  const Vector3 turning(0, 0, 1);
  float drag = 0, torque = 0;
  for (const auto& actuator_ref : sim_robot_.GetActuators()) {
    const Actuator& actuator = actuator_ref.get();
    if (actuator.GetType() != ActuatorType::kRotor) continue;
    const Rotor& rotor = static_cast<const Rotor&>(actuator);
    const RotorSetting& settings = rotor.GetRotorSettings();
    Pose pose;
    if (psim_transformtree_ != nullptr)
      psim_transformtree_->Convert(pose, rotor, sim_robot_, &pose);
    // The thrust grows with the square of the speed
    const float speed = settings.max_rpm * 2 * static_cast<float>(M_PI) / 60 *
                        std::sqrt(std::min(hover_throttle, 1.0f));
    const Vector3 force = settings.CalcAirflowForce(
        -turning.cross(pose.position), settings.normal_vector, speed,
        EarthUtils::kSeaLevelAirDensity);
    drag -= pose.position.cross(force).z();
    torque += settings.max_torque;
  }
  return torque > 0 ? drag / torque : 0;
}

bool SimpleFlightApi::MoveByVelocityBodyFrame(
    float vx, float vy, float vz, float duration, DrivetrainType drivetrain,
    bool yaw_is_rate, float yaw, int64_t command_start_time_nanos) {
  // It is only correctly implemented for multirotor and simple flight, need to
  // be done for the rest of airframes and controllers
  if (vehicle_kind_ != VehicleKind::Multirotor) {
    return MultirotorApiBase::MoveByVelocityBodyFrame(
        vx, vy, vz, duration, drivetrain, yaw_is_rate, yaw,
        command_start_time_nanos);
  }
  SingleTaskCall lock(this);

  if (duration <= 0) {
    return true;
  }

  if (!yaw_is_rate) {
    // adjust yaw to be absolute
    float vehicle_yaw =
        PhysicsUtils::GetYaw<float>(GetKinematicsEstimated().pose.orientation);
    yaw += vehicle_yaw;
    if (drivetrain == DrivetrainType::ForwardOnly) {
      float vx_adjusted =
          (vx * std::cosf(vehicle_yaw)) - (vy * std::sinf(vehicle_yaw));
      float vy_adjusted =
          (vx * std::sinf(vehicle_yaw)) + (vy * std::cosf(vehicle_yaw));
      AdjustYaw(vx_adjusted, vy_adjusted, drivetrain, yaw_is_rate, yaw);
    }
  }

  return RunFlightCommand(
             [&]() {
               MoveByVelocityBodyInternal(vx, vy, vz, yaw_is_rate, yaw);
               return false;  // keep moving until timeout
             },
             duration, command_start_time_nanos)
      .IsTimeout();
}

bool SimpleFlightApi::MoveByVelocityBodyFrameZ(
    float vx, float vy, float z, float duration, DrivetrainType drivetrain,
    bool yaw_is_rate, float yaw, int64_t command_start_time_nanos) {
  SingleTaskCall lock(this);
  // It is only correctly implemented for multirotor and simple flight, need to
  // be done for the rest of airframes and controllers
  if (vehicle_kind_ != VehicleKind::Multirotor) {
    return MultirotorApiBase::MoveByVelocityBodyFrameZ(
        vx, vy, z, duration, drivetrain, yaw_is_rate, yaw,
        command_start_time_nanos);
  }

  if (duration <= 0) {
    return false;
  }
  if (!yaw_is_rate) {
    // adjust yaw to be absolute
    float vehicle_yaw =
        PhysicsUtils::GetYaw<float>(GetKinematicsEstimated().pose.orientation);
    yaw += vehicle_yaw;
    if (drivetrain == DrivetrainType::ForwardOnly) {
      float vx_adjusted =
          (vx * std::cosf(vehicle_yaw)) - (vy * std::sinf(vehicle_yaw));
      float vy_adjusted =
          (vx * std::sinf(vehicle_yaw)) + (vy * std::cosf(vehicle_yaw));
      AdjustYaw(vx_adjusted, vy_adjusted, drivetrain, yaw_is_rate, yaw);
    }
  }

  return RunFlightCommand(
             [&]() {
               MoveByVelocityZBodyInternal(vx, vy, z, yaw_is_rate, yaw);
               return false;  // keep moving until timeout
             },
             duration, command_start_time_nanos)
      .IsTimeout();
}

//---------------------------------------------------------------------------
// Implementation for VTOLFWApiBase

void SimpleFlightApi::CommandHeading(float heading, float speed, float vz) {
  typedef simple_flight::GoalModeType GoalModeType;
  simple_flight::GoalMode mode(
      GoalModeType::kVelocityWorld, GoalModeType::kVelocityWorld,
      GoalModeType::kAngleLevel, GoalModeType::kVelocityWorld);
  auto vx = cos(heading) * speed;
  auto vy = sin(heading) * speed;
  simple_flight::Axis4r goal(vy, vx, heading, vz);
  std::string message;

  firmware_->OffboardApi().SetGoalAndMode(&goal, &mode, message);
}

//---------------------------------------------------------------------------
// Implementation for MultirotorApiBase

// Switched to using service method request-response for all control commands,
// but leaving the below pub-sub version commented out for reference in case
// it's needed in the future.
// void SimpleFlightApi::OnSetpointNEDvelocityYawrate(
//     const Topic& topic, const Message& message) {
//   std::lock_guard<std::mutex> lock(update_lock_);

//   typedef simple_flight::GoalModeType GoalModeType;
//   simple_flight::GoalMode mode(
//       GoalModeType::kVelocityWorld, GoalModeType::kVelocityWorld,
//       GoalModeType::kAngleRate, GoalModeType::kVelocityWorld);

//   auto axes_vec =
//       static_cast<const FlightControlSetpointMessage&>(message)
//           .GetAxesVec();
//   // user cmd : {xdot,ydot,zdot,yawrate} in NED frame ->
//   // simple_flight goal : {roll,pitch,yaw,z} in body FRD
//   (FrontRightDown) frame
//       // xdot -> pitching, ydot -> rolling ; swap (yawrate, z).
//       simple_flight::Axis4r goal(axes_vec[1], axes_vec[0], axes_vec[3],
//                                  axes_vec[2]);

//   std::string firmware_dummy_message;
//   firmware_->OffboardApi().SetGoalAndMode(&goal, &mode,
//   firmware_dummy_message);
// }

void SimpleFlightApi::OnTopicRCInput(const Topic& topic,
                                     const Message& message) {
#ifdef LVMON_REPORTING
  static const char* c_rgsz[8] = {
      "SFRC/Ch0", "SFRC/Ch1", "SFRC/Ch2", "SFRC/Ch3",
      "SFRC/Ch4", "SFRC/Ch5", "SFRC/Ch6", "SFRC/Ch7",
  };
#endif  // LVMON_REPORTING

  auto vec_channels =
      static_cast<const FlightControlRCInputMessage&>(message).GetChannelsVec();
  size_t cchannel =
      std::min(vec_channels.size(), (size_t)params_->rc.channel_count);
  auto it = vec_channels.cbegin();
  auto millis_cur = board_->Millis();
  std::lock_guard<std::mutex> lock(update_lock_);

  for (size_t ichannel = 0; ichannel < cchannel; ++ichannel, ++it) {
    board_->SetInputChannel(ichannel, *it);
#ifdef LVMON_REPORTING
    if (ichannel < std::size(c_rgsz)) LVMon::Set(c_rgsz[ichannel], *it);
#endif  // LVMON_REPORTING
  }

  millis_rc_input_last_update_ = *reinterpret_cast<uint64_t*>(&millis_cur);
  board_->SetIsRcConnected(true);
}

}  // namespace projectairsim
}  // namespace microsoft
