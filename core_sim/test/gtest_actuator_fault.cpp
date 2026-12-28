// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include <cmath>
#include <memory>
#include <string>

#include "FGFDMExec.h"
#include "actuators/actuator_impl.hpp"
#include "core_sim/actuators/gimbal.hpp"
#include "core_sim/actuators/lift_drag_control_surface.hpp"
#include "core_sim/actuators/rotor.hpp"
#include "core_sim/actuators/tilt.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/service_manager.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"

namespace projectairsim = microsoft::projectairsim;

namespace {

using json = nlohmann::json;
using Signals = projectairsim::Actuator::ControlSignals;

constexpr TimeNano kStep = 3'000'000;

template <typename TActuator>
std::unique_ptr<TActuator> Load(const std::string& type,
                                const std::string& settings_name = "",
                                const json& settings = {}) {
  json config = {{"name", "Actuator"},
                 {"type", type},
                 {"enabled", true},
                 {"parent-link", "Frame"},
                 {"child-link", "Part"}};
  if (!settings_name.empty()) config[settings_name] = settings;
  projectairsim::Logger logger(
      [](const std::string&, projectairsim::LogLevel, const std::string&) {});
  auto actuator = projectairsim::ActuatorImpl::LoadActuator(
      config, logger, "Robot", "Robot", projectairsim::TopicManager(logger),
      "/tests", projectairsim::ServiceManager(logger),
      projectairsim::StateManager(logger));
  return std::unique_ptr<TActuator>(
      static_cast<TActuator*>(actuator.release()));
}

std::unique_ptr<projectairsim::LiftDragControlSurface> LoadFlap(
    const json& settings) {
  return Load<projectairsim::LiftDragControlSurface>(
      "lift-drag-control-surface", "lift-drag-control-surface-settings",
      settings);
}

std::unique_ptr<projectairsim::Tilt> LoadTilt(const json& settings) {
  return Load<projectairsim::Tilt>("tilt", "tilt-settings", settings);
}

double GetAngle(const projectairsim::Tilt& tilt) {
  const auto& turn = tilt.GetControlRotation();
  return 2 * std::atan2(turn.y(), turn.w());
}

std::shared_ptr<JSBSim::FGFDMExec> MakeJSBSim() {
  auto model = std::make_shared<JSBSim::FGFDMExec>();
  model->SetPropertyValue("test/cmd", 0);
  model->SetPropertyValue("test/state", 0);
  return model;
}

}  // namespace

TEST(ActuatorFault, LetsAFlapGetStuck) {
  auto flap = LoadFlap({{"rotation-rate", 0.5}, {"smoothing-tc", 0.0}});
  flap->UpdateActuatorOutput(Signals{0.4f}, kStep);
  EXPECT_FLOAT_EQ(flap->GetControlAngle(), 0.2f);

  EXPECT_TRUE(flap->UpdateFaultInjectionEnabledState(true));
  for (int i = 0; i < 10; ++i)
    flap->UpdateActuatorOutput(Signals{-1.0f}, kStep);
  EXPECT_FLOAT_EQ(flap->GetControlAngle(), 0.2f);

  EXPECT_TRUE(flap->UpdateFaultInjectionEnabledState(false));
  flap->UpdateActuatorOutput(Signals{-1.0f}, kStep);
  EXPECT_FLOAT_EQ(flap->GetControlAngle(), -0.5f);
}

TEST(ActuatorFault, LetsATiltingRotorGetStuck) {
  auto tilt = LoadTilt({{"angle-min", 0.0},
                        {"angle-max", 1.0},
                        {"smoothing-tc", 0.0},
                        {"axis", "0 1 0"},
                        {"target", "Rotor"}});
  tilt->UpdateActuatorOutput(Signals{0.4f}, kStep);
  EXPECT_NEAR(GetAngle(*tilt), 0.4, 1e-6);

  EXPECT_TRUE(tilt->UpdateFaultInjectionEnabledState(true));
  for (int i = 0; i < 10; ++i) tilt->UpdateActuatorOutput(Signals{1.0f}, kStep);
  EXPECT_NEAR(GetAngle(*tilt), 0.4, 1e-6);

  EXPECT_TRUE(tilt->UpdateFaultInjectionEnabledState(false));
  tilt->UpdateActuatorOutput(Signals{1.0f}, kStep);
  EXPECT_NEAR(GetAngle(*tilt), 1.0, 1e-6);
}

TEST(ActuatorFault, LetsAGimbalGetStuck) {
  auto gimbal = Load<projectairsim::Gimbal>("gimbal");
  projectairsim::IController::GimbalState command = gimbal->GetGimbalState();
  command.roll = 0.1f;
  command.pitch = 0.2f;
  command.yaw = 0.3f;
  command.roll_vel = command.pitch_vel = command.yaw_vel = 100;
  gimbal->UpdateGimbal(command, kStep);
  EXPECT_FLOAT_EQ(gimbal->GetGimbalState().yaw, 0.3f);
  EXPECT_FLOAT_EQ(gimbal->GetGimbalState().yaw_vel, 100);

  EXPECT_TRUE(gimbal->UpdateFaultInjectionEnabledState(true));
  command.roll = command.pitch = command.yaw = 1;
  for (int i = 0; i < 10; ++i) gimbal->UpdateGimbal(command, kStep);
  const auto& state = gimbal->GetGimbalState();
  EXPECT_FLOAT_EQ(state.roll, 0.1f);
  EXPECT_FLOAT_EQ(state.pitch, 0.2f);
  EXPECT_FLOAT_EQ(state.yaw, 0.3f);
  EXPECT_EQ(state.roll_vel, 0);
  EXPECT_EQ(state.pitch_vel, 0);
  EXPECT_EQ(state.yaw_vel, 0);

  EXPECT_TRUE(gimbal->UpdateFaultInjectionEnabledState(false));
  gimbal->UpdateGimbal(command, 1'000'000'000);
  EXPECT_FLOAT_EQ(gimbal->GetGimbalState().yaw, 1);
}

// JSBSim moves the flaps and tilts of its aircraft by itself.
TEST(ActuatorFault, LeavesJSBSimItsLastCommand) {
  auto model = MakeJSBSim();
  auto flap = LoadFlap({{"rotation-rate", 0.5},
                        {"jsbsim-cmd", "test/cmd"},
                        {"jsbsim-state", "test/state"}});
  flap->SetJSBSimModel(model);
  flap->UpdateActuatorOutput(Signals{0.4f}, kStep);
  EXPECT_NEAR(model->GetPropertyValue("test/cmd"), 0.4, 1e-6);
  EXPECT_TRUE(flap->UpdateFaultInjectionEnabledState(true));
  model->SetPropertyValue("test/state", 0.3);  // It is still on its way
  flap->UpdateActuatorOutput(Signals{-1.0f}, kStep);
  EXPECT_NEAR(model->GetPropertyValue("test/cmd"), 0.4, 1e-6);
  EXPECT_FLOAT_EQ(flap->GetControlAngle(), 0.15f);

  auto tilt = LoadTilt({{"angle-min", 0.0},
                        {"angle-max", 1.0},
                        {"axis", "0 1 0"},
                        {"target", "Rotor"},
                        {"jsbsim-cmd", "test/cmd"},
                        {"jsbsim-state", "test/state"}});
  tilt->SetJSBSimModel(model);
  tilt->UpdateActuatorOutput(Signals{0.7f}, kStep);
  EXPECT_NEAR(model->GetPropertyValue("test/cmd"), 0.7, 1e-6);
  EXPECT_TRUE(tilt->UpdateFaultInjectionEnabledState(true));
  model->SetPropertyValue("test/state", 0.6);
  tilt->UpdateActuatorOutput(Signals{0.1f}, kStep);
  EXPECT_NEAR(model->GetPropertyValue("test/cmd"), 0.7, 1e-6);
  EXPECT_NEAR(GetAngle(*tilt), 0.6, 1e-6);

  // If JSBSim does not tell where it is
  model->SetPropertyValue("test/state", -1);
  EXPECT_TRUE(tilt->UpdateFaultInjectionEnabledState(false));
  tilt->UpdateActuatorOutput(Signals{0.7f}, kStep);
  EXPECT_NEAR(GetAngle(*tilt), 0.7, 1e-6);
  EXPECT_TRUE(tilt->UpdateFaultInjectionEnabledState(true));
  tilt->UpdateActuatorOutput(Signals{0.1f}, kStep);
  EXPECT_NEAR(GetAngle(*tilt), 0.7, 1e-6);
}

TEST(ActuatorFault, StopsTheMotorsOfJSBSimToo) {
  auto model = MakeJSBSim();
  auto rotor = Load<projectairsim::Rotor>("rotor", "rotor-settings",
                                          {{"turning-direction", "clockwise"},
                                           {"normal-vector", "0 0 -1"},
                                           {"coeff-of-thrust", 0.11},
                                           {"coeff-of-torque", 0.04},
                                           {"max-rpm", 6000},
                                           {"propeller-diameter", 0.23},
                                           {"smoothing-tc", 0.005},
                                           {"jsbsim-cmd", "test/cmd"},
                                           {"jsbsim-state", "test/state"}});
  rotor->SetJSBSimModel(model);
  model->SetPropertyValue("test/state", 0.7);
  rotor->UpdateActuatorOutput(Signals{0.7f}, kStep);
  EXPECT_NEAR(model->GetPropertyValue("test/cmd"), 0.7, 1e-6);
  EXPECT_GT(rotor->GetRotatingSpeed(), 100);

  EXPECT_TRUE(rotor->UpdateFaultInjectionEnabledState(true));
  rotor->UpdateActuatorOutput(Signals{0.7f}, kStep);
  EXPECT_EQ(model->GetPropertyValue("test/cmd"), 0);
  EXPECT_EQ(rotor->GetRotatingSpeed(), 0);
}

TEST(ActuatorFault, TellsIfSomethingCannotFail) {
  auto wheel = Load<projectairsim::Actuator>("wheel", "wheel-settings",
                                             {{"normal-vector", "0 -1 0"}});
  EXPECT_FALSE(wheel->UpdateFaultInjectionEnabledState(true));
}
