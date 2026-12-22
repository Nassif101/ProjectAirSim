// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "core_sim/actuators/rotor.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

TEST(RotorSetting, TurningDirectionEnumValuesAreStable) {
  // General description:
  // Verifies stability of numeric enum values for rotor turning direction.
  // Act: run `EXPECT_EQ(static_cast<int>(`.
  // Arrange: prepare context for `EXPECT_EQ(static_cast<int>(`.
  // Assert: check result from `EXPECT_EQ(static_cast<int>(`.
  EXPECT_EQ(static_cast<int>(
                projectairsim::RotorTurningDirection::kRotorTurningDirectionCCW),
            -1);
  EXPECT_EQ(static_cast<int>(
                projectairsim::RotorTurningDirection::kRotorTurningDirectionCW),
            1);
}

TEST(RotorSetting, CalculatesPositiveThrustTorqueAndSpeedSquare) {
  // General description:
  // Verifies that valid physical parameters produce positive magnitudes.
  // Arrange: prepare context for `projectairsim::RotorSetting rotor;`.
  projectairsim::RotorSetting rotor;
  rotor.max_rpm = 8000.0f;
  rotor.propeller_diameter = 0.254f;
  rotor.coeff_of_thrust = 0.109919f;
  rotor.coeff_of_torque = 0.040164f;

  // Act: run `rotor.CalcMaxThrustAndTorque();`.
  rotor.CalcMaxThrustAndTorque();

  // Assert: check result from `EXPECT_GT(rotor.max_speed_square, 0.0f);`.
  EXPECT_GT(rotor.max_speed_square, 0.0f);
  EXPECT_GT(rotor.max_thrust, 0.0f);
  EXPECT_GT(rotor.max_torque, 0.0f);
}

TEST(RotorSetting, HigherRpmProducesHigherThrustAndTorque) {
  // General description:
  // Verifies monotonic relationship between RPM and aerodynamic outputs.
  // Arrange: prepare context for `projectairsim::RotorSetting slow;`.
  projectairsim::RotorSetting slow;
  slow.max_rpm = 4000.0f;
  slow.propeller_diameter = 0.254f;
  slow.coeff_of_thrust = 0.109919f;
  slow.coeff_of_torque = 0.040164f;
  // Act: run `slow.CalcMaxThrustAndTorque();`.
  slow.CalcMaxThrustAndTorque();

  projectairsim::RotorSetting fast = slow;
  fast.max_rpm = 8000.0f;
  fast.CalcMaxThrustAndTorque();

  // Assert: check result from `EXPECT_GT(fast.max_speed_square, slow.max_speed_square);`.
  EXPECT_GT(fast.max_speed_square, slow.max_speed_square);
  EXPECT_GT(fast.max_thrust, slow.max_thrust);
  EXPECT_GT(fast.max_torque, slow.max_torque);
}

TEST(RotorSetting, AirflowForceIsZeroByDefault) {
  // General description:
  // Verifies rotors without airflow coefficients behave as they always have.
  // Arrange: set up a fast rotor that only has a thrust coefficient.
  projectairsim::RotorSetting rotor;
  rotor.propeller_diameter = 0.25f;
  rotor.coeff_of_thrust = 0.1f;

  // Act: blow air at it from every side.
  auto force = rotor.CalcAirflowForce({5.0f, -3.0f, 2.0f}, {0.0f, 0.0f, -1.0f},
                                      600.0f, 1.225f);

  // Assert: there is no extra force.
  EXPECT_EQ(force, projectairsim::Vector3(0.0f, 0.0f, 0.0f));
}

TEST(RotorSetting, AirflowForceHasDragInflowAndTranslationalLift) {
  // General description:
  // Verifies each part of the airflow force against its formula:
  //   in-plane drag = C * rho * n * D^3 * V, along the air
  //   axial inflow = C * rho * n * D^3 * V, along the air
  //   translational lift = C * rho * D^2 * V^2, along the rotor's normal
  // Arrange: rho = 1.2 kg/m^3, n = 100 rev/s, D = 0.5 m, so rho n D^3 = 15 and
  // rho D^2 = 0.3. The rotor's normal is up (NED, so negative z).
  projectairsim::RotorSetting rotor;
  rotor.propeller_diameter = 0.5f;
  rotor.coeff_of_inplane_drag = 0.02f;
  rotor.coeff_of_axial_inflow = 0.1f;
  rotor.coeff_of_translational_lift = 0.05f;
  const projectairsim::Vector3 up(0.0f, 0.0f, -1.0f);
  const float speed = 100.0f * 2.0f * static_cast<float>(M_PI);  // rad/s

  // Act: blow air along the rotor's plane, then up and down through it.
  auto across = rotor.CalcAirflowForce({3.0f, 4.0f, 0.0f}, up, speed, 1.2f);
  auto climbing = rotor.CalcAirflowForce({0.0f, 0.0f, 2.0f}, up, speed, 1.2f);
  auto sinking = rotor.CalcAirflowForce({0.0f, 0.0f, -2.0f}, up, speed, 1.2f);

  // Assert: air across pushes the rotor along and lifts it.
  EXPECT_NEAR(across.x(), 0.02f * 15.0f * 3.0f, 1e-4f);
  EXPECT_NEAR(across.y(), 0.02f * 15.0f * 4.0f, 1e-4f);
  EXPECT_NEAR(across.z(), -0.05f * 0.3f * 25.0f, 1e-4f);
  // Assert: a climbing rotor meets air from above and loses thrust.
  EXPECT_NEAR(climbing.z(), 0.1f * 15.0f * 2.0f, 1e-4f);
  EXPECT_NEAR(sinking.z(), -0.1f * 15.0f * 2.0f, 1e-4f);
}

TEST(RotorSetting, AirflowForceNeedsASpinningRotor) {
  // General description:
  // Verifies a stopped rotor isn't dragged or lifted by the wind.
  // Arrange: set every airflow coefficient.
  projectairsim::RotorSetting rotor;
  rotor.propeller_diameter = 0.5f;
  rotor.coeff_of_inplane_drag = 0.02f;
  rotor.coeff_of_axial_inflow = 0.1f;
  rotor.coeff_of_translational_lift = 0.05f;

  // Act: blow air at the stopped rotor.
  auto force = rotor.CalcAirflowForce({3.0f, 4.0f, 2.0f}, {0.0f, 0.0f, -1.0f},
                                      0.0f, 1.2f);

  // Assert: there is no force.
  EXPECT_EQ(force, projectairsim::Vector3(0.0f, 0.0f, 0.0f));
}
