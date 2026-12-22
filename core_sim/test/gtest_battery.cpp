// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include <string>
#include <utility>

#include "core_sim/actor/robot.hpp"
#include "core_sim/actuators/rotor.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/error.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/sensors/battery.hpp"
#include "core_sim/service_manager.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"

using json = nlohmann::json;

namespace microsoft {
namespace projectairsim {

class Scene {
 public:
  static Robot MakeRobot(const std::string& id) {
    auto logger_callback = [](const std::string&, LogLevel,
                              const std::string&) {};
    Logger logger(logger_callback);
    Transform origin = {{0, 0, 0}, {1, 0, 0, 0}};
    return Robot(id, origin, logger, TopicManager(logger), "",
                 ServiceManager(logger), StateManager(logger), "");
  }

  static void LoadRobot(Robot& robot, ConfigJson config_json) {
    robot.Load(config_json);
  }

  static json GetSimpleDischargeBatteryConfig() {
    return R"({
      "links": [{"name": "Frame"}],
      "sensors": [{
        "id": "BAT1",
        "type": "battery",
        "enabled": true,
        "parent-link": "Frame",
        "battery-mode": "simple-discharge-mode",
        "total-battery-capacity": 100.0,
        "battery-capacity-on-start": 100.0,
        "battery-drain-rate-on-start": 10.0
      }]
    })"_json;
  }

  static json GetEnergyConsumptionBatteryConfig() {
    return R"({
      "links": [{"name": "Frame"}],
      "sensors": [{
        "id": "BAT2",
        "type": "battery",
        "enabled": true,
        "parent-link": "Frame",
        "battery-mode": "rotor-power-discharge-mode",
        "total-battery-capacity": 100.0,
        "battery-capacity-on-start": 100.0,
        "rotor-power-coefficient": 1.0
      }]
    })"_json;
  }

  // 10 Wh, from 20 V when empty to 26 V when full
  static json GetVoltageBatteryConfig() {
    return R"({
      "links": [{"name": "Frame"}, {"name": "Prop"}],
      "actuators": [{
        "name": "Rotor", "type": "rotor", "enabled": true,
        "parent-link": "Frame", "child-link": "Prop",
        "rotor-settings": {"turning-direction": "clock-wise",
                           "normal-vector": "0.0 0.0 -1.0",
                           "coeff-of-thrust": 0.109919,
                           "coeff-of-torque": 0.040164,
                           "max-rpm": 6396.667,
                           "propeller-diameter": 0.2286,
                           "smoothing-tc": 0.005}
      }],
      "sensors": [{
        "id": "BAT3",
        "type": "battery",
        "enabled": true,
        "parent-link": "Frame",
        "battery-mode": "rotor-power-discharge-mode",
        "total-battery-capacity": 36000.0,
        "battery-capacity-on-start": 36000.0,
        "rotor-power-coefficient": 1.0,
        "open-circuit-voltages": [20.0, 22.0, 26.0],
        "internal-resistance": 0.1,
        "motor-rated-voltage": 25.0
      }]
    })"_json;
  }

  static Battery* GetBatteryFromRobot(Robot& robot) {
    auto& sensors = robot.GetSensors();
    if (sensors.empty()) {
      return nullptr;
    }

    for (auto& sensor_ref : sensors) {
      if (sensor_ref.get().GetType() == SensorType::kBattery) {
        return dynamic_cast<Battery*>(&sensor_ref.get());
      }
    }

    return nullptr;
  }
};

}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;

TEST(BatterySensor, LoadsBatterySensor) {
  // General description:
  // Verifies that a robot correctly loads a battery sensor from JSON.
  // Arrange: prepare context for `auto robot = projectairsim::Scene::MakeRobot("TestRobot");`.
  auto robot = projectairsim::Scene::MakeRobot("TestRobot");
  auto config_json = projectairsim::Scene::GetSimpleDischargeBatteryConfig();

  // Act: run `projectairsim::Scene::LoadRobot(robot, config_json);`.
  projectairsim::Scene::LoadRobot(robot, config_json);

  // Assert: check result from `auto* battery = projectairsim::Scene::GetBatteryFromRobot(robot);`.
  auto* battery = projectairsim::Scene::GetBatteryFromRobot(robot);
  ASSERT_NE(battery, nullptr);
  EXPECT_EQ(battery->GetType(), projectairsim::SensorType::kBattery);
  EXPECT_TRUE(battery->IsLoaded());
}

TEST(BatterySensor, SetBatteryRemainingValidatesInputRange) {
  // General description:
  // Verifies input-range validation when updating battery remaining percent.
  // Arrange: prepare context for `auto robot = projectairsim::Scene::MakeRobot("TestRobot");`.
  auto robot = projectairsim::Scene::MakeRobot("TestRobot");
  auto config_json = projectairsim::Scene::GetSimpleDischargeBatteryConfig();
  projectairsim::Scene::LoadRobot(robot, config_json);

  auto* battery = projectairsim::Scene::GetBatteryFromRobot(robot);
  // Assert: check result from `ASSERT_NE(battery, nullptr);`.
  ASSERT_NE(battery, nullptr);

  // Act: run `EXPECT_TRUE(battery->SetBatteryRemaining(42.0f));`.
  EXPECT_TRUE(battery->SetBatteryRemaining(42.0f));
  EXPECT_FALSE(battery->SetBatteryRemaining(-1.0f));
  EXPECT_FALSE(battery->SetBatteryRemaining(101.0f));
}

TEST(BatterySensor, DrainRateCanBeSetInSimpleDischargeMode) {
  // General description:
  // Verifies that drain rate can be modified in simple-discharge mode.
  // Arrange: prepare context for `auto robot = projectairsim::Scene::MakeRobot("TestRobot");`.
  auto robot = projectairsim::Scene::MakeRobot("TestRobot");
  auto config_json = projectairsim::Scene::GetSimpleDischargeBatteryConfig();
  projectairsim::Scene::LoadRobot(robot, config_json);

  auto* battery = projectairsim::Scene::GetBatteryFromRobot(robot);
  // Assert: check result from `ASSERT_NE(battery, nullptr);`.
  ASSERT_NE(battery, nullptr);

  // Act: run `EXPECT_TRUE(battery->SetBatteryDrainRate(5.0f));`.
  EXPECT_TRUE(battery->SetBatteryDrainRate(5.0f));
  EXPECT_FLOAT_EQ(battery->GetBatteryDrainRate(), 5.0f);
}

TEST(BatterySensor, DrainRateCannotBeSetInEnergyConsumptionMode) {
  // General description:
  // Verifies that drain rate cannot be set in energy-consumption mode.
  // Arrange: prepare context for `auto robot = projectairsim::Scene::MakeRobot("TestRobot");`.
  auto robot = projectairsim::Scene::MakeRobot("TestRobot");
  auto config_json = projectairsim::Scene::GetEnergyConsumptionBatteryConfig();
  projectairsim::Scene::LoadRobot(robot, config_json);

  auto* battery = projectairsim::Scene::GetBatteryFromRobot(robot);
  // Assert: check result from `ASSERT_NE(battery, nullptr);`.
  ASSERT_NE(battery, nullptr);

  // Act: run `EXPECT_FALSE(battery->SetBatteryDrainRate(5.0f));`.
  EXPECT_FALSE(battery->SetBatteryDrainRate(5.0f));
}

TEST(BatterySensor, UpdateInSimpleModeReducesRemainingCharge) {
  // General description:
  // Verifies that one update cycle reduces charge and updates derived state.
  // Arrange: prepare context for `auto robot = projectairsim::Scene::MakeRobot("TestRobot");`.
  auto robot = projectairsim::Scene::MakeRobot("TestRobot");
  auto config_json = projectairsim::Scene::GetSimpleDischargeBatteryConfig();
  projectairsim::Scene::LoadRobot(robot, config_json);

  auto* battery = projectairsim::Scene::GetBatteryFromRobot(robot);
  ASSERT_NE(battery, nullptr);

  // Act: run `battery->BeginUpdate();`.
  battery->BeginUpdate();
  battery->Update(1000000000LL, 1000000000LL);
  battery->EndUpdate();

  // Assert: check result from `const auto data = battery->GetState().getData();`.
  const auto data = battery->GetState().getData();
  EXPECT_FLOAT_EQ(data.at("battery_pct_remaining").get<float>(), 90.0f);
  EXPECT_EQ(data.at("estimated_time_remaining").get<uint32_t>(), 9U);
  EXPECT_EQ(data.at("battery_charge_state").get<std::string>(),
            "BATTERY_CHARGE_STATE_OK");
}

TEST(BatterySensor, ReportsLowAndThenCriticalCharge) {
  // General description:
  // Verifies the charge state at every level.
  auto robot = projectairsim::Scene::MakeRobot("TestRobot");
  auto config = projectairsim::Scene::GetEnergyConsumptionBatteryConfig();
  projectairsim::Scene::LoadRobot(robot, config);
  auto* battery = projectairsim::Scene::GetBatteryFromRobot(robot);
  ASSERT_NE(battery, nullptr);
  battery->BeginUpdate();
  for (const auto& [percent, expected] :
       {std::pair<float, std::string>{50.0f, "BATTERY_CHARGE_STATE_OK"},
        {19.0f, "BATTERY_CHARGE_STATE_LOW"},
        {4.0f, "BATTERY_CHARGE_STATE_CRITICAL"}}) {
    battery->SetBatteryRemaining(percent);
    battery->Update(3000000, 3000000, 0.001f);
    EXPECT_EQ(battery->GetState()
                  .getData()
                  .at("battery_charge_state")
                  .get<std::string>(),
              expected);
  }
  battery->EndUpdate();
}

// -----------------------------------------------------------------------------
// Voltage

class BatteryVoltage : public ::testing::Test {
 protected:
  void Load(const json& changes = json::object()) {
    json config = projectairsim::Scene::GetVoltageBatteryConfig();
    config["sensors"][0].update(changes);
    projectairsim::Scene::LoadRobot(robot_, config);
    battery_ = projectairsim::Scene::GetBatteryFromRobot(robot_);
    robot_.BeginUpdate();
  }
  void TearDown() override { robot_.EndUpdate(); }

  // Uses this much power for this long and returns the battery's state.
  json Use(float watts, float seconds = 0.003f) {
    battery_->Update(0, static_cast<int64_t>(seconds * 1e9),
                     watts);
    return battery_->GetState().getData();
  }

  // Uses this much power until the battery is empty. Returns how long it took
  // and the energy that went out, including the battery's own heat.
  std::pair<float, float> Drain(float watts, float resistance) {
    const float step = 0.1f;
    float seconds = 0.0f, energy = 0.0f;
    for (; seconds < 200.0f; seconds += step) {
      const json state = Use(watts, step);
      if (state["battery_pct_remaining"].get<float>() <= 0.0f) break;
      const float amps = state["battery_current"];
      energy += (watts + resistance * amps * amps) * step;
    }
    return {seconds, energy};
  }

  projectairsim::Robot robot_ = projectairsim::Scene::MakeRobot("TestRobot");
  projectairsim::Battery* battery_ = nullptr;
};

TEST_F(BatteryVoltage, FallsWithTheCurrent) {
  Load();
  json state = Use(0.0f);
  EXPECT_NEAR(state["battery_voltage"].get<float>(), 26.0f, 1e-3f);
  EXPECT_NEAR(state["battery_current"].get<float>(), 0.0f, 1e-3f);

  state = Use(500.0f);
  const float volts = state["battery_voltage"], amps = state["battery_current"];
  EXPECT_NEAR(volts * amps, 500.0f, 0.1f);
  EXPECT_NEAR(volts, 26.0f - 0.1f * amps, 1e-2f);
}

TEST_F(BatteryVoltage, FallsWithTheCharge) {
  Load();
  battery_->SetBatteryRemaining(75.0f);
  EXPECT_NEAR(Use(0.0f)["battery_voltage"].get<float>(), 24.0f, 1e-3f);
  battery_->SetBatteryRemaining(25.0f);
  EXPECT_NEAR(Use(0.0f)["battery_voltage"].get<float>(), 21.0f, 1e-3f);
}

TEST_F(BatteryVoltage, LastsAsLongAsItsCapacity) {
  Load({{"internal-resistance", 0.0f}});
  const auto [seconds, energy] = Drain(360.0f, 0.0f);
  EXPECT_NEAR(seconds, 100.0f, 0.5f);
  EXPECT_NEAR(energy, 36000.0f, 200.0f);
}

TEST_F(BatteryVoltage, LosesHeatInItsResistance) {
  Load();
  const auto [seconds, energy] = Drain(360.0f, 0.1f);
  EXPECT_LT(seconds, 97.0f);
  EXPECT_NEAR(energy, 36000.0f, 200.0f);
}

TEST_F(BatteryVoltage, MotorsTurnAsFastAsTheVoltageLets) {
  Load();
  Use(500.0f);
  const json state = battery_->GetState().getData();
  EXPECT_NEAR(battery_->GetMotorSpeedRatio(),
              state["battery_voltage"].get<float>() / 25.0f, 1e-4f);
}

TEST_F(BatteryVoltage, MotorsDoNotCareWithoutARatedVoltage) {
  Load({{"motor-rated-voltage", 0.0f}});
  Use(500.0f);
  EXPECT_EQ(battery_->GetMotorSpeedRatio(), 1.0f);
}

TEST_F(BatteryVoltage, EmptyBatteryStopsTheMotors) {
  Load();
  battery_->SetBatteryRemaining(0.0f);
  const json state = Use(500.0f);
  EXPECT_EQ(state["battery_voltage"].get<float>(), 0.0f);
  EXPECT_EQ(state["battery_current"].get<float>(), 0.0f);
  EXPECT_EQ(battery_->GetMotorSpeedRatio(), 0.0f);
}

TEST_F(BatteryVoltage, GivesAtMostThePowerItCan) {
  // The most is at half the voltage: 26^2 / (4 x 0.1) = 1690 W.
  Load();
  const json state = Use(5000.0f);
  EXPECT_NEAR(state["battery_voltage"].get<float>(), 13.0f, 1e-3f);
  EXPECT_NEAR(state["battery_current"].get<float>(), 130.0f, 1e-2f);
}

TEST_F(BatteryVoltage, ElectronicsUsePowerWithTheMotorsOff) {
  Load({{"electronics-power", 20.0f}});
  const json state = Use(0.0f);
  EXPECT_NEAR(state["battery_voltage"].get<float>() *
                  state["battery_current"].get<float>(),
              20.0f, 1e-2f);
}

TEST_F(BatteryVoltage, SlowsTheRobotsRotors) {
  // General description:
  // Verifies the robot passes its battery's voltage on to its rotors.
  Load();
  auto& rotor =
      dynamic_cast<projectairsim::Rotor&>(robot_.GetActuators().at(0).get());
  rotor.UpdateActuatorOutput({0.5f}, 1000000000);
  const float rated = rotor.GetRotatingSpeed();
  ASSERT_GT(rated, 0.0f);

  battery_->SetBatteryRemaining(0.1f);  // about 20 V
  robot_.UpdateSensors(3000000, 3000000);
  rotor.UpdateActuatorOutput({0.5f}, 1000000000);
  EXPECT_NEAR(rotor.GetRotatingSpeed() / rated, 20.0f / 25.0f, 2e-3f);
}

TEST_F(BatteryVoltage, WithoutVoltageSettingsNothingChanges) {
  auto robot = projectairsim::Scene::MakeRobot("TestRobot");
  auto config = projectairsim::Scene::GetEnergyConsumptionBatteryConfig();
  projectairsim::Scene::LoadRobot(robot, config);
  auto* battery = projectairsim::Scene::GetBatteryFromRobot(robot);
  battery->BeginUpdate();
  battery->Update(0, 1000000000, 10.0f);
  battery->EndUpdate();
  const json state = battery->GetState().getData();
  EXPECT_FLOAT_EQ(state["battery_pct_remaining"].get<float>(), 90.0f);
  EXPECT_EQ(state["battery_voltage"].get<float>(), 0.0f);
  EXPECT_FLOAT_EQ(battery->GetBatteryDrainRate(), 10.0f);
  EXPECT_EQ(battery->GetMotorSpeedRatio(), 1.0f);
  Load();
}

TEST(BatterySensor, RejectsImpossibleVoltageSettings) {
  for (const json& changes :
       {json{{"open-circuit-voltages", {24.0f}}},
        json{{"open-circuit-voltages", {24.0f, 22.0f}}},
        json{{"open-circuit-voltages", {0.0f, 22.0f}}},
        json{{"internal-resistance", -0.1f}},
        json{{"electronics-power", -1.0f}},
        json{{"motor-rated-voltage", -1.0f}}}) {
    json config = projectairsim::Scene::GetVoltageBatteryConfig();
    config["sensors"][0].update(changes);
    auto robot = projectairsim::Scene::MakeRobot("TestRobot");
    EXPECT_THROW(projectairsim::Scene::LoadRobot(robot, config),
                 projectairsim::Error)
        << changes;
  }
}
