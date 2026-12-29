// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_TEST_FLOWN_DRONE_HPP_
#define MULTIROTOR_API_TEST_FLOWN_DRONE_HPP_

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/service_manager.hpp"
#include "core_sim/transforms/transform_tree.hpp"
#include "core_sim/transforms/transform_utils.hpp"
#include "flown_quad.hpp"
#include "json.hpp"
#include "simple_flight_api.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"

namespace microsoft {
namespace projectairsim {
class Scene {
 public:
  // `settings` are the simple-flight-api-settings, `propeller_mass` in kg. It
  // has the size and the rotors of the sample drone. With a `strength` of 2 the
  // rotors push and turn it twice as strongly. Its home is `height` meters up.
  // `sensors` are those of the robot's settings and `pilot_settings` those of
  // its connection to PX4 or ArduPilot.
  static Robot MakePathTestRobot(const char* settings = "{}",
                                 const char* airframe = "quadrotor-x",
                                 float propeller_mass = 0.055f,
                                 float strength = 1, float height = 0,
                                 float drag = 0, const char* sensors = "[]",
                                 const char* pilot_settings = "{}") {
    Logger logger([](const std::string&, LogLevel, const std::string&) {});
    Robot robot("path_test", {{0, 0, -height}, {1, 0, 0, 0}}, logger,
                TopicManager(logger), "", ServiceManager(logger),
                StateManager(logger), HomeGeoPoint(GeoPoint(47.64, -122.14, 0)),
                "");
    auto config = nlohmann::json::parse(R"({"physics-type":"non-physics",
      "links":[{"name":"body"}],"controller":{"type":"simple-flight-api",
      "airframe-setup":"quadrotor-x"}})");
    config["controller"]["airframe-setup"] = airframe;
    config["controller"]["simple-flight-api-settings"] =
        nlohmann::json::parse(settings);
    for (const char* pilot : {"px4-settings", "ardupilot-settings"})
      config["controller"][pilot] = nlohmann::json::parse(pilot_settings);
    config["sensors"] = nlohmann::json::parse(sensors);
    config["links"][0]["inertial"] = nlohmann::json::parse(
        R"({"mass": 1, "inertia": {"type": "geometry",
            "geometry": {"box": {"size": "0.18 0.11 0.04"}}}})");
    for (const char* place : {"0.253 0.253 0", "-0.253 -0.253 0",
                              "0.253 -0.253 0", "-0.253 0.253 0"}) {
      const std::string name =
          "Propeller_" + std::to_string(config["links"].size());
      const nlohmann::json origin = {{"xyz", place}, {"rpy-deg", "0 0 0"}};
      config["links"].push_back({{"name", name},
                                 {"inertial",
                                  {{"origin", origin},
                                   {"mass", propeller_mass},
                                   {"inertia", {{"type", "point-mass"}}}}}});
      config["joints"].push_back({{"id", name + "_joint"},
                                  {"type", "fixed"},
                                  {"parent-link", "body"},
                                  {"child-link", name},
                                  {"axis", "0 0 1"}});
      config["actuators"].push_back({{"name", name + "_motor"},
                                     {"type", "rotor"},
                                     {"parent-link", "body"},
                                     {"child-link", name},
                                     {"origin", origin},
                                     {"rotor-settings",
                                      {{"turning-direction", "clock-wise"},
                                       {"normal-vector", "0 0 -1"},
                                       {"coeff-of-thrust", 0.109919 * strength},
                                       {"coeff-of-torque", 0.040164 * strength},
                                       {"coeff-of-inplane-drag", drag},
                                       {"max-rpm", 6396.667},
                                       {"propeller-diameter", 0.2286},
                                       {"smoothing-tc", 0.005}}}});
    }
    robot.Load(config);
    return robot;
  }
};
}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;

class ManualClock : public projectairsim::ClockBase {
 public:
  TimeNano NowSimNanos() const override { return now; }
  TimeNano now = 0;
};

// The poses of a robot and of its parts, as the scene keeps them
class RobotFrames : public projectairsim::TransformTree {
 public:
  explicit RobotFrames(projectairsim::Robot robot) {
    Register(robot, kRefFrameGlobal);
    Register(robot.GetHomeRefFrame(), kRefFrameGlobal);
    robot.RegisterChildTransformNodes(*this);
  }
};

// Flies the moves of the API with the real controller in a real quadcopter
class FlownDrone : private RobotFrames, public projectairsim::SimpleFlightApi {
 public:
  // `on_step` is called from the first step on, and can be replaced later
  FlownDrone(const projectairsim::Robot& robot, ManualClock& clock,
             const projectairsim::Vector3& wind, float strength = 1,
             const std::function<void(FlownDrone&)>& on_first_steps = nullptr)
      : RobotFrames(robot),
        SimpleFlightApi(robot, this),
        robot_(robot),
        clock_(clock) {
    if (on_first_steps)
      on_step = [this, on_first_steps] { on_first_steps(*this); };
    body.wind = wind;
    body.strength = strength;
    body.state.pose.position = start;
    robot_.UpdateKinematics(body.state);
    robot_.BeginUpdate();  // or its sensors would tell nothing
    BeginUpdate();
    SetKinematics(&body.state);
    EnableApiControl();
    Arm(0);
    CommandPosition(start.x(), start.y(), start.z(), true, 0);
    Wait(15);
    furthest = lowest = furthest_turned = -1e6f;
    highest = 1e6f;
    fastest = 0;
  }
  ~FlownDrone() {
    EndUpdate();
    robot_.EndUpdate();
  }

  using SimpleFlightApi::GetTakeoffZ;
  using SimpleFlightApi::MoveByVelocityBodyFrame;

  void SetFault(int sensor, const std::string& fault) {
    robot_.GetSensors().at(sensor).get().SetFault(fault);
  }

  // Time passes without a command
  void Wait(float seconds) {
    for (int i = 0; i < seconds / QuadBody::kStep; ++i) {
      const TimeNano step = std::lround(QuadBody::kStep * 1e6) * 1000;
      clock_.now += step;
      if (!robot_.GetSensors().empty()) {
        // As the physics do it, so that its sensors know how it has moved
        robot_.GetKinematicsForStep(&version_);
        robot_.UpdateKinematicsAfterStep(body.state, 0, &version_);
        robot_.UpdateEnvironment(step);
        robot_.UpdateSensors(clock_.now, step);
      }
      Update();
      if (on_step) on_step();
      std::vector<float> power;
      for (int k = 0; k < 4; ++k) power.push_back(GetControlSignals(k).at(0));
      body.Move(power);
      // Its spinning motors can make its IMU shake
      const auto& motors = robot_.GetActuators();
      for (int k = 0; k < 4; ++k)
        motors[k].get().UpdateActuatorOutput({power[k]}, step);
      furthest = std::max(furthest, body.Position().x());
      lowest = std::max(lowest, body.Position().z());
      highest = std::min(highest, body.Position().z());
      furthest_turned = std::max(furthest_turned, body.Heading());
      fastest = std::max(fastest, body.Velocity().norm());
    }
  }

  std::function<void()> on_step;  // called after the controller in every step
  const projectairsim::Vector3 start{0, 0, -20};
  QuadBody body;
  float furthest = 0;         // to the north
  float lowest = 0;           // down
  float highest = 0;          // down
  float furthest_turned = 0;  // to the right
  float fastest = 0;

 protected:
  // Land() asks for the speed until the drone sinks, so time passes here too
  projectairsim::Vector3 GetVelocity() const override {
    const_cast<FlownDrone*>(this)->Wait(GetCommandPeriod());
    return SimpleFlightApi::GetVelocity();
  }
  // The moves send their commands and wait for the clock, so time passes here
  void CommandVelocity(float x, float y, float z, bool is_rate,
                       float yaw) override {
    SimpleFlightApi::CommandVelocity(x, y, z, is_rate, yaw);
    Wait(GetCommandPeriod());
  }
  void CommandVelocityZ(float x, float y, float z, bool is_rate,
                        float yaw) override {
    SimpleFlightApi::CommandVelocityZ(x, y, z, is_rate, yaw);
    Wait(GetCommandPeriod());
  }
  void CommandVelocityBody(float x, float y, float z, bool is_rate,
                           float yaw) override {
    SimpleFlightApi::CommandVelocityBody(x, y, z, is_rate, yaw);
    Wait(GetCommandPeriod());
  }
  void CommandPosition(float x, float y, float z, bool is_rate,
                       float yaw) override {
    SimpleFlightApi::CommandPosition(x, y, z, is_rate, yaw);
    Wait(GetCommandPeriod());
  }
  void CommandRollPitchYawZ(float roll, float pitch, float yaw,
                            float z) override {
    SimpleFlightApi::CommandRollPitchYawZ(roll, pitch, yaw, z);
    Wait(GetCommandPeriod());
  }
  void CommandRollPitchYawThrottle(float roll, float pitch, float yaw,
                                   float throttle) override {
    SimpleFlightApi::CommandRollPitchYawThrottle(roll, pitch, yaw, throttle);
    Wait(GetCommandPeriod());
  }
  void CommandRollPitchYawrateThrottle(float roll, float pitch, float yaw_rate,
                                       float throttle) override {
    SimpleFlightApi::CommandRollPitchYawrateThrottle(roll, pitch, yaw_rate,
                                                     throttle);
    Wait(GetCommandPeriod());
  }
  void CommandRollPitchYawrateZ(float roll, float pitch, float yaw_rate,
                                float z) override {
    SimpleFlightApi::CommandRollPitchYawrateZ(roll, pitch, yaw_rate, z);
    Wait(GetCommandPeriod());
  }
  void CommandAngleRatesZ(float roll_rate, float pitch_rate, float yaw_rate,
                          float z) override {
    SimpleFlightApi::CommandAngleRatesZ(roll_rate, pitch_rate, yaw_rate, z);
    Wait(GetCommandPeriod());
  }
  void CommandAngleRatesThrottle(float roll_rate, float pitch_rate,
                                 float yaw_rate, float throttle) override {
    SimpleFlightApi::CommandAngleRatesThrottle(roll_rate, pitch_rate, yaw_rate,
                                               throttle);
    Wait(GetCommandPeriod());
  }
  void CommandMotorPWMs(float front_right, float rear_left, float front_left,
                        float rear_right) override {
    SimpleFlightApi::CommandMotorPWMs(front_right, rear_left, front_left,
                                      rear_right);
    Wait(GetCommandPeriod());
  }

 private:
  projectairsim::Robot robot_;
  ManualClock& clock_;
  uint64_t version_ = 0;  // of the state of the robot
};

#endif  // MULTIROTOR_API_TEST_FLOWN_DRONE_HPP_
