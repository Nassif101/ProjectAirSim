// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_MOVERS_HPP_
#define PHYSICS_INCLUDE_MOVERS_HPP_

#include <Eigen/Geometry>
#include <memory>
#include <string>
#include <vector>

#include "base_physics.hpp"
#include "convex_shape.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/clock.hpp"
#include "momentum_exchange.hpp"
#include "obstacles.hpp"
#include "robot_contacts.hpp"

namespace microsoft {
namespace projectairsim {

// All who move in the world, so that robots can hit them and are pushed by them
class Movers {
 public:
  explicit Movers(Obstacles* obstacles) : obstacles_(obstacles) {}

  // Lets others hit a robot that looks itself for what is in its way. Replaces
  // what was known about it.
  void AddRobot(const Robot& robot, std::shared_ptr<const BasePhysicsBody> body,
                RobotContacts* contacts);

  // The same for one that does not, so it is an obstacle that nobody can push.
  // Its shape is seen from its centre of gravity.
  void AddRobot(const Robot& robot, std::shared_ptr<const BasePhysicsBody> body,
                const ConvexShape& shape);

  void Clear();

  // To be called after somebody has cleared the obstacles
  void ForgetObstacles();

  // To be called when all robots know where they get to alone in this step.
  // Those who would hit each other on the way push each other.
  void Meet(TimeSec dt_sec);

  // To be called after the step of each one, so the others know where it is
  void FinishStepOf(const BasePhysicsBody& body);

 private:
  struct MovingRobot {
    Robot robot;
    std::shared_ptr<const BasePhysicsBody> body;
    RobotContacts* contacts;  // or nullptr
    ConvexShape shape;
    int number = -1;                                      // among the obstacles
    Eigen::Affine3d start = Eigen::Affine3d::Identity();  // of the step
    bool can_be_pushed = true;  // or else it is an obstacle
  };

  void Replace(MovingRobot robot);

  // Tells the obstacles when a robot has another shape, such as an airplane
  // with its wheels out. Returns false for one that has no shape yet.
  bool UpdateShape(MovingRobot* robot);

  // Tells where an obstacle gets to in this step
  void SetEnd(const MovingRobot& robot, const Eigen::Affine3d& end);
  MomentumExchange::Body GetBody(const MovingRobot& robot,
                                 const Kinematics& now,
                                 const Kinematics& plan) const;

  Obstacles* obstacles_;
  std::vector<MovingRobot> robots_;
  std::vector<MomentumExchange::Rest> rests_;
  TimeSec dt_sec_ = 0.0f;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_MOVERS_HPP_
