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
#include "core_sim/actor/env_actor.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/rays/moving_place.hpp"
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

  // The same for somebody who goes on whatever is there, such as a person on
  // the way through the world. The shapes are seen from its place. Returns
  // false if they are no solids. Sensors do not see it if something else shows
  // it to them.
  bool AddActor(const EnvActor& actor, std::vector<ConvexShape> shapes,
                bool can_be_seen = true);

  void Clear();

  // To be called after somebody has cleared the obstacles
  void ForgetObstacles();

  // To be called when all robots know where they get to alone in this step.
  // Those who would hit each other on the way push each other. All actors have
  // to be where they are at the end of the step.
  void Meet(TimeSec dt_sec);

  // To be called after the step of each one, so the others know where it is
  void FinishStepOf(const BasePhysicsBody& body);

  // What sensors have to know about somebody
  struct View {
    std::string name;
    std::vector<ConvexShape> shapes;  // seen from its place
    MovingPlace place;                // during the last step
    float reflectivity;
  };
  // All who get into this region during the last step
  std::vector<View> GetViews(const Eigen::AlignedBox3d& region) const;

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
  struct MovingActor {
    EnvActor actor;
    std::vector<ConvexShape> shapes;
    bool can_be_seen;
    int number = -1;  // among the obstacles
  };

  void Replace(MovingRobot robot);
  void MoveActors();

  // Tells the obstacles when a robot has another shape, such as an airplane
  // with its wheels out. Returns false for one that has no shape yet.
  bool UpdateShape(MovingRobot* robot);

  // Tells where an obstacle gets to in this step. It reaches so far from its
  // place.
  void SetMotion(int number, double reach, const Eigen::Affine3d& start,
                 const Eigen::Affine3d& end);
  MomentumExchange::Body GetBody(const MovingRobot& robot,
                                 const Kinematics& now,
                                 const Kinematics& plan) const;

  Obstacles* obstacles_;
  std::vector<MovingRobot> robots_;
  std::vector<MovingActor> actors_;
  std::vector<MomentumExchange::Rest> rests_;
  TimeSec dt_sec_ = 0.0f;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_MOVERS_HPP_
