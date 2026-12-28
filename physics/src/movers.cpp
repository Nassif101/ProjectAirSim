// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "movers.hpp"

#include <algorithm>
#include <utility>

#include "momentum_exchange.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Affine3d;
using Eigen::AngleAxisd;
using Eigen::Matrix3d;
using Eigen::Translation3d;
using Eigen::Vector3d;

// Whoever gets farther than that in a step was put there
constexpr double kFastest = 200.0;  // m/s

Affine3d GetPlace(const Pose& pose) {
  return Translation3d(pose.position.cast<double>()) *
         pose.orientation.cast<double>().normalized();
}

// A copy, because a script can put the robot to another place at any time
Kinematics GetKinematics(const Robot& robot) {
  uint64_t version;
  return robot.GetKinematicsForStep(&version);
}

}  // namespace

void Movers::AddRobot(const Robot& robot,
                      std::shared_ptr<const BasePhysicsBody> body,
                      RobotContacts* contacts) {
  Replace({robot, std::move(body), contacts, {}});
}

void Movers::AddRobot(const Robot& robot,
                      std::shared_ptr<const BasePhysicsBody> body,
                      const ConvexShape& shape) {
  Replace({robot, std::move(body), nullptr, shape});
}

void Movers::Replace(MovingRobot robot) {
  const auto known = std::find_if(
      robots_.begin(), robots_.end(),
      [&](const MovingRobot& other) { return other.body == robot.body; });
  if (known != robots_.end()) {
    obstacles_->Remove(known->number);
    robots_.erase(known);
  }
  robots_.push_back(std::move(robot));
}

bool Movers::AddActor(const EnvActor& actor, std::vector<ConvexShape> shapes,
                      bool can_be_seen) {
  const int number = obstacles_->AddMoving(actor.GetID(), shapes);
  if (number < 0) return false;
  const auto known = std::find_if(actors_.begin(), actors_.end(),
                                  [&](const MovingActor& other) {
                                    return other.actor.GetID() == actor.GetID();
                                  });
  if (known != actors_.end()) {
    obstacles_->Remove(known->number);
    actors_.erase(known);
  }
  actors_.push_back({actor, std::move(shapes), can_be_seen, number});
  return true;
}

std::vector<Movers::View> Movers::GetViews(
    const Eigen::AlignedBox3d& region) const {
  constexpr float kRobot = 0.3f;  // many of them are black
  std::vector<View> views;
  const auto add = [&](const std::string& name, const MovingPlace& place,
                       const std::vector<const ConvexShape*>& shapes,
                       float reflectivity) {
    double reach = 0.0;
    for (const ConvexShape* shape : shapes)
      reach = std::max(reach, shape->GetReach());
    Eigen::AlignedBox3d box(place.start);
    box.extend(place.end);
    box.min().array() -= reach;
    box.max().array() += reach;
    if (!region.intersects(box)) return;
    views.push_back({name, {}, place, reflectivity});
    for (const ConvexShape* shape : shapes)
      views.back().shapes.push_back(*shape);
  };
  for (const MovingRobot& robot : robots_) {
    const Robot::Way way = robot.robot.GetLastWay();
    const ConvexShape& shape =
        robot.contacts != nullptr ? robot.contacts->GetShape() : robot.shape;
    if (!shape.points.empty())
      add(robot.robot.GetID(), {way.start, way.end}, {&shape}, kRobot);
  }
  for (const MovingActor& actor : actors_) {
    if (!actor.can_be_seen) continue;
    const EnvActor::Way way = actor.actor.GetLastWay();
    std::vector<const ConvexShape*> shapes;
    for (const ConvexShape& shape : actor.shapes) shapes.push_back(&shape);
    add(actor.actor.GetID(), {way.start, way.end}, shapes,
        Obstacles::kUsualReflectivity);
  }
  return views;
}

void Movers::Clear() {
  for (const MovingRobot& robot : robots_) obstacles_->Remove(robot.number);
  for (const MovingActor& actor : actors_) obstacles_->Remove(actor.number);
  robots_.clear();
  actors_.clear();
}

void Movers::ForgetObstacles() {
  for (MovingRobot& robot : robots_) robot.number = -1;
  for (MovingActor& actor : actors_) actor.number = -1;
}

bool Movers::UpdateShape(MovingRobot* robot) {
  if (robot->contacts != nullptr &&
      robot->contacts->GetShape().points != robot->shape.points) {
    obstacles_->Remove(robot->number);
    robot->number = -1;
    robot->shape = robot->contacts->GetShape();
  }
  if (robot->number < 0)
    robot->number = obstacles_->AddMoving(robot->robot.GetID(), {robot->shape});
  return robot->number >= 0;
}

void Movers::MoveActors() {
  for (MovingActor& actor : actors_) {
    if (actor.number < 0)
      actor.number = obstacles_->AddMoving(actor.actor.GetID(), actor.shapes);
    double reach = 0.0;
    for (const ConvexShape& shape : actor.shapes)
      reach = std::max(reach, shape.GetReach());
    const EnvActor::Way way = actor.actor.GetLastWay();
    SetMotion(actor.number, reach, GetPlace(way.start), GetPlace(way.end));
  }
}

void Movers::Meet(TimeSec dt_sec) {
  dt_sec_ = dt_sec;
  MoveActors();
  if (robots_.size() < 2) return;  // no two robots can meet
  MomentumExchange exchange(dt_sec, std::move(rests_));
  std::vector<const MovingRobot*> those_in_it;
  for (MovingRobot& robot : robots_) {
    if (!UpdateShape(&robot)) continue;
    const Kinematics now = GetKinematics(robot.robot);
    robot.start = GetPlace(now.pose);
    robot.can_be_pushed =
        robot.contacts != nullptr && robot.contacts->GetPlan();
    if (robot.can_be_pushed) {
      exchange.Add(GetBody(robot, now, *robot.contacts->GetPlan()));
      those_in_it.push_back(&robot);
      continue;
    }
    // It goes on like this, whoever is there
    const Vector3 way =
        dt_sec * (now.twist.linear + 0.5f * dt_sec * now.accels.linear);
    const Vector3 turn =
        dt_sec * (now.twist.angular + 0.5f * dt_sec * now.accels.angular);
    Affine3d end = robot.start;
    end.translation() += way.cast<double>();
    if (!turn.isZero(0.0f))
      end.rotate(AngleAxisd(turn.norm(), turn.normalized().cast<double>()));
    SetMotion(robot.number, robot.shape.GetReach(), robot.start, end);
  }

  for (const MomentumExchange::Hit& hit : exchange.Solve()) {
    const MovingRobot &a = *those_in_it[hit.a], &b = *those_in_it[hit.b];
    a.contacts->AddTouch({b.number, hit.place, hit.normal, hit.impulse,
                          hit.push_a.speed, hit.push_a.spin});
    b.contacts->AddTouch({a.number, hit.place, -hit.normal, hit.impulse,
                          hit.push_b.speed, hit.push_b.spin});
  }
  for (size_t i = 0; i < those_in_it.size(); ++i) {
    const MomentumExchange::Motion& end = exchange.GetBody(i).end;
    those_in_it[i]->contacts->SetEnd(
        {end.speed, end.spin, exchange.IsSqueezed(i)});
  }
  rests_ = exchange.GetRests();
}

void Movers::FinishStepOf(const BasePhysicsBody& body) {
  if (robots_.size() < 2) return;
  for (const MovingRobot& robot : robots_) {
    if (robot.body.get() == &body && !robot.can_be_pushed)
      SetMotion(robot.number, robot.shape.GetReach(), robot.start,
                GetPlace(GetKinematics(robot.robot).pose));
  }
}

void Movers::SetMotion(int number, double reach, const Affine3d& start,
                       const Affine3d& end) {
  const double angle =
      AngleAxisd(end.linear() * start.linear().transpose()).angle();
  const double way =
      (end.translation() - start.translation()).norm() + angle * reach;
  // Nobody was between both places if somebody has put it there
  const bool has_flown = way < kFastest * dt_sec_;
  obstacles_->SetMotion(number, has_flown ? start : end, end);
}

MomentumExchange::Body Movers::GetBody(const MovingRobot& robot,
                                       const Kinematics& now,
                                       const Kinematics& plan) const {
  const Matrix3d turned = robot.start.linear();
  const auto get_motion = [&](const Kinematics& kinematics) {
    return MomentumExchange::Motion{
        kinematics.twist.linear.cast<double>(),
        turned * kinematics.twist.angular.cast<double>()};
  };
  MomentumExchange::Body body;
  body.name = robot.number;
  MoveShape(robot.shape, turned, robot.start.translation(), &body.shape);
  body.reach = robot.shape.GetReach();
  body.center = robot.start.translation();
  body.mass_inv = robot.body->GetMassInv();
  body.inertia_inv =
      turned * robot.body->GetInertiaInv().cast<double>() * turned.transpose();
  body.restitution = robot.body->GetRestitution();
  body.friction = robot.body->GetFriction();
  body.supports = robot.contacts->GetSupports();
  body.start = get_motion(now);
  body.end = get_motion(plan);
  body.way = GetPlace(plan.pose) * robot.start.inverse(Eigen::Isometry);
  return body;
}

}  // namespace projectairsim
}  // namespace microsoft
