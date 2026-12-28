// Copyright (C) 2026 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "robot_contacts.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

#include "convex_shape.hpp"
#include "core_sim/actuators/rotor.hpp"
#include "core_sim/transforms/transform_tree.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector3d;

// The configuration gives a box for the drag. If not, this is the one that has
// the same inertia.
Vector3 GetBodyBox(const Inertial& inertial) {
  const Vector3& box = inertial.GetBodyBox();
  if (!box.isZero() || inertial.GetMass() <= 0.0f) return box;
  const Vector3 moments = inertial.GetInertia().diagonal();
  const Vector3 squares = 6.0f / inertial.GetMass() *
                          (Vector3::Constant(moments.sum()) - 2.0f * moments);
  return squares.cwiseMax(0.0f).cwiseSqrt();
}

// Where something gets to that moves like this
Pose MovePose(const Pose& pose, const Twist& twist, TimeSec dt_sec) {
  Pose moved = pose;
  moved.position += twist.linear * dt_sec;
  const float angle = twist.angular.norm() * dt_sec;
  if (angle > 0.0f) {
    const Quaternion turn(AngleAxis(angle, twist.angular.normalized()));
    moved.orientation = (pose.orientation * turn).normalized();
  }
  return moved;
}

}  // namespace

std::vector<Eigen::Vector3d> GetBodyCorners(const Robot& robot) {
  const Inertial& inertial = robot.GetLinks().front().GetInertial();
  const Transform& origin = inertial.GetOrigin();
  const Vector3 half_box = 0.5f * GetBodyBox(inertial);
  std::vector<Eigen::Vector3d> corners;
  for (float x : {-1.0f, 1.0f})
    for (float y : {-1.0f, 1.0f})
      for (float z : {-1.0f, 1.0f})
        corners.push_back(
            (origin.translation_ +
             origin.rotation_ * half_box.cwiseProduct(Vector3(x, y, z)))
                .cast<double>());
  return corners;
}

std::vector<Eigen::Vector3d> GetPropellerCorners(const Robot& robot) {
  constexpr int kPlacesPerPropeller = 8;
  std::vector<Eigen::Vector3d> corners;
  for (const Actuator& actuator : robot.GetActuators()) {
    if (actuator.GetType() != ActuatorType::kRotor) continue;
    const auto& rotor = static_cast<const Rotor&>(actuator);
    const auto& settings = rotor.GetRotorSettings();
    const Quaternion tilt = Quaternion::FromTwoVectors(
        Vector3::UnitZ(), settings.normal_vector.normalized());
    for (int i = 0; i < kPlacesPerPropeller; ++i) {
      const float angle = 2.0f * static_cast<float>(M_PI) * i /
                          static_cast<float>(kPlacesPerPropeller);
      const Vector3 blade(std::cos(angle), std::sin(angle), 0.0f);
      Pose pose;
      pose.position = tilt * (0.5f * settings.propeller_diameter * blade);
      const auto& refframe = static_cast<const TransformTree::RefFrame&>(rotor);
      refframe.GetTransformTree()->Convert(pose, refframe, robot, &pose);
      corners.push_back(pose.position.cast<double>());
    }
  }
  return corners;
}

std::vector<Eigen::Vector3d> GetRobotCorners(
    const Robot& robot, const std::vector<Eigen::Vector3d>& points) {
  auto corners = points.empty() ? GetBodyCorners(robot) : points;
  const auto propellers = GetPropellerCorners(robot);
  corners.insert(corners.end(), propellers.begin(), propellers.end());
  return corners;
}

float GetContactFriction(const Robot& robot) {
  constexpr float kUsualFriction = 0.5f;
  const Collision& collision = robot.GetLinks().front().GetCollision();
  return collision.HasFriction() ? collision.GetFriction() : kUsualFriction;
}

bool RobotContacts::SetObstacles(const Obstacles* obstacles,
                                 const std::vector<Eigen::Vector3d>& corners) {
  for (const auto& corner : corners)
    if (!corner.allFinite()) return false;
  obstacles_ = obstacles;
  stepper_.SetShape(MakeConvexShape(corners));
  return true;
}

void RobotContacts::AddTouch(const CollisionStepper::Touch& touch) {
  others_.push_back(touch);
}

bool RobotContacts::IsPushed() const {
  return !others_.empty() || IsPushedByMovers();
}

bool RobotContacts::IsPushedByMovers() const {
  const auto& touches = stepper_.GetTouches();
  return std::any_of(touches.begin(), touches.end(), [&](const auto& touch) {
    return !touch.push.isZero(0.0) && obstacles_->IsMoving(touch.obstacle);
  });
}

bool RobotContacts::Step(const BasePhysicsBody& body, const Kinematics& cur,
                         TimeSec dt_sec, Kinematics* next) {
  plan_.reset();
  const std::optional<Motion> end = std::exchange(end_, std::nullopt);
  const bool is_squeezed = end && end->is_squeezed;
  if (others_.empty() && !is_squeezed)
    return stepper_.Step(*obstacles_, body, cur, dt_sec, next);

  // Other robots push it. As after every contact, it goes on with the speed
  // that it has at the end.
  Vector3d push(0, 0, 0), turn(0, 0, 0);
  for (const auto& touch : others_) {
    push += touch.push;
    turn += touch.turn;
  }
  const Kinematics free = *next;
  const Vector3 spin = body.GetInertiaInv() *
                       (cur.pose.orientation.conjugate() * turn.cast<float>());
  next->twist.linear += body.GetMassInv() * push.cast<float>();
  // A spin turns its own axis, and now there is another one
  next->twist.angular += spin +
                         GetOwnTurn(body, cur.twist.angular + spin, dt_sec) -
                         GetOwnTurn(body, cur.twist.angular, dt_sec);
  constexpr double kStill = 1e-5;  // m/s
  const double reach = GetShape().GetReach();
  if (next->twist.linear.norm() + reach * next->twist.angular.norm() < kStill)
    next->twist = Twist::Zero();
  next->pose = MovePose(cur.pose, next->twist, dt_sec);

  // For the obstacles this is just one more force
  const auto set_accels = [&]() {
    const bool stands_still =
        next->twist.linear.isZero(0.0f) && next->twist.angular.isZero(0.0f);
    SetAccelsAfterContact(cur, free, body.GetInertiaInv(), stands_still, dt_sec,
                          next);
  };
  set_accels();
  const std::vector<Contact>& supports = GetSupports();
  const bool has_met_movers = std::any_of(
      supports.begin(), supports.end(),
      [](const Contact& support) { return !support.velocity.isZero(0.0); });
  if (stepper_.Step(*obstacles_, body, cur, dt_sec, next)) set_accels();
  if (!end) return true;

  // The others have already counted on what holds the robot. Obstacles may hold
  // it a bit differently here, but it must not win energy by that. Only
  // somebody who comes just now gives it some that the others do not know of
  // yet.
  if (!is_squeezed && !has_met_movers && IsPushedByMovers()) return true;
  const Vector3 spin_at_end =
      cur.pose.orientation.conjugate() * end->spin.cast<float>();
  const auto get_energy = [&](const Vector3& speed, const Vector3& spin) {
    return body.GetMass() * speed.squaredNorm() +
           spin.dot(body.GetInertia() * spin);
  };
  const float most = get_energy(end->speed.cast<float>(), spin_at_end);
  const float now = get_energy(next->twist.linear, next->twist.angular);
  if (is_squeezed) {
    next->twist.linear = end->speed.cast<float>();
    next->twist.angular = spin_at_end;
  } else if (now > 1.001f * most + body.GetMass() * kStill * kStill) {
    next->twist.linear *= std::sqrt(most / now);
    next->twist.angular *= std::sqrt(most / now);
  } else {
    return true;
  }
  next->pose = MovePose(cur.pose, next->twist, dt_sec);
  set_accels();
  return true;
}

void RobotContacts::Report(const Vector3& position, Robot* robot) {
  const TimeNano now = SimClock::Get()->NowSimNanos();
  others_.insert(others_.end(), stepper_.GetTouches().begin(),
                 stepper_.GetTouches().end());
  const std::vector<CollisionStepper::Touch> touches = std::move(others_);
  others_.clear();
  for (const auto& touch : touches) {
    const bool is_known = touched_.count(touch.obstacle) > 0;
    touched_[touch.obstacle] = now;
    if (is_known) continue;
    robot->UpdateCollisionInfo(CollisionInfo(
        true, touch.normal.cast<float>(), touch.place.cast<float>(), position,
        0.0f, now, obstacles_->GetName(touch.obstacle), -1));
  }
  // Whoever lies on several obstacles still touches those that carry nothing at
  // the moment
  for (int obstacle : stepper_.GetContactOwners()) {
    const auto known = touched_.find(obstacle);
    if (known != touched_.end()) known->second = now;
  }

  // It may leave an obstacle for a moment when it bounces or lands. But when
  // somebody has put it somewhere else, it has left everything that it does not
  // touch there.
  constexpr TimeNano kSameTouch = 200000000;  // ns
  const TimeNano longest = was_moved_ ? 0 : kSameTouch;
  was_moved_ = false;
  if (touched_.empty()) return;
  for (auto touched = touched_.begin(); touched != touched_.end();) {
    touched = now - touched->second > longest ? touched_.erase(touched)
                                              : std::next(touched);
  }
  if (touched_.empty()) robot->SetHasCollided(false);
}

}  // namespace projectairsim
}  // namespace microsoft
