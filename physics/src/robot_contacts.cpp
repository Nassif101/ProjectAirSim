// Copyright (C) 2026 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "robot_contacts.hpp"

#include <cmath>
#include <iterator>

#include "convex_shape.hpp"
#include "core_sim/actuators/rotor.hpp"
#include "core_sim/transforms/transform_tree.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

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

bool RobotContacts::Step(const BasePhysicsBody& body, const Kinematics& cur,
                         TimeSec dt_sec, Kinematics* next) {
  return stepper_.Step(*obstacles_, body, cur, dt_sec, next);
}

void RobotContacts::Report(const Vector3& position, Robot* robot) {
  const TimeNano now = SimClock::Get()->NowSimNanos();
  for (const auto& touch : stepper_.GetTouches()) {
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
