// Copyright (C) 2026 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "robot_contacts.hpp"

#include <iterator>

#include "convex_shape.hpp"

namespace microsoft {
namespace projectairsim {

void RobotContacts::SetObstacles(const Obstacles* obstacles,
                                 const std::vector<Eigen::Vector3d>& corners) {
  obstacles_ = obstacles;
  stepper_.SetShape(MakeConvexShape(corners));
}

bool RobotContacts::Step(const BasePhysicsBody& body, const Kinematics& cur,
                         TimeSec dt_sec, Kinematics* next) {
  return stepper_.Step(*obstacles_, body, cur, dt_sec, next);
}

void RobotContacts::Report(const Vector3& position, Robot* robot) {
  // It may leave an obstacle for a moment when it bounces or lands
  constexpr TimeNano kSameTouch = 200000000;  // ns

  const TimeNano now = SimClock::Get()->NowSimNanos();
  for (const auto& touch : stepper_.GetTouches()) {
    const bool is_known = touched_.count(touch.obstacle) > 0;
    touched_[touch.obstacle] = now;
    if (is_known) continue;
    robot->UpdateCollisionInfo(CollisionInfo(
        true, touch.normal.cast<float>(), touch.place.cast<float>(), position,
        0.0f, now, obstacles_->GetName(touch.obstacle), -1));
  }

  if (touched_.empty()) return;
  for (auto touched = touched_.begin(); touched != touched_.end();) {
    touched = now - touched->second > kSameTouch ? touched_.erase(touched)
                                                 : std::next(touched);
  }
  if (touched_.empty()) robot->SetHasCollided(false);
}

}  // namespace projectairsim
}  // namespace microsoft
