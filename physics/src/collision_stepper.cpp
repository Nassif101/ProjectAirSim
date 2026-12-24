// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "collision_stepper.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "contact_finder.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox3d;
using Eigen::Matrix3d;
using Eigen::Vector3d;

constexpr int kMaxSolutions = 64;  // in one step
constexpr int kMaxAttempts = 5;    // before a step is halved
constexpr int kMaxHalvings = 6;
constexpr double kMaxPush = 1.0;       // m/s, out of an obstacle
constexpr double kAhead = 1.0;         // m, how far it looks beyond its reach
constexpr double kNeededSkin = 1e-4;   // m, what must be left of the skin
constexpr double kImpulseless = 1e-9;  // N s

Matrix3d GetRotation(const Pose& pose) {
  return pose.orientation.cast<double>().normalized().toRotationMatrix();
}

double GetReach(const ConvexShape& shape) {
  double reach = 0.0;
  for (const Vector3d& point : shape.points)
    reach = std::max(reach, point.norm() + shape.radius);
  return reach;
}

AlignedBox3d GetBox(const ConvexShape& shape) {
  AlignedBox3d box;
  for (const Vector3d& point : shape.points) box.extend(point);
  const Vector3d radius = Vector3d::Constant(shape.radius);
  return AlignedBox3d(box.min() - radius, box.max() + radius);
}

// The part of its angular acceleration that is there because a body that spins
// turns its own axis
Vector3 GetTurnFromSpin(const BasePhysicsBody& body, const Kinematics& kin) {
  const Vector3& spin = kin.twist.angular;
  return -(body.GetInertiaInv() * spin.cross(body.GetInertia() * spin));
}

// The rest of it, that comes from a torque
Vector3 GetTurnFromTorque(const BasePhysicsBody& body, const Kinematics& kin) {
  return kin.accels.angular - GetTurnFromSpin(body, kin);
}

// How the spin changes during this time without a torque. The mean of the spins
// before and after that keeps the energy.
Vector3 GetOwnTurn(const BasePhysicsBody& body, const Vector3& spin,
                   TimeSec dt_sec) {
  const Matrix3d inertia = body.GetInertia().cast<double>();
  const Matrix3d inertia_inv = body.GetInertiaInv().cast<double>();
  const Vector3d start = spin.cast<double>();
  // In parts in which it turns only a little
  const int parts = 1 + static_cast<int>(4.0 * start.norm() * dt_sec);
  Vector3d now = start;
  for (int part = 0; part < parts; ++part) {
    Vector3d next = now;
    for (int i = 0; i < 6; ++i) {
      const Vector3d mean = 0.5 * (now + next);
      next = now - dt_sec / parts * inertia_inv * mean.cross(inertia * mean);
    }
    now = next;
  }
  return (now - start).cast<float>();
}

bool IsSamePose(const Pose& a, const Pose& b) {
  return a.position == b.position &&
         a.orientation.coeffs() == b.orientation.coeffs();
}

}  // namespace

void CollisionStepper::SetShape(const ConvexShape& shape) {
  shape_ = shape;
  reach_ = GetReach(shape);
  neighbors_.clear();
  region_.setEmpty();
}

bool CollisionStepper::Step(const Obstacles& obstacles,
                            const BasePhysicsBody& body, const Kinematics& cur,
                            TimeSec dt_sec, Kinematics* next) {
  was_touching_ = !touches_.empty();
  touches_.clear();
  if (!HasShape()) return false;
  const Kinematics free = *next;
  solutions_left_ = kMaxSolutions;
  if (!Advance(obstacles, body, cur, dt_sec, 0, next)) {
    const Pose pose = next->pose;  // it may have got there in several parts
    *next = free;
    next->pose = pose;
    return false;
  }

  const bool stands_still = next->twist.linear.isZero(0.0f) &&
                            next->twist.angular.isZero(0.0f) &&
                            IsSamePose(cur.pose, next->pose);
  SetAccelsAfterContact(cur, free, body.GetInertiaInv(), stands_still, dt_sec,
                        next);
  return true;
}

bool CollisionStepper::Advance(const Obstacles& obstacles,
                               const BasePhysicsBody& body,
                               const Kinematics& cur, TimeSec dt_sec,
                               int halvings, Kinematics* next) {
  const Kinematics free = *next;
  const bool is_last = halvings == kMaxHalvings || solutions_left_ <= 0;
  auto contacts = FindAllContacts(obstacles, body, cur, free, dt_sec);
  if (close_.empty()) return false;
  if (is_last) contacts = FindSimpleContacts(cur, reach_);
  if (!was_touching_) {
    // Whoever was put into something stops there before it is moved out
    for (Contact& contact : contacts) contact.gap = std::max(contact.gap, 0.0);
  }

  const ContactSurface surface{body.GetRestitution(), body.GetFriction()};
  for (int attempt = 0; attempt < (is_last ? 1 : kMaxAttempts); ++attempt) {
    *next = free;
    bool is_hit = false;
    if (!contacts.empty()) {
      --solutions_left_;
      is_hit = SolveContacts(cur, body.GetMassInv(), body.GetInertiaInv(),
                             surface, dt_sec, &contacts, next);
    }
    const size_t count_before = contacts.size();
    if ((is_hit && IsSamePose(cur.pose, next->pose)) ||
        IsWayFree(cur, *next, dt_sec, &contacts)) {
      contacts.resize(count_before);
      AddTouches(cur, contacts);
      return is_hit;
    }
    if (contacts.size() == count_before) break;
  }

  if (is_last) {
    AddTouches(cur, contacts);
    // It moves on without turning. Then no corner gets closer than the contacts
    // tell, and it is pushed out, so it cannot hang there for ever.
    Kinematics start = cur, moved = *next;
    start.twist.angular = moved.twist.angular = Vector3::Zero();
    if (SolveContacts(start, body.GetMassInv(), 1e-9f * body.GetInertiaInv(),
                      ContactSurface(), dt_sec, &contacts, &moved)) {
      next->twist.linear = moved.twist.linear;
    } else {
      moved.pose.position =
          cur.pose.position + moved.twist.linear * static_cast<float>(dt_sec);
    }
    moved.pose.orientation = cur.pose.orientation;
    next->pose =
        IsWayFree(cur, moved, dt_sec, &contacts) ? moved.pose : cur.pose;
    return true;
  }

  // Too much happens in this step, for example a fast turn after it has hit an
  // edge. So this takes it in two halves.
  const TimeSec half_sec = 0.5f * dt_sec;
  const Vector3 more_speed = 0.5f * (free.twist.linear - cur.twist.linear);
  const Vector3 turn_at_end = GetTurnFromTorque(body, free);
  const Vector3 more_spin =
      0.5f * half_sec * (GetTurnFromTorque(body, cur) + turn_at_end);
  Kinematics start = cur;
  bool is_any_hit = false;
  for (int i = 0; i < 2; ++i) {
    *next = start;
    next->accels = free.accels;
    next->twist.linear += more_speed;
    next->twist.angular +=
        more_spin + GetOwnTurn(body, start.twist.angular, half_sec);
    // A hit in the first half changes the spin, and this belongs to the new one
    next->accels.angular = turn_at_end + GetTurnFromSpin(body, *next);
    next->pose.position += next->twist.linear * half_sec;
    const float angle = next->twist.angular.norm() * half_sec;
    if (angle > 0.0f) {
      next->pose.orientation =
          (start.pose.orientation *
           Quaternion(AngleAxis(angle, next->twist.angular.normalized())))
              .normalized();
    }
    if (Advance(obstacles, body, start, half_sec, halvings + 1, next))
      is_any_hit = true;
    start = *next;
  }
  return is_any_hit;
}

void CollisionStepper::UpdateNeighbors(const Obstacles& obstacles,
                                       const Vector3d& position, double range) {
  const Vector3d needed = Vector3d::Constant(reach_ + range + kSkin);
  const int version = obstacles.GetVersion();
  if (version == version_ &&
      region_.contains(AlignedBox3d(position - needed, position + needed))) {
    return;
  }
  const Vector3d size = needed + Vector3d::Constant(kAhead);
  region_ = AlignedBox3d(position - size, position + size);
  version_ = version;
  neighbors_.clear();
  for (ObstaclePiece& piece : obstacles.Find(region_)) {
    const AlignedBox3d box = GetBox(piece.shape);
    neighbors_.push_back({std::move(piece), box, Vector3d::Zero()});
  }
}

std::vector<Contact> CollisionStepper::FindAllContacts(
    const Obstacles& obstacles, const BasePhysicsBody& body,
    const Kinematics& cur, const Kinematics& next, TimeSec dt_sec) {
  const Vector3d position = cur.pose.position.cast<double>();
  const Vector3 &speed = next.twist.linear, &spin = next.twist.angular;

  // Obstacles never add energy. So no point of the vehicle can move farther
  // than if all of it went into the speed and all of it into the spin too.
  const double energy = 0.5 * body.GetMass() * speed.squaredNorm() +
                        0.5 * spin.dot(body.GetInertia() * spin);
  const double max_speed = std::sqrt(2.0 * energy * body.GetMassInv());
  const double max_spin = std::sqrt(2.0 * energy * body.GetInertiaInv().norm());
  const double range = dt_sec * (max_speed + max_spin * reach_ + kMaxPush);

  std::vector<Contact> contacts;
  close_.clear();
  owners_.clear();
  UpdateNeighbors(obstacles, position, range);
  if (neighbors_.empty()) return contacts;

  const Matrix3d rotation = GetRotation(cur.pose);
  const double radius = reach_ + range + kSkin;
  StepMotion motion;
  motion.center = position;
  motion.velocity = speed.cast<double>();
  motion.spin = rotation * spin.cast<double>();
  bool is_placed = false;
  for (Neighbor& neighbor : neighbors_) {
    if (neighbor.box.squaredExteriorDistance(position) > radius * radius)
      continue;
    if (!is_placed) MoveShape(shape_, rotation, position, &shape_at_start_);
    is_placed = true;
    if (FindContacts(shape_at_start_, motion, neighbor.piece.shape,
                     StepMotion(), neighbor.piece.is_ground, dt_sec, range,
                     &neighbor.direction, &contacts)) {
      close_.push_back(&neighbor);
      owners_.resize(contacts.size(), neighbor.piece.obstacle);
    }
  }
  return contacts;
}

std::vector<Contact> CollisionStepper::FindSimpleContacts(const Kinematics& cur,
                                                          double range) {
  const Vector3d position = cur.pose.position.cast<double>();
  std::vector<Contact> contacts;
  owners_.clear();
  for (const Neighbor* neighbor : close_) {
    const ConvexShape& obstacle = neighbor->piece.shape;
    const Vector3d& normal = neighbor->direction;
    const double level = obstacle.FindHighest(normal);
    if (shape_at_start_.FindLowest(normal) <= level) continue;
    for (const Vector3d& corner : shape_at_start_.points) {
      Contact contact;
      contact.arm = corner - normal * shape_at_start_.radius - position;
      contact.normal = normal;
      contact.gap = normal.dot(corner) - level - shape_at_start_.radius -
                    obstacle.radius - kSkin;
      if (contact.gap > range) continue;
      contacts.push_back(contact);
      owners_.push_back(neighbor->piece.obstacle);
    }
  }
  return contacts;
}

// There is a plane between the vehicle and a neighbor at the start and another
// one at the end. When one turns into the other during the step, the corners
// move on straight lines and leave at least
//   (1 - t) room_at_start + t room_at_end - t (1 - t) max |turn . way|
// for t from 0 to 1.
bool CollisionStepper::IsWayFree(const Kinematics& cur, const Kinematics& next,
                                 TimeSec dt_sec,
                                 std::vector<Contact>* missing) {
  const Vector3d start = cur.pose.position.cast<double>();
  const Vector3d end = next.pose.position.cast<double>();
  const Matrix3d rotation = GetRotation(next.pose);
  const Matrix3d turn = rotation * GetRotation(cur.pose).transpose();
  MoveShape(shape_, rotation, end, &shape_at_end_);

  bool is_free = true;
  for (const Neighbor* neighbor : close_) {
    const ConvexShape& obstacle = neighbor->piece.shape;
    const Vector3d& direction = neighbor->direction;
    const double room_at_start =
        shape_at_start_.FindLowest(direction) - obstacle.FindHighest(direction);
    if (room_at_start <= 0.0) continue;  // is inside and gets pushed out
    const double needed = std::min(
        shape_.radius + obstacle.radius + kNeededSkin, room_at_start - 1e-9);

    const auto stays_between = [&](const Vector3d& direction_at_end) {
      const double room_at_end = shape_at_end_.FindLowest(direction_at_end) -
                                 obstacle.FindHighest(direction_at_end);
      if (room_at_end < needed) return false;
      const Vector3d change = direction_at_end - direction;
      double most = 0.0;
      for (size_t i = 0; i < shape_at_start_.points.size(); ++i) {
        const Vector3d way =
            shape_at_end_.points[i] - shape_at_start_.points[i];
        most = std::max(most, std::abs(change.dot(way)));
      }
      return std::min(room_at_start, room_at_end) - 0.25 * most >=
             needed - 0.25 * kSkin;
    };
    if (stays_between(direction) || stays_between(turn * direction)) continue;
    Separation separation;
    if (FindSeparation(shape_at_end_, obstacle, direction, &separation) &&
        stays_between(separation.normal)) {
      continue;
    }
    is_free = false;

    // What is in the way at the end, as it is seen from the start
    std::vector<Contact> contacts;
    StepMotion rest;
    rest.center = end;
    Vector3d guess = direction;
    FindContacts(shape_at_end_, rest, obstacle, StepMotion(),
                 neighbor->piece.is_ground, dt_sec, 2.0 * kSkin, &guess,
                 &contacts);
    for (Contact& contact : contacts) {
      const Vector3d arm = turn.transpose() * contact.arm;
      contact.gap += contact.normal.dot(start + arm - end - contact.arm);
      contact.arm = arm;
      missing->push_back(contact);
      owners_.push_back(neighbor->piece.obstacle);
    }
  }
  return is_free;
}

void CollisionStepper::AddTouches(const Kinematics& cur,
                                  const std::vector<Contact>& contacts) {
  for (size_t i = 0; i < contacts.size(); ++i) {
    const double impulse = contacts[i].impulse.norm();
    if (impulse <= kImpulseless) continue;
    const Touch touch{owners_[i],
                      cur.pose.position.cast<double>() + contacts[i].arm,
                      contacts[i].normal, impulse};
    const auto known = std::find_if(
        touches_.begin(), touches_.end(),
        [&](const Touch& other) { return other.obstacle == touch.obstacle; });
    if (known == touches_.end()) {
      touches_.push_back(touch);
    } else if (known->impulse < impulse) {
      *known = touch;
    }
  }
}

}  // namespace projectairsim
}  // namespace microsoft
