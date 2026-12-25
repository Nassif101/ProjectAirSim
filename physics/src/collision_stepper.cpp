// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "collision_stepper.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox3d;
using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;

constexpr int kMaxSolutions = 64;  // in one step
constexpr int kMaxAttempts = 12;   // before a step is halved
constexpr int kMaxHalvings = 6;
constexpr double kMaxPush = 1.0;       // m/s, out of an obstacle
constexpr double kLeastAhead = 0.25;   // m, how far it looks beyond its reach
constexpr double kMaxTurn = 1.0;       // rad, in one step near an obstacle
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

// Has it moved by less than anybody could notice? Something that is squeezed
// between two walls turns by a tiny bit in every step.
bool IsSamePose(const Pose& a, const Pose& b) {
  constexpr float kNothing = 1e-9f;  // m or rad
  return (a.position - b.position).isZero(kNothing) &&
         (a.orientation.coeffs() - b.orientation.coeffs()).isZero(kNothing);
}

bool IsStanding(const Kinematics& kin, const Pose& pose) {
  return kin.twist.linear.isZero(0.0f) && kin.twist.angular.isZero(0.0f) &&
         kin.pose.position == pose.position &&
         kin.pose.orientation.coeffs() == pose.orientation.coeffs();
}

}  // namespace

void CollisionStepper::SetShape(const ConvexShape& shape) {
  shape_ = shape;
  reach_ = GetReach(shape);
  neighbors_.clear();
  region_.setEmpty();
  stand_.reset();
}

bool CollisionStepper::Step(const Obstacles& obstacles,
                            const BasePhysicsBody& body, const Kinematics& cur,
                            TimeSec dt_sec, Kinematics* next) {
  was_touching_ = !touches_.empty();
  touches_.clear();
  if (!HasShape()) return false;
  if (KeepsStanding(obstacles, body, cur, dt_sec, next)) return true;
  stand_.reset();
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

bool CollisionStepper::KeepsStanding(const Obstacles& obstacles,
                                     const BasePhysicsBody& body,
                                     const Kinematics& cur, TimeSec dt_sec,
                                     Kinematics* next) {
  if (!stand_ || !IsStanding(cur, stand_->pose) ||
      UpdateNeighbors(obstacles, cur.pose.position.cast<double>(), 0.0)) {
    return false;
  }
  Kinematics held = *next;
  if (!SolveContacts(cur, body.GetMassInv(), body.GetInertiaInv(),
                     {body.GetRestitution(), body.GetFriction()}, dt_sec,
                     &stand_->contacts, &held) ||
      !IsStanding(held, cur.pose)) {
    return false;
  }
  *next = held;
  owners_ = stand_->owners;
  AddTouches(cur, *next, stand_->contacts);
  return true;
}

void CollisionStepper::RememberStand(const Kinematics& cur,
                                     const Kinematics& next,
                                     const std::vector<Contact>& contacts) {
  // Whoever has just stopped here may be held by something that was only in the
  // way of the motion that it had. And whoever was put into something stops
  // there for one step before it is moved out.
  if (!was_touching_ || !IsStanding(cur, cur.pose) ||
      !IsStanding(next, cur.pose)) {
    return;
  }
  stand_ = Stand{cur.pose, {}, {}};

  // On a floor of small triangles there are hundreds. Those that carry it are
  // enough, and those that would if something pushed it more to that side.
  constexpr size_t kFew = 16;
  std::vector<bool> is_needed(contacts.size(), contacts.size() <= kFew);
  for (size_t i = 0; i < contacts.size(); ++i)
    if (!contacts[i].impulse.isZero(0.0)) is_needed[i] = true;
  for (int side = 0; side < 8 && contacts.size() > kFew; ++side) {
    const double angle = side * M_PI / 4.0;
    const Vector3d aside(std::cos(angle), std::sin(angle), 0.0);
    const auto outermost =
        std::max_element(contacts.begin(), contacts.end(),
                         [&](const Contact& a, const Contact& b) {
                           return a.arm.dot(aside) < b.arm.dot(aside);
                         });
    is_needed[outermost - contacts.begin()] = true;
  }
  for (size_t i = 0; i < contacts.size(); ++i) {
    if (!is_needed[i]) continue;
    stand_->contacts.push_back(contacts[i]);
    stand_->owners.push_back(owners_[i]);
  }
}

bool CollisionStepper::Advance(const Obstacles& obstacles,
                               const BasePhysicsBody& body,
                               const Kinematics& cur, TimeSec dt_sec,
                               int halvings, Kinematics* next) {
  const Kinematics free = *next;
  FindClose(obstacles, body, cur, free, dt_sec);
  if (close_.empty()) return false;
  if (halvings == kMaxHalvings || solutions_left_ <= 0)
    return AdvanceCarefully(body, cur, dt_sec, next);

  const ContactSurface surface{body.GetRestitution(), body.GetFriction()};
  std::vector<Contact> contacts;
  bool is_hit = false;
  for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
    if (next->twist.angular.norm() * dt_sec > kMaxTurn) break;
    const size_t count_before = contacts.size();
    const bool stands_still = is_hit && IsSamePose(cur.pose, next->pose);
    if (stands_still || !AddContacts(cur, *next, dt_sec, &contacts)) {
      AddTouches(cur, *next, contacts);
      if (is_hit) RememberStand(cur, *next, contacts);
      return is_hit;
    }
    // The contacts are there and it still goes in, because it turns too much
    if (contacts.size() == count_before) break;
    *next = free;
    --solutions_left_;
    is_hit = SolveContacts(cur, body.GetMassInv(), body.GetInertiaInv(),
                           surface, dt_sec, &contacts, next);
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

bool CollisionStepper::AdvanceCarefully(const BasePhysicsBody& body,
                                        const Kinematics& cur, TimeSec dt_sec,
                                        Kinematics* next) {
  auto contacts = FindSimpleContacts(cur, reach_);
  const bool is_hit = SolveContacts(
      cur, body.GetMassInv(), body.GetInertiaInv(),
      {body.GetRestitution(), body.GetFriction()}, dt_sec, &contacts, next);
  AddTouches(cur, *next, contacts);
  if (IsWayFree(cur, *next, dt_sec)) return is_hit;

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
  next->pose = IsWayFree(cur, moved, dt_sec) ? moved.pose : cur.pose;
  return true;
}

bool CollisionStepper::UpdateNeighbors(const Obstacles& obstacles,
                                       const Vector3d& position, double range) {
  const Vector3d needed = Vector3d::Constant(reach_ + range + kSkin);
  const int version = obstacles.GetVersion();
  const bool is_inside =
      region_.contains(AlignedBox3d(position - needed, position + needed));
  if (is_inside && version == version_) return false;

  // Something may move at other moments in every run. Whoever does not touch it
  // still flies the same way each time, down to the last digit. So the region
  // stays, and what is known about the neighbors stays too.
  if (!is_inside) {
    // Farther ahead there is more to collect, but it lasts longer
    const double ahead = std::max(kLeastAhead, 0.5 * reach_);
    const Vector3d size = needed + Vector3d::Constant(ahead);
    region_ = AlignedBox3d(position - size, position + size);
  }
  version_ = version;
  std::vector<ObstaclePiece> pieces = obstacles.Find(region_);
  std::vector<const ObstaclePiece*> close_before, close_now;
  for (const Neighbor& neighbor : neighbors_) {
    if (around_.intersects(neighbor.piece.box))
      close_before.push_back(&neighbor.piece);
  }
  for (const ObstaclePiece& piece : pieces)
    if (around_.intersects(piece.box)) close_now.push_back(&piece);
  const bool is_anything_new = !std::equal(
      close_before.begin(), close_before.end(), close_now.begin(),
      close_now.end(),
      [](const ObstaclePiece* a, const ObstaclePiece* b) { return *a == *b; });

  std::map<std::pair<int, int>, Separation> known;
  for (const Neighbor& neighbor : neighbors_) {
    if (neighbor.separation.normal.isZero(0.0)) continue;  // it never was close
    known.emplace(std::make_pair(neighbor.piece.obstacle, neighbor.piece.part),
                  neighbor.separation);
  }
  neighbors_.clear();
  for (ObstaclePiece& piece : pieces) {
    const auto before = known.find({piece.obstacle, piece.part});
    neighbors_.push_back({std::move(piece), Separation()});
    Separation& separation = neighbors_.back().separation;
    if (before == known.end()) {
      separation.normal.setZero();
    } else {
      separation = before->second;
    }
  }
  return is_anything_new;
}

void CollisionStepper::FindClose(const Obstacles& obstacles,
                                 const BasePhysicsBody& body,
                                 const Kinematics& cur, const Kinematics& next,
                                 TimeSec dt_sec) {
  const Vector3d position = cur.pose.position.cast<double>();
  const Vector3 &speed = next.twist.linear, &spin = next.twist.angular;

  // Obstacles never add energy. So no point of the vehicle can move farther
  // than if all of it went into the speed and all of it into the spin too.
  const double energy = 0.5 * body.GetMass() * speed.squaredNorm() +
                        0.5 * spin.dot(body.GetInertia() * spin);
  const double max_speed = std::sqrt(2.0 * energy * body.GetMassInv());
  const double max_spin = std::sqrt(2.0 * energy * body.GetInertiaInv().norm());
  range_ = dt_sec * (max_speed + max_spin * reach_ + kMaxPush);

  close_.clear();
  owners_.clear();
  UpdateNeighbors(obstacles, position, range_);
  const double radius = reach_ + range_ + kSkin;
  around_.setEmpty();
  for (Neighbor& neighbor : neighbors_) {
    const ObstaclePiece& piece = neighbor.piece;
    if (piece.box.squaredExteriorDistance(position) > radius * radius) continue;
    if (around_.isEmpty()) {
      MoveShape(shape_, GetRotation(cur.pose), position, &shape_at_start_);
      const Vector3d way = Vector3d::Constant(range_ + kSkin);
      const AlignedBox3d box = shape_at_start_.GetBox();
      around_ = AlignedBox3d(box.min() - way, box.max() + way);
    }
    if (!around_.intersects(piece.box)) continue;

    // The direction of the last step often shows already that it is far away
    const ConvexShape& obstacle = piece.GetShape();
    Separation& separation = neighbor.separation;
    const double close = shape_.radius + obstacle.radius + kSkin + range_;
    if (shape_at_start_.FindLowest(separation.normal) -
            obstacle.FindHighest(separation.normal) >
        close) {
      continue;
    }
    neighbor.is_apart = FindSeparation(shape_at_start_, obstacle,
                                       separation.normal, &separation);
    if (neighbor.is_apart && separation.gap > close) continue;
    neighbor.has_contacts = false;
    close_.push_back(&neighbor);
  }
}

ContactFinder CollisionStepper::MakeFinder(const Kinematics& cur,
                                           const Kinematics& next,
                                           TimeSec dt_sec) const {
  const Vector3d center = cur.pose.position.cast<double>();
  Eigen::Affine3d motion;
  motion.linear() = GetRotation(next.pose) * GetRotation(cur.pose).transpose();
  motion.translation() =
      next.pose.position.cast<double>() - motion.linear() * center;
  const bool was_still =
      cur.twist.linear.isZero(0.0f) && cur.twist.angular.isZero(0.0f);
  return ContactFinder(shape_at_start_, motion, center, range_, dt_sec,
                       was_still);
}

bool CollisionStepper::IsWayFree(const Kinematics& cur, const Kinematics& next,
                                 TimeSec dt_sec) const {
  const ContactFinder finder = MakeFinder(cur, next, dt_sec);
  return std::none_of(close_.begin(), close_.end(),
                      [&](const Neighbor* neighbor) {
                        ContactFinder::Hit hit;
                        return neighbor->is_apart &&
                               finder.FindHit(neighbor->piece.GetShape(),
                                              neighbor->separation, true, &hit);
                      });
}

bool CollisionStepper::AddContacts(const Kinematics& cur,
                                   const Kinematics& next, TimeSec dt_sec,
                                   std::vector<Contact>* contacts) {
  struct NeighborHit {
    Neighbor* neighbor;
    ContactFinder::Hit hit;
  };
  const ContactFinder finder = MakeFinder(cur, next, dt_sec);
  std::vector<NeighborHit> hits;
  bool is_any_resting = false;
  double earliest = 2.0;
  Vector3d normal = Vector3d::Zero();
  std::vector<Contact> found;
  const auto take = [&](Neighbor* neighbor) {
    for (Contact& contact : found) {
      // Whoever was put into something stops there before it is moved out
      if (!was_touching_) contact.gap = std::max(contact.gap, 0.0);
      contacts->push_back(contact);
      owners_.push_back(neighbor->piece.obstacle);
    }
    neighbor->has_contacts = true;
    found.clear();
  };

  for (Neighbor* neighbor : close_) {
    const ConvexShape& obstacle = neighbor->piece.GetShape();
    if (!neighbor->is_apart) {
      if (neighbor->has_contacts) continue;
      finder.AddContactsInside(obstacle, neighbor->piece.is_ground, &found);
      is_any_resting = is_any_resting || !found.empty();
      take(neighbor);
      continue;
    }
    ContactFinder::Hit hit;
    if (!finder.FindHit(obstacle, neighbor->separation, neighbor->has_contacts,
                        &hit)) {
      continue;
    }
    is_any_resting = is_any_resting || hit.is_resting;
    if (hit.time < earliest) {
      earliest = hit.time;
      normal = hit.normal;
    }
    hits.push_back({neighbor, hit});
  }
  if (hits.empty()) return is_any_resting;

  // First comes what it rests on, because only gravity takes it in there. Then
  // what it touches first, and everything that lies in the same direction.
  constexpr double kSameDirection = 1.0 - 1e-6;
  for (const NeighborHit& candidate : hits) {
    const ContactFinder::Hit& hit = candidate.hit;
    if (is_any_resting
            ? !hit.is_resting
            : hit.time > earliest && hit.normal.dot(normal) < kSameDirection) {
      continue;
    }
    finder.AddContacts(candidate.neighbor->piece.GetShape(), hit, &found);
    if (candidate.neighbor->has_contacts) {
      // Those that are there already do not help
      found.erase(
          std::remove_if(found.begin(), found.end(),
                         [&](const Contact& contact) {
                           return std::any_of(
                               contacts->begin(), contacts->end(),
                               [&](const Contact& known) {
                                 return known.normal.dot(contact.normal) >
                                            kSameDirection &&
                                        (known.arm - contact.arm).norm() < 1e-5;
                               });
                         }),
          found.end());
    }
    take(candidate.neighbor);
  }
  return true;
}

std::vector<Contact> CollisionStepper::FindSimpleContacts(const Kinematics& cur,
                                                          double range) {
  const Vector3d position = cur.pose.position.cast<double>();
  std::vector<Contact> contacts;
  owners_.clear();
  for (const Neighbor* neighbor : close_) {
    if (!neighbor->is_apart) continue;
    const ConvexShape& obstacle = neighbor->piece.GetShape();
    const Vector3d& normal = neighbor->separation.normal;
    const double level = obstacle.FindHighest(normal) + obstacle.radius;
    for (const Vector3d& corner : shape_at_start_.points) {
      const Vector3d place = corner - normal * shape_at_start_.radius;
      Contact contact;
      contact.arm = place - position;
      contact.normal = normal;
      contact.level = level;
      contact.gap = normal.dot(place) - level - kSkin;
      if (contact.gap > range) continue;
      contacts.push_back(contact);
      owners_.push_back(neighbor->piece.obstacle);
    }
  }
  return contacts;
}

void CollisionStepper::AddTouches(const Kinematics& cur, const Kinematics& next,
                                  const std::vector<Contact>& contacts) {
  const Vector3d position = next.pose.position.cast<double>();
  const Quaterniond turn = next.pose.orientation.cast<double>() *
                           cur.pose.orientation.cast<double>().conjugate();
  for (size_t i = 0; i < contacts.size(); ++i) {
    const Contact& contact = contacts[i];
    const double impulse = contact.impulse.norm();
    if (impulse <= kImpulseless) continue;
    // There is always some air between both, so this is on the obstacle
    Vector3d place = position + turn * contact.arm;
    place += (contact.level - contact.normal.dot(place)) * contact.normal;
    const Touch touch{owners_[i], place, contact.normal, impulse};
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
