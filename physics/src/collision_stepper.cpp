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

constexpr int kMaxSolutions = 24;  // in one step, or it takes too long
constexpr int kMaxAttempts = 12;   // before a step is halved
constexpr int kMaxHalvings = 6;
constexpr double kLeastAhead = 0.25;   // m, how far it looks beyond its reach

// Obstacles that move count from this distance on. That is farther than any of
// them can throw a vehicle in one step.
constexpr double kNearMoving = 1.0;    // m
constexpr double kMaxTurn = 1.0;       // rad, in one step near an obstacle
constexpr double kImpulseless = 1e-9;  // N s
constexpr float kExploded = 1e5f;      // m/s or rad/s, no vehicle is so fast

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

// False for numbers that are not even numbers, too
bool IsPossible(const Kinematics& kin) {
  return kin.twist.linear.norm() < kExploded &&
         kin.twist.angular.norm() < kExploded;
}

bool IsStanding(const Kinematics& kin, const Pose& pose) {
  return kin.twist.linear.isZero(0.0f) && kin.twist.angular.isZero(0.0f) &&
         kin.pose.position == pose.position &&
         kin.pose.orientation.coeffs() == pose.orientation.coeffs();
}

// Has a vehicle left a piece when it has got to the end of this way?
bool Leaves(const ObstaclePiece& piece, const WayOut& way) {
  const ConvexShape& shape = piece.GetShape();
  return shape.FindHighest(way.direction) + shape.radius < way.level + kSkin;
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
  // When the numbers of a vehicle have exploded, it would take forever to find
  // out what it hits
  if (!IsPossible(cur) || !IsPossible(*next)) return false;

  const Vector3d position = cur.pose.position.cast<double>();
  const Vector3d around = Vector3d::Constant(
      reach_ + FindLimits(body, cur, *next, dt_sec, 0.0).range + kNearMoving);
  moving_ =
      obstacles.FindMoving(AlignedBox3d(position - around, position + around));
  moving_.erase(std::remove_if(moving_.begin(), moving_.end(),
                               [&](const MovingObstacle& obstacle) {
                                 return obstacle.number == own_number_;
                               }),
                moving_.end());
  if (moving_.empty() && KeepsStanding(obstacles, body, cur, dt_sec, next))
    return true;
  stand_.reset();
  step_sec_ = dt_sec;
  const Kinematics free = *next;
  solutions_left_ = kMaxSolutions;
  if (!Advance(obstacles, body, cur, 0.0f, dt_sec, 0, next)) {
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
  touches_ = stand_->inside;
  AddTouches(cur, *next, stand_->contacts);
  return true;
}

void CollisionStepper::RememberStand(const Kinematics& cur,
                                     const Kinematics& next,
                                     const std::vector<Contact>& contacts) {
  if (!moving_.empty()) return;
  // Whoever has just stopped here may be held by something that was only in the
  // way of the motion that it had. And whoever was put into something stops
  // there for one step before it is moved out.
  if (!was_touching_ || !IsStanding(cur, cur.pose) ||
      !IsStanding(next, cur.pose)) {
    return;
  }
  stand_ = Stand{cur.pose, {}, {}, {}};
  for (const Touch& touch : touches_)
    if (touch.impulse == 0.0) stand_->inside.push_back(touch);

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
  // It still touches the others, and everybody is told whom it touches
  for (int owner : owners_) {
    if (std::find(stand_->owners.begin(), stand_->owners.end(), owner) ==
        stand_->owners.end()) {
      stand_->owners.push_back(owner);
    }
  }
}

bool CollisionStepper::Advance(const Obstacles& obstacles,
                               const BasePhysicsBody& body,
                               const Kinematics& cur, TimeSec begin_sec,
                               TimeSec dt_sec, int halvings, Kinematics* next) {
  const Kinematics free = *next;
  FindClose(obstacles, body, cur, free, begin_sec, dt_sec);
  if (close_.empty()) return false;
  if (halvings == kMaxHalvings || solutions_left_ <= 0)
    return AdvanceCarefully(body, cur, dt_sec, next);

  const ContactSurface surface{body.GetRestitution(), body.GetFriction()};
  std::vector<Contact> contacts;
  bool is_hit = false;
  for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
    if (next->twist.angular.norm() * dt_sec > kMaxTurn) break;
    const size_t count_before = contacts.size();
    // Only what moves can get to a vehicle that stands still
    const bool stands_still =
        is_hit && moving_neighbors_.empty() && IsSamePose(cur.pose, next->pose);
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
    if (IsSqueezed(cur, *next, dt_sec)) {
      *next = free;
      return AdvanceCarefully(body, cur, dt_sec, next);
    }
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
    if (Advance(obstacles, body, start, begin_sec + i * half_sec, half_sec,
                halvings + 1, next)) {
      is_any_hit = true;
    }
    start = *next;
  }
  return is_any_hit;
}

bool CollisionStepper::AdvanceCarefully(const BasePhysicsBody& body,
                                        const Kinematics& cur, TimeSec dt_sec,
                                        Kinematics* next) {
  solutions_left_ -= 2;  // it may need two
  auto contacts = FindSimpleContacts(cur);
  const bool is_hit = SolveContacts(
      cur, body.GetMassInv(), body.GetInertiaInv(),
      {body.GetRestitution(), body.GetFriction()}, dt_sec, &contacts, next);
  AddTouches(cur, *next, contacts);
  const bool is_squeezed = IsSqueezed(cur, *next, dt_sec);
  if (!is_squeezed && IsWayFree(cur, *next, dt_sec)) {
    if (is_hit) RememberStand(cur, *next, contacts);
    return is_hit;
  }

  // It moves on without turning. Then no corner gets closer than the contacts
  // tell, and it is pushed out, so it cannot hang there for ever.
  Kinematics start = cur, moved = *next;
  start.twist.angular = moved.twist.angular = Vector3::Zero();
  if (SolveContacts(start, body.GetMassInv(), 1e-9f * body.GetInertiaInv(),
                    ContactSurface(), dt_sec, &contacts, &moved)) {
    next->twist.linear = moved.twist.linear;
    AddTouches(cur, *next, contacts);
  } else {
    moved.pose.position =
        cur.pose.position + moved.twist.linear * static_cast<float>(dt_sec);
  }
  moved.pose.orientation = cur.pose.orientation;
  next->pose = moved.pose;
  if (is_squeezed || IsSqueezed(cur, moved, dt_sec) ||
      !IsWayFree(cur, moved, dt_sec)) {
    // There is no room for it at all, and nobody can tell how hard that is
    next->pose = cur.pose;
    next->twist.linear.setZero();
    next->twist.angular.setZero();
    for (Touch& touch : touches_) touch.push = touch.turn = Vector3d::Zero();
  }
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

CollisionStepper::Limits CollisionStepper::FindLimits(
    const BasePhysicsBody& body, const Kinematics& cur, const Kinematics& next,
    TimeSec dt_sec, double fastest) const {
  const Vector3d position = cur.pose.position.cast<double>();

  // Obstacles that stand never add energy. So no point of it can move farther
  // than if all of it went into the speed and all of it into the spin too.
  // At the start too: whoever brakes hard gets further than its last speed
  // tells
  const auto get_energy = [&](const Kinematics& kin) {
    const Vector3 &speed = kin.twist.linear, &spin = kin.twist.angular;
    return 0.5 * body.GetMass() * speed.squaredNorm() +
           0.5 * spin.dot(body.GetInertia() * spin);
  };
  const double energy = std::max(get_energy(cur), get_energy(next));
  Limits limits;
  limits.speed = std::sqrt(2.0 * energy * body.GetMassInv());
  limits.spin = std::sqrt(2.0 * energy * body.GetInertiaInv().norm());
  // What moves does. Whoever bounces off gets away from it as fast as it came,
  // or turns, if it was hit far from its centre of gravity.
  limits.speed += 2.0 * fastest;
  limits.spin +=
      fastest * std::sqrt(body.GetMass() * body.GetInertiaInv().norm());
  limits.range =
      dt_sec * (limits.speed + limits.spin * reach_ + kMaxRecoverySpeed);
  // Another vehicle that runs into it also moves it at once
  const double way = (next.pose.position.cast<double>() - position).norm();
  limits.range = std::max(limits.range, way + dt_sec * kMaxRecoverySpeed);
  // Far from the origin its position is rounded, and skins are thicker by that
  limits.range += std::ldexp(position.cwiseAbs().maxCoeff(), -21);
  return limits;
}

bool CollisionStepper::IsSqueezed(const Kinematics& cur, const Kinematics& next,
                                  TimeSec dt_sec) const {
  if (moving_neighbors_.empty()) return false;
  const double way =
      (next.pose.position - cur.pose.position).cast<double>().norm();
  return way > limits_.range || next.twist.linear.norm() > limits_.speed ||
         next.twist.angular.norm() > limits_.spin;
}

double CollisionStepper::PlaceMoving(const Vector3d& position,
                                     TimeSec begin_sec, TimeSec dt_sec) {
  moving_neighbors_.clear();
  motions_.assign(1, Motion());
  double fastest = 0.0;
  for (const MovingObstacle& obstacle : moving_) {
    const Eigen::Affine3d start = obstacle.GetPlace(begin_sec / step_sec_);
    const Eigen::Affine3d end =
        obstacle.GetPlace((begin_sec + dt_sec) / step_sec_);
    Motion motion;
    motion.way = end * start.inverse();
    motion.velocity = (motion.way * position - position) / dt_sec;
    const Eigen::AngleAxisd turn(motion.way.linear());
    motion.spin = turn.axis() * turn.angle() / dt_sec;
    motion.range = (end.translation() - start.translation()).norm() +
                   turn.angle() * obstacle.reach;
    fastest = std::max(fastest, motion.range / dt_sec);
    for (const ConvexShape& shape : obstacle.shapes) {
      ConvexShape placed;
      MoveShape(shape, start.linear(), start.translation(), &placed);
      moving_neighbors_.push_back(
          {ObstaclePiece(obstacle.number, false, std::move(placed)),
           Separation()});
      moving_neighbors_.back().separation.normal.setZero();
      moving_neighbors_.back().motion = motions_.size();
    }
    motions_.push_back(motion);
  }
  return fastest;
}

void CollisionStepper::FindClose(const Obstacles& obstacles,
                                 const BasePhysicsBody& body,
                                 const Kinematics& cur, const Kinematics& next,
                                 TimeSec begin_sec, TimeSec dt_sec) {
  const Vector3d position = cur.pose.position.cast<double>();
  position_at_start_ = position;
  part_sec_ = dt_sec;

  const double fastest = PlaceMoving(position, begin_sec, dt_sec);
  limits_ = FindLimits(body, cur, next, dt_sec, fastest);

  close_.clear();
  owners_.clear();
  UpdateNeighbors(obstacles, position, limits_.range);
  around_.setEmpty();
  std::vector<Neighbor*> candidates;
  candidates.reserve(neighbors_.size() + moving_neighbors_.size());
  for (Neighbor& neighbor : neighbors_) candidates.push_back(&neighbor);
  for (Neighbor& neighbor : moving_neighbors_) candidates.push_back(&neighbor);
  for (Neighbor* candidate : candidates) {
    Neighbor& neighbor = *candidate;
    const ObstaclePiece& piece = neighbor.piece;
    const double way_to_it = motions_[neighbor.motion].range;
    const double radius = reach_ + limits_.range + kSkin + way_to_it;
    if (piece.box.squaredExteriorDistance(position) > radius * radius) continue;
    if (around_.isEmpty()) {
      MoveShape(shape_, GetRotation(cur.pose), position, &shape_at_start_);
      const Vector3d way = Vector3d::Constant(limits_.range + kSkin);
      const AlignedBox3d box = shape_at_start_.GetBox();
      around_ = AlignedBox3d(box.min() - way, box.max() + way);
    }
    if (around_.squaredExteriorDistance(piece.box) > way_to_it * way_to_it)
      continue;

    // The direction of the last step often shows already that it is far away
    const ConvexShape& obstacle = piece.GetShape();
    Separation& separation = neighbor.separation;
    const double radii = shape_.radius + obstacle.radius;
    const double close = radii + kSkin + limits_.range + way_to_it;
    if (shape_at_start_.FindLowest(separation.normal) -
            obstacle.FindHighest(separation.normal) >
        close) {
      continue;
    }
    neighbor.is_apart = FindSeparation(shape_at_start_, obstacle,
                                       separation.normal, &separation);
    if (neighbor.is_apart && separation.gap > close) continue;
    // Whoever is deep in something round is in it even beside its middle
    if (separation.gap < radii - kDeep) neighbor.is_apart = false;
    neighbor.has_contacts = false;
    close_.push_back(&neighbor);
  }

  steps_out_ = std::max(steps_out_ - 1, 0);
  for (const Neighbor* neighbor : close_) {
    constexpr double kTooClose = 1e-4;  // m, nobody gets there by a landing
    const double radii = shape_.radius + neighbor->piece.GetShape().radius;
    if (!neighbor->is_apart || neighbor->separation.gap < radii + kTooClose)
      steps_out_ = 50;
  }
  FindWaysOut();
}

void CollisionStepper::FindWaysOut() {
  ways_out_.clear();
  std::vector<std::pair<Neighbor*, WayOut>> ways;
  const auto add_way = [&](Neighbor* neighbor, bool is_way_down_free) {
    const ObstaclePiece& piece = neighbor->piece;
    if (const auto way = FindWayOut(shape_at_start_, piece.GetShape(),
                                    piece.is_ground, is_way_down_free)) {
      ways.emplace_back(neighbor, *way);
    }
  };
  bool is_in_ground = false;
  for (Neighbor* neighbor : close_) {
    if (neighbor->is_apart) continue;
    is_in_ground = is_in_ground || neighbor->piece.is_ground;
    neighbor->way_out.setZero();
    add_way(neighbor, true);
  }

  // Between a pad and the ground below it there is no room
  const auto leads = [](const WayOut& way, const Vector3d& direction) {
    return way.direction.dot(direction) > kFlatEnough;
  };
  const bool is_lifted =
      std::any_of(ways.begin(), ways.end(),
                  [&](const auto& way) { return leads(way.second, kUp); });
  for (size_t i = 0; i < ways.size();) {
    const auto [neighbor, way] = ways[i];
    if (leads(way, -kUp) && (is_lifted || !IsFreeBelow(way.depth))) {
      ways.erase(ways.begin() + i);
      add_way(neighbor, false);
    } else {
      ++i;
    }
  }

  // The shortest way out of one brick of a wall may lead into the next one. So
  // the deepest shows the way, and whatever the vehicle leaves there too needs
  // no other one. But the ground always lifts it.
  std::stable_sort(ways.begin(), ways.end(), [](const auto& a, const auto& b) {
    return a.second.depth > b.second.depth;
  });
  for (const auto& [neighbor, way] : ways) {
    neighbor->way_out = way.direction;
    const auto known =
        std::find_if(ways_out_.begin(), ways_out_.end(),
                     [&piece = neighbor->piece](const WayOut& other) {
                       return Leaves(piece, other);
                     });
    if (known == ways_out_.end()) {
      ways_out_.push_back(way);
    } else if (!neighbor->piece.is_ground && !leads(way, known->direction)) {
      neighbor->way_out = known->direction;
    }
  }
  if (!is_in_ground) return;
  // And so it must get through what stands there above it
  close_.erase(std::remove_if(close_.begin(), close_.end(),
                              [](const Neighbor* neighbor) {
                                return neighbor->is_apart &&
                                       neighbor->separation.normal.dot(kUp) <
                                           -0.1;
                              }),
               close_.end());
}

std::vector<ContactFinder> CollisionStepper::MakeFinders(const Kinematics& cur,
                                                         const Kinematics& next,
                                                         TimeSec dt_sec) const {
  const Vector3d center = cur.pose.position.cast<double>();
  Eigen::Affine3d motion;
  motion.linear() = GetRotation(next.pose) * GetRotation(cur.pose).transpose();
  motion.translation() =
      next.pose.position.cast<double>() - motion.linear() * center;
  const Vector3d speed = cur.twist.linear.cast<double>();
  const Vector3d spin =
      GetRotation(cur.pose) * cur.twist.angular.cast<double>();
  std::vector<ContactFinder> finders;
  finders.reserve(motions_.size());
  for (const Motion& other : motions_) {
    finders.emplace_back(shape_at_start_, other.way.inverse() * motion, center,
                         speed - other.velocity, spin - other.spin,
                         limits_.range + other.range, dt_sec, steps_out_ > 0);
  }
  return finders;
}

Vector3d CollisionStepper::GetVelocity(const Motion& motion,
                                       const Vector3d& arm) const {
  const Vector3d place = position_at_start_ + arm;
  return (motion.way * place - place) / part_sec_;
}

bool CollisionStepper::IsInTheWay(const Neighbor& neighbor,
                                  const Vector3d& normal) const {
  const ObstaclePiece& piece = neighbor.piece;
  const auto& sides = piece.GetShape().faces;
  // The edges of a mesh would hold back whoever gets out of another triangle of
  // it, like stones. But they may carry it, and whoever is fast could get
  // through a wall of the mesh there. Other meshes must hold it at their edges,
  // or something that pushes it would push it into them.
  constexpr double kSlow = 0.025;  // m in a step
  if (sides.size() == 2 && limits_.range < kSlow &&
      std::abs(sides[0].normal.dot(normal)) < 1.0 - 1e-6 &&
      std::any_of(
          close_.begin(), close_.end(),
          [&](const Neighbor* other) {
            return !other->is_apart &&
                   other->piece.obstacle == piece.obstacle &&
                   other->way_out.dot(normal) < kFlatEnough;
          })) {
    return false;
  }

  // Whoever is pushed by one thing must not get through the wall or the ground
  // beside it because that is made of small triangles
  if (sides.size() == 2 &&
      std::none_of(close_.begin(), close_.end(), [&](const Neighbor* other) {
        return !other->is_apart && other->piece.obstacle == piece.obstacle;
      })) {
    return true;
  }

  // What it leaves on its way out too must not hold it back. But that may be
  // the rest of the floor, which still carries it.
  return std::none_of(
      ways_out_.begin(), ways_out_.end(), [&](const WayOut& way) {
        return way.direction.dot(normal) < kFlatEnough && Leaves(piece, way);
      });
}

bool CollisionStepper::IsWayFree(const Kinematics& cur, const Kinematics& next,
                                 TimeSec dt_sec) const {
  const std::vector<ContactFinder> finders = MakeFinders(cur, next, dt_sec);
  return std::none_of(close_.begin(), close_.end(),
                      [&](const Neighbor* neighbor) {
                        ContactFinder::Hit hit;
                        return neighbor->is_apart &&
                               finders[neighbor->motion].FindHit(
                                   neighbor->piece.GetShape(),
                                   neighbor->separation, true, &hit) &&
                               IsInTheWay(*neighbor, hit.normal);
                      });
}

bool CollisionStepper::AddContacts(const Kinematics& cur,
                                   const Kinematics& next, TimeSec dt_sec,
                                   std::vector<Contact>* contacts) {
  struct NeighborHit {
    Neighbor* neighbor;
    ContactFinder::Hit hit;
  };
  const std::vector<ContactFinder> finders = MakeFinders(cur, next, dt_sec);
  std::vector<NeighborHit> hits;
  double earliest = 2.0;
  Vector3d normal = Vector3d::Zero();
  const size_t count_before = contacts->size();
  AddWaysOut(cur.pose.position.cast<double>(), finders, contacts);
  bool is_any_resting = contacts->size() > count_before;
  for (Neighbor* neighbor : close_) {
    ContactFinder::Hit hit;
    if (!neighbor->is_apart ||
        !finders[neighbor->motion].FindHit(neighbor->piece.GetShape(),
                                           neighbor->separation,
                                           neighbor->has_contacts, &hit) ||
        !IsInTheWay(*neighbor, hit.normal)) {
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
  std::vector<Contact> found;
  for (const NeighborHit& candidate : hits) {
    const ContactFinder::Hit& hit = candidate.hit;
    if (is_any_resting
            ? !hit.is_resting
            : hit.time > earliest && hit.normal.dot(normal) < kSameDirection) {
      continue;
    }
    found.clear();
    finders[candidate.neighbor->motion].AddContacts(
        candidate.neighbor->piece.GetShape(), hit, &found);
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
    Take(found, candidate.neighbor, contacts);
  }
  return true;
}

void CollisionStepper::Take(const std::vector<Contact>& found,
                            Neighbor* neighbor,
                            std::vector<Contact>* contacts) {
  for (Contact contact : found) {
    // Whoever was put into something stops there before it is moved out
    if (!was_touching_) contact.gap = std::max(contact.gap, 0.0);
    contact.velocity = GetVelocity(motions_[neighbor->motion], contact.arm);
    contacts->push_back(contact);
    owners_.push_back(neighbor->piece.obstacle);
  }
  neighbor->has_contacts = true;
}

bool CollisionStepper::IsFreeBelow(double depth) const {
  ConvexShape way = shape_at_start_;
  for (const Vector3d& point : shape_at_start_.points)
    way.points.push_back(point - depth * kUp);
  const AlignedBox3d box = way.GetBox();
  return std::none_of(
      neighbors_.begin(), neighbors_.end(), [&](const Neighbor& neighbor) {
        const ObstaclePiece& piece = neighbor.piece;
        // It is in these already, so they have their own way out
        const bool is_known = std::any_of(
            close_.begin(), close_.end(), [&](const Neighbor* other) {
              return !other->is_apart &&
                     other->piece.obstacle == piece.obstacle;
            });
        Separation separation;
        return !is_known && box.intersects(piece.box) &&
               !FindSeparation(way, piece.GetShape(), kUp, &separation);
      });
}

void CollisionStepper::AddWaysOut(const Vector3d& position,
                                  const std::vector<ContactFinder>& finders,
                                  std::vector<Contact>* contacts) {
  for (Neighbor* neighbor : close_) {
    if (neighbor->has_contacts) continue;
    const ConvexShape& obstacle = neighbor->piece.GetShape();
    const ContactFinder& finder = finders[neighbor->motion];
    std::vector<Contact> way;
    if (neighbor->is_apart) {
      // Round shapes can be in each other although their middles are apart
      ContactFinder::Hit hit;
      if (neighbor->separation.gap >= shape_.radius + obstacle.radius ||
          !finder.FindHit(obstacle, neighbor->separation, false, &hit) ||
          !IsInTheWay(*neighbor, hit.normal)) {
        continue;
      }
      finder.AddContacts(obstacle, hit, &way);
    } else if (!neighbor->way_out.isZero(0.0)) {
      finder.AddContactsOnWayOut(obstacle, neighbor->way_out, &way);
    }
    // This is a touch, even if nothing pushes. So the next step knows it.
    Touch touch{neighbor->piece.obstacle, position, kUp, 0.0};
    if (!way.empty()) {
      const Contact& deepest = *std::min_element(
          way.begin(), way.end(),
          [](const Contact& a, const Contact& b) { return a.gap < b.gap; });
      touch.normal = deepest.normal;
      touch.place += deepest.arm;
      touch.place +=
          (deepest.level - touch.normal.dot(touch.place)) * touch.normal;
    }
    if (std::none_of(touches_.begin(), touches_.end(), [&](const Touch& known) {
          return known.obstacle == touch.obstacle;
        })) {
      touches_.push_back(touch);
    }
    Take(way, neighbor, contacts);
  }
}

std::vector<Contact> CollisionStepper::FindSimpleContacts(
    const Kinematics& cur) {
  const Vector3d position = cur.pose.position.cast<double>();
  std::vector<Contact> contacts;
  owners_.clear();
  for (const Neighbor* neighbor : close_) {
    const ConvexShape& obstacle = neighbor->piece.GetShape();
    const Vector3d& normal = neighbor->separation.normal;
    if (!neighbor->is_apart || !IsInTheWay(*neighbor, normal)) continue;
    const double level = obstacle.FindHighest(normal) + obstacle.radius;
    for (const Vector3d& corner : shape_at_start_.points) {
      const Vector3d place = corner - normal * shape_at_start_.radius;
      Contact contact;
      contact.arm = place - position;
      contact.normal = normal;
      contact.level = level;
      contact.gap = normal.dot(place) - level - kSkin;
      contact.velocity = GetVelocity(motions_[neighbor->motion], contact.arm);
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
    const double level =
        contact.level + part_sec_ * contact.velocity.dot(contact.normal);
    place += (level - contact.normal.dot(place)) * contact.normal;
    auto touch = std::find_if(
        touches_.begin(), touches_.end(),
        [&](const Touch& known) { return known.obstacle == owners_[i]; });
    if (touch == touches_.end())
      touch = touches_.insert(touch, {owners_[i], place, contact.normal, 0.0});
    if (touch->impulse < impulse) {
      touch->place = place;
      touch->normal = contact.normal;
      touch->impulse = impulse;
    }
    touch->push += contact.impulse;
    touch->turn += contact.arm.cross(contact.impulse);
  }
}

}  // namespace projectairsim
}  // namespace microsoft
