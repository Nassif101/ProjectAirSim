// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "contact_solver.hpp"

#include <algorithm>
#include <cmath>

namespace microsoft {
namespace projectairsim {

namespace {

using Matrix3 = Eigen::Matrix3d;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector2 = Eigen::Vector2d;
using Vector = Eigen::Vector3d;

constexpr double kBounceSpeed = 0.3;    // m/s, slower hits do not bounce
constexpr double kAllowedDepth = 3e-4;  // m, a body may stay this deep inside
constexpr double kRecovery = 0.2;       // of the depth beyond that, per step
constexpr double kMaxRecoverySpeed = 1.0;  // m/s
constexpr double kStill = 1e-5;            // m/s

// How the body moves and turns: six numbers, scaled so that its mass and its
// inertia are 1 in every direction. Then one vector per place and direction
// tells both how fast the place moves that way and what an impulse there does.
using Motion = Eigen::Matrix<double, 6, 1>;

class Scale {
 public:
  Scale(double mass_inv, const Matrix3& inertia_inv)
      : linear_(std::sqrt(mass_inv)),
        angular_(Eigen::LLT<Matrix3>(inertia_inv).matrixL()) {}

  Motion FromSpeeds(const Vector& linear, const Vector& angular) const {
    Motion motion;
    motion << linear / linear_,
        angular_.triangularView<Eigen::Lower>().solve(angular);
    return motion;
  }
  Vector Linear(const Motion& motion) const {
    return linear_ * motion.head<3>();
  }
  Vector Angular(const Motion& motion) const {
    return angular_ * motion.tail<3>();
  }
  Motion At(const Vector& arm, const Vector& direction) const {
    Motion motion;
    motion << linear_ * direction, angular_.transpose() * arm.cross(direction);
    return motion;
  }

 private:
  double linear_;
  Matrix3 angular_;
};

// One contact and what it does to the body. The place cannot go into the
// obstacle, and it rubs along it, but it is never pulled back.
struct Hold {
  Vector normal, across[2];  // the directions
  Motion out, side[2];       // the same for the scaled motion
  double obstacle_out;       // speed of the obstacle
  Vector2 obstacle_side;
  double goal = 0.0;  // the lowest speed out of the obstacle that is allowed
  // The most that it rubs: a part of the pressure, or a fixed impulse
  double friction = 0.0;
  double fixed_rub = 0.0;
  // Result: the impulses in these directions
  double press = 0.0;
  Vector2 rub = Vector2::Zero();

  // Obstacles give way by a tiny amount, so that the pushes follow from the
  // motion: speed per impulse, for a body with a mass of 1.
  static constexpr double kGive = 1e-7;

  Hold(const Contact& contact, const Scale& scale) : normal(contact.normal) {
    across[0] = normal
                    .cross(std::abs(normal.x()) < 0.7 ? Vector::UnitX()
                                                      : Vector::UnitY())
                    .normalized();
    across[1] = normal.cross(across[0]);
    out = scale.At(contact.arm, normal);
    obstacle_out = contact.velocity.dot(normal);
    for (int i : {0, 1}) {
      side[i] = scale.At(contact.arm, across[i]);
      obstacle_side[i] = contact.velocity.dot(across[i]);
    }
  }

  double SpeedOut(const Motion& motion) const {
    return out.dot(motion) - obstacle_out;
  }
  Vector2 Slide(const Motion& motion) const {
    return Vector2(side[0].dot(motion), side[1].dot(motion)) - obstacle_side;
  }
  Vector Impulse() const {
    return press * normal + rub[0] * across[0] + rub[1] * across[1];
  }

  double MostRub() const { return friction * press + fixed_rub; }

  // What the body gains because the obstacle moves
  double Work() const { return press * obstacle_out + rub.dot(obstacle_side); }

  // Finds the pushes that belong to this motion
  void Find(const Motion& motion) {
    press = std::max(0.0, goal - SpeedOut(motion)) / kGive;
    rub = -Slide(motion) / kGive;
    if (rub.norm() > MostRub()) rub *= MostRub() / rub.norm();
  }

  Motion Effect() const {
    return press * out + rub[0] * side[0] + rub[1] * side[1];
  }

  // How much these pushes shrink when the motion changes
  Matrix6 Slope(const Motion& motion) const {
    Matrix6 slope = Matrix6::Zero();
    Motion pressed = out;  // what more pressure does
    const Vector2 slide = Slide(motion);
    const double sliding = slide.norm();
    if (sliding > MostRub() * kGive) {
      const Vector2 along = slide / sliding;
      const Motion turned = along[0] * side[1] - along[1] * side[0];
      slope += MostRub() / sliding * turned * turned.transpose();
      pressed -= friction * (along[0] * side[0] + along[1] * side[1]);
    } else if (MostRub() > 0.0) {
      slope += side[0] * side[0].transpose() / kGive;
      slope += side[1] * side[1].transpose() / kGive;
    }
    if (press > 0.0) slope += pressed * out.transpose() / kGive;
    return slope;
  }
};

// Finds the pushes for this motion and returns what they do not explain of it
Motion FindPushes(const Motion& free, const Motion& motion,
                  std::vector<Hold>* holds) {
  Motion error = motion - free;
  for (auto& hold : *holds) {
    hold.Find(motion);
    error -= hold.Effect();
  }
  return error;
}

Matrix6 FindSlope(const Motion& motion, const std::vector<Hold>& holds) {
  Matrix6 slope = Matrix6::Identity();
  for (const auto& hold : holds) slope += hold.Slope(motion);
  return slope;
}

bool IsExact(const Motion& change, const Motion& free) {
  return change.norm() < 1e-13 * (1.0 + free.norm());
}

// Finds the motion that all pushes together lead to, from a guess. That takes
// six equations, but which ones depends on where the body presses, sticks and
// slides. So this assumes what it sees in the guess, solves them, and looks
// again. It mostly takes 2 or 3 steps. Returns false if it goes back and forth
// without an end.
bool SolveDirectly(const Motion& free, double friction,
                   std::vector<Hold>* holds, Motion* motion) {
  constexpr int kMaxSteps = 10;

  for (auto& hold : *holds) {
    hold.friction = friction;
    hold.fixed_rub = 0.0;
  }
  for (int step = 0; step < kMaxSteps; ++step) {
    const Motion error = FindPushes(free, *motion, holds);
    const Motion change =
        FindSlope(*motion, *holds).partialPivLu().solve(error);
    *motion -= change;
    if (IsExact(change, free)) return true;
  }
  return false;
}

// Does the same with fixed limits of friction. Then exactly one motion fits:
// the one that takes the least work, and `error` points away from it. It never
// goes into an obstacle and never gains energy.
void SolveWithFixedLimits(const Motion& free, const Eigen::VectorXd& limits,
                          std::vector<Hold>* holds, Motion* motion) {
  constexpr int kMaxSteps = 50;
  constexpr int kMaxTries = 40;

  for (size_t i = 0; i < holds->size(); ++i) {
    (*holds)[i].friction = 0.0;
    (*holds)[i].fixed_rub = limits[i];
  }
  for (int step = 0; step < kMaxSteps; ++step) {
    const Motion error = FindPushes(free, *motion, holds);
    const Motion change = FindSlope(*motion, *holds).llt().solve(error);
    // Go so far in this direction that the work stops to shrink
    const double most = error.dot(change);
    double part = 1.0, too_short = 0.0, too_far = 0.0;
    for (int i = 0; i < kMaxTries; ++i) {
      const double shrinks =
          FindPushes(free, *motion - part * change, holds).dot(change);
      if (std::abs(shrinks) < 0.01 * most) break;
      (shrinks > 0.0 ? too_short : too_far) = part;
      part = too_far > 0.0 ? 0.5 * (too_short + too_far) : 2.0 * part;
    }
    *motion -= part * change;
    if (IsExact(change, free)) break;
  }
  FindPushes(free, *motion, holds);
}

// Finds all pushes and returns the motion that they lead to
Motion SolvePushes(const Motion& free, double friction,
                   std::vector<Hold>* holds) {
  constexpr int kMaxRounds = 100;

  Motion motion = free;
  if (SolveDirectly(free, friction, holds, &motion)) return motion;

  // About 1 time in 100 that does not work, because friction depends on the
  // pressure and the pressure on friction. So fix the limits of friction,
  // correct them until they fit, and try the direct way again from there.
  Eigen::VectorXd limits = Eigen::VectorXd::Zero(holds->size());
  Eigen::VectorXd change = limits;
  double part = 1.0;
  motion = free;
  for (int round = 0; round < kMaxRounds; ++round) {
    SolveWithFixedLimits(free, limits, holds, &motion);
    std::vector<Hold> found = *holds;
    Motion exact = motion;
    if (SolveDirectly(free, friction, &found, &exact)) {
      holds->swap(found);
      return exact;
    }
    const Eigen::VectorXd last = change;
    for (size_t i = 0; i < holds->size(); ++i)
      change[i] = friction * (*holds)[i].press - limits[i];
    if (change.dot(last) < 0.0) part *= 0.5;  // they jump back and forth
    limits = (limits + part * change).cwiseMax(0.0);
  }
  return motion;
}

// Bounces in several places at once can leave a body faster than it came. This
// goes from the motion without bounces towards the one with them only as far as
// the body gains no energy. `holds` gets the pushes of the result.
Motion LimitBounce(const Motion& free, const Motion& stopped,
                   const std::vector<Hold>& stops, const Motion& bounced,
                   std::vector<Hold>* holds) {
  // The gain is a + b * part + c * part^2
  const Motion more = bounced - stopped;
  double a = 0.5 * (stopped.squaredNorm() - free.squaredNorm());
  double b = stopped.dot(more);
  const double c = 0.5 * more.squaredNorm();
  for (size_t i = 0; i < stops.size(); ++i) {
    a -= stops[i].Work();
    b -= (*holds)[i].Work() - stops[i].Work();
  }
  if (a + b + c <= 0.0) return bounced;

  const double part =
      a < 0.0 ? (std::sqrt(b * b - 4.0 * a * c) - b) / (2.0 * c) : 0.0;
  for (size_t i = 0; i < stops.size(); ++i) {
    auto& hold = (*holds)[i];
    hold.press = stops[i].press + part * (hold.press - stops[i].press);
    hold.rub = stops[i].rub + part * (hold.rub - stops[i].rub);
  }
  return stopped + part * more;
}

}  // namespace

bool SolveContacts(const Kinematics& cur, float mass_inv,
                   const Matrix3x3& inertia_inv, const ContactSurface& surface,
                   TimeSec dt_sec, std::vector<Contact>* contacts,
                   Kinematics* next) {
  if (contacts->empty()) return false;
  const double dt = dt_sec;
  const Eigen::Quaterniond attitude =
      cur.pose.orientation.cast<double>().normalized();
  const Matrix3 rotation = attitude.toRotationMatrix();
  const Scale scale(
      mass_inv, rotation * inertia_inv.cast<double>() * rotation.transpose());
  const Motion start =
      scale.FromSpeeds(cur.twist.linear.cast<double>(),
                       rotation * cur.twist.angular.cast<double>());
  const Motion free =
      scale.FromSpeeds(next->twist.linear.cast<double>(),
                       rotation * next->twist.angular.cast<double>());

  // Step 1 - Find out how the body may move at each contact
  std::vector<Hold> holds, stops;  // with and without bounces
  holds.reserve(contacts->size());
  stops.reserve(contacts->size());
  double reach = 0.0;
  bool bounces = false;
  bool obstacles_move = false;
  for (const auto& contact : *contacts) {
    Hold hold(contact, scale);
    const double before = hold.SpeedOut(start);
    const double after = hold.SpeedOut(free);
    hold.goal = contact.gap > kTouching ? -contact.gap / dt : 0.0;
    stops.push_back(hold);
    if (before < -kBounceSpeed && contact.gap + after * dt <= 0.0) {
      hold.goal = std::max(hold.goal, -surface.restitution * before);
      bounces = bounces || surface.restitution > 0.0f;
    }
    holds.push_back(hold);
    reach = std::max(reach, contact.arm.norm());
    obstacles_move = obstacles_move || !contact.velocity.isZero(0.0);
  }

  // Step 2 - Change its motion
  Motion motion = SolvePushes(free, surface.friction, &holds);
  if (bounces) {
    const Motion stopped = SolvePushes(free, surface.friction, &stops);
    motion = LimitBounce(free, stopped, stops, motion, &holds);
  }
  bool in_the_way = false;
  for (size_t i = 0; i < holds.size(); ++i) {
    (*contacts)[i].impulse = holds[i].Impulse();
    in_the_way = in_the_way || !(*contacts)[i].impulse.isZero(0.0);
  }

  // Step 3 - Where the body is still too deep inside, move it out without
  // giving it any speed
  std::vector<Hold> deep;
  for (size_t i = 0; i < holds.size(); ++i) {
    const double gap = (*contacts)[i].gap;
    const double depth = -gap - holds[i].SpeedOut(motion) * dt - kAllowedDepth;
    if (gap < 0.0 && depth > 0.0) {
      deep.push_back(holds[i]);
      deep.back().goal = std::min(kRecovery * depth / dt, kMaxRecoverySpeed);
      deep.back().obstacle_out = 0.0;
    }
  }
  if (!in_the_way && deep.empty()) return false;
  Motion recovery = Motion::Zero();
  if (!deep.empty()) recovery = SolvePushes(Motion::Zero(), 0.0, &deep);

  // Step 4 - Take the step
  Vector linear = scale.Linear(motion);
  Vector angular = scale.Angular(motion);
  const bool stands_still =
      !obstacles_move && linear.norm() + reach * angular.norm() < kStill;
  if (stands_still) {
    linear.setZero();
    angular.setZero();
  }
  const Kinematics free_step = *next;
  next->twist.linear = linear.cast<float>();
  next->twist.angular = (rotation.transpose() * angular).cast<float>();
  SetAccelsAfterContact(cur, free_step, inertia_inv, stands_still, dt_sec,
                        next);
  next->pose.position = (cur.pose.position.cast<double>() +
                         (linear + scale.Linear(recovery)) * dt)
                            .cast<float>();
  const Vector turn = (angular + scale.Angular(recovery)) * dt;
  const double angle = turn.norm();
  next->pose.orientation = cur.pose.orientation;
  if (angle > 0.0) {
    next->pose.orientation = (Eigen::AngleAxisd(angle, turn / angle) * attitude)
                                 .normalized()
                                 .cast<float>();
  }
  return true;
}

void SetAccelsAfterContact(const Kinematics& cur, const Kinematics& free,
                           const Matrix3x3& inertia_inv, bool stands_still,
                           TimeSec dt_sec, Kinematics* next) {
  if (stands_still) {
    next->accels = Accelerations::Zero();
  } else {
    next->accels = free.accels;
    // A spin turns its own axis. That part belongs to the new spin now.
    const Matrix3 inverse = inertia_inv.cast<double>();
    const Matrix3 inertia = inverse.inverse();
    const Vector before = free.twist.angular.cast<double>();
    const Vector after = next->twist.angular.cast<double>();
    next->accels.angular += (inverse * (before.cross(inertia * before) -
                                        after.cross(inertia * after)))
                                .cast<float>();
  }
  // The free flight takes the average of both accelerations
  next->contact_accel =
      ((next->twist.linear - cur.twist.linear).cast<double>() / dt_sec)
          .cast<float>() -
      0.5f * (cur.accels.linear + next->accels.linear);
}

}  // namespace projectairsim
}  // namespace microsoft
