// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "contact_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace microsoft {
namespace projectairsim {

namespace {

using Matrix3 = Eigen::Matrix3d;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector2 = Eigen::Vector2d;
using Vector = Eigen::Vector3d;

constexpr double kStill = 1e-5;       // m/s
constexpr double kCreeping = 1e-4;    // m/s
constexpr double kGive = 1e-8;        // of the speed that a push changes
constexpr double kTooDeep = 1e-6;     // m, beyond the allowed depth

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
//
// It rubs at most `friction` times as strong as it presses. So all pushes that
// are possible form a cone, and Find() takes the one that fits best. Such a
// push would lift a body that slides, by `friction` times the speed of sliding.
// `lift` makes up for that.
struct Hold {
  Vector normal, across[2];  // the directions
  Motion out, side[2];       // the same for the scaled motion
  double obstacle_out;       // speed of the obstacle
  Vector2 obstacle_side;
  double goal = 0.0;  // the lowest speed out of the obstacle that is allowed
  double given = 0.0;  // an impulse that it has pushed back already
  // Result: the impulses in these directions
  double press = 0.0;
  Vector2 rub = Vector2::Zero();

  // For the search. Obstacles give way a little: speed per impulse, beyond the
  // push that is known already
  double friction = 0.0;
  double give = 0.0;
  double known_press = 0.0;
  Vector2 known_rub = Vector2::Zero();
  double lift = 0.0;
  bool slides = false;
  Vector2 rub_direction = Vector2::Zero();
  double rub_part = 0.0;  // of what would be needed to stop it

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

  // What the body gains because the obstacle moves
  double Work() const { return press * obstacle_out + rub.dot(obstacle_side); }

  void Begin(double new_friction, double softness) {
    friction = new_friction;
    give = softness * out.squaredNorm();
    known_press = press;
    known_rub = rub;
  }

  // Finds the push that belongs to this motion
  void Find(const Motion& motion) {
    const double wanted = known_press + (goal - lift - SpeedOut(motion)) / give;
    const Vector2 wanted_rub = known_rub - Slide(motion) / give;
    const double size = wanted_rub.norm();
    press = std::max(0.0, wanted);
    rub = wanted_rub;
    slides = size >= friction * (press + given);
    if (!slides) return;
    // The nearest one that friction allows
    press = std::max(0.0, (wanted + friction * (size - friction * given)) /
                              (1.0 + friction * friction));
    rub_part = size > 0.0 ? friction * (press + given) / size : 0.0;
    rub = rub_part * wanted_rub;
    rub_direction = size > 0.0 ? Vector2(wanted_rub / size) : wanted_rub;
  }

  Motion Effect() const { return press * out + Along(rub); }

  // How much the push shrinks when the motion changes, if its lift does too
  Matrix6 Slope(const Motion& motion, bool lift_changes) const {
    Motion lifted = Motion::Zero();
    const Vector2 slide = Slide(motion);
    if (lift_changes && slide.norm() > 0.0)
      lifted = friction / slide.norm() * Along(slide);
    Matrix6 slope = Matrix6::Zero();
    if (slides) {
      const Motion pressed = out + friction * Along(rub_direction);
      const Motion turned =
          rub_direction[0] * side[1] - rub_direction[1] * side[0];
      slope = rub_part * turned * turned.transpose();
      if (press > 0.0)
        slope += pressed / (1.0 + friction * friction) *
                 (pressed + lifted).transpose();
    } else {
      slope = side[0] * side[0].transpose() + side[1] * side[1].transpose();
      if (press > 0.0) slope += out * (out + lifted).transpose();
    }
    return slope / give;
  }

 private:
  Motion Along(const Vector2& direction) const {
    return direction[0] * side[0] + direction[1] * side[1];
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

void FindLifts(const Motion& motion, std::vector<Hold>* holds) {
  for (auto& hold : *holds)
    hold.lift = hold.friction * hold.Slide(motion).norm();
}

Matrix6 FindSlope(const Motion& motion, bool lifts_change,
                  const std::vector<Hold>& holds) {
  Matrix6 slope = Matrix6::Identity();
  for (const auto& hold : holds) slope += hold.Slope(motion, lifts_change);
  return slope;
}

bool IsExact(const Motion& change, const Motion& free) {
  return change.norm() < 1e-13 * (1.0 + free.norm());
}

// Finds the motion that all pushes together lead to, from a guess. That takes
// six equations, but which ones depends on where the body presses, sticks and
// slides. So this assumes what it sees in the guess, solves them, and looks
// again. It mostly takes 2 or 3 steps. Returns false if it goes back and forth
// without an end. If it is careful, it makes a step shorter, up to a limit, that
// does not bring it closer.
bool SolveDirectly(const Motion& free, bool is_careful,
                   std::vector<Hold>* holds, Motion* motion) {
  constexpr double kSmallError = 1e-10;
  constexpr int kMaxTries = 8;
  const int max_steps = is_careful ? 15 : 10;

  FindLifts(*motion, holds);
  Motion error = FindPushes(free, *motion, holds);
  for (int step = 0; step < max_steps; ++step) {
    Motion change =
        FindSlope(*motion, true, *holds).partialPivLu().solve(error);
    const Motion start = *motion;
    const double allowed = std::max(error.norm(), kSmallError);
    int tries = 0;
    do {
      if (tries > 0) change *= 0.5;
      *motion = start - change;
      FindLifts(*motion, holds);
      error = FindPushes(free, *motion, holds);
    } while (is_careful && error.norm() > allowed && ++tries < kMaxTries);
    if (IsExact(change, free)) return true;
  }
  return false;
}

// Does the same without changing the lifts. Then exactly one motion fits: the
// one that takes the least work, and `error` points away from it. No push of it
// gives the body energy.
void SolveWithFixedLifts(const Motion& free, std::vector<Hold>* holds,
                         Motion* motion) {
  // Mostly less than 10 are enough. But if this stops too early, the pushes do
  // not explain the motion.
  constexpr int kMaxSteps = 200;
  constexpr int kMaxTries = 30;

  for (int step = 0; step < kMaxSteps; ++step) {
    const Motion error = FindPushes(free, *motion, holds);
    const Motion change = FindSlope(*motion, false, *holds).llt().solve(error);
    // Go so far in this direction that the work stops to shrink
    const double most = error.dot(change);
    double part = 1.0, too_short = 0.0, too_far = 0.0;
    for (int i = 0; i < kMaxTries; ++i) {
      const double shrinks =
          FindPushes(free, *motion - part * change, holds).dot(change);
      if (std::abs(shrinks) < 0.1 * most) break;
      (shrinks > 0.0 ? too_short : too_far) = part;
      part = too_far > 0.0 ? 0.5 * (too_short + too_far) : 2.0 * part;
    }
    *motion -= part * change;
    if (IsExact(part * change, free)) break;
  }
  FindPushes(free, *motion, holds);
}

// Finds all pushes and returns the motion that they lead to
Motion SolveAllPushes(const Motion& free, double friction,
                      std::vector<Hold>* holds) {
  constexpr int kMaxRounds = 20;
  constexpr double kHarder = 0.3;  // from round to round
  constexpr double kHardest = 1e-6;
  constexpr double kSmallChange = 1e-10;

  const auto forget = [](std::vector<Hold>* holds) {
    for (auto& hold : *holds) {
      hold.press = hold.lift = 0.0;
      hold.rub.setZero();
    }
  };
  forget(holds);
  for (auto& hold : *holds) hold.Begin(friction, kGive);
  Motion motion = free;
  if (SolveDirectly(free, false, holds, &motion)) return motion;

  // Friction depends on the pressure and the pressure on friction, and with
  // hard obstacles a tiny motion changes both a lot. So begin with soft ones
  // and make them harder, while every contact keeps the push that it has.
  forget(holds);
  motion = free;
  double softness = 1.0;
  for (int round = 0; round < kMaxRounds; ++round) {
    for (auto& hold : *holds) hold.Begin(friction, softness);
    const Motion before = motion;
    if (round == 0) {  // A body that can rest somewhere does so
      SolveWithFixedLifts(free, holds, &motion);
    } else if (!SolveDirectly(free, true, holds, &motion)) {
      motion = before;
      FindLifts(motion, holds);
      SolveWithFixedLifts(free, holds, &motion);
    }
    double change = (motion - before).norm();
    for (const auto& hold : *holds) {
      const double goes_in = (hold.press - hold.known_press) * hold.give;
      change = std::max(change, std::abs(goes_in) / hold.out.norm());
    }
    if (round > 0 && change < kSmallChange * (1.0 + free.norm())) return motion;
    softness = std::max(kHarder * softness, kHardest);
  }

  // It is close, but it may still go into an obstacle a little. So press there
  std::vector<Hold> last = *holds;
  forget(&last);
  for (auto& hold : last) hold.Begin(0.0, kGive);
  const Motion found = motion;
  SolveWithFixedLifts(found, &last, &motion);
  for (size_t i = 0; i < holds->size(); ++i) (*holds)[i].press += last[i].press;
  return motion;
}

// The same, but fast. On a floor of small triangles a body has hundreds of
// contacts, and only a few of them carry it. So this begins with those that
// push anyway and adds the one where the body goes in the fastest, until it
// goes in nowhere.
Motion SolvePushes(const Motion& free, double friction,
                   std::vector<Hold>* holds) {
  constexpr size_t kFew = 6;
  constexpr double kGoesIn = 1e-8;  // m/s
  if (holds->size() <= kFew) return SolveAllPushes(free, friction, holds);

  std::vector<Hold> chosen;
  std::vector<size_t> origins;
  std::vector<bool> is_chosen(holds->size(), false);
  const auto choose = [&](size_t i) {
    chosen.push_back((*holds)[i]);
    origins.push_back(i);
    is_chosen[i] = true;
  };
  for (size_t i = 0; i < holds->size(); ++i)
    if ((*holds)[i].given > 0.0) choose(i);

  Motion motion = free;
  while (true) {
    if (!chosen.empty()) motion = SolveAllPushes(free, friction, &chosen);
    size_t worst = holds->size();
    double fastest = kGoesIn;
    for (size_t i = 0; i < holds->size(); ++i) {
      const Hold& hold = (*holds)[i];
      const double speed_in = hold.goal - hold.SpeedOut(motion);
      if (is_chosen[i] || speed_in <= fastest) continue;
      fastest = speed_in;
      worst = i;
    }
    // Those that contradict each other would go on like this for ever
    constexpr size_t kMany = 32;
    if (worst == holds->size() || chosen.size() >= kMany) break;
    choose(worst);
  }
  for (Hold& hold : *holds) {
    hold.press = 0.0;
    hold.rub.setZero();
  }
  for (size_t i = 0; i < chosen.size(); ++i) (*holds)[origins[i]] = chosen[i];
  return motion;
}

// Finds the motion that takes the body out of everything at the speeds that the
// holds ask for. Obstacles on two sides can ask for the opposite. So these are
// only wishes, and it goes where they press the least. But those without a wish
// are hard limits.
Motion FindWayOut(std::vector<Hold>* holds) {
  constexpr double kSoftness = 1e-3;
  for (auto& hold : *holds) {
    hold.press = hold.lift = 0.0;
    hold.rub.setZero();
    hold.Begin(0.0, hold.goal > 0.0 ? kSoftness : kGive);
  }
  Motion motion = Motion::Zero();
  SolveWithFixedLifts(Motion::Zero(), holds, &motion);
  return motion;
}

// Where the body hits something fast, it does not just stop. The obstacle also
// gives back a part of the push. `way` has taken the body to the places that it
// reaches in this step. Returns how it moves after that, and `holds` gets all
// pushes.
Motion Bounce(const Motion& start, const Motion& free, const Motion& way,
              const std::vector<Contact>& contacts,
              const ContactSurface& surface, double dt,
              std::vector<Hold>* holds) {
  std::vector<Hold> stops;
  std::vector<size_t> reached;
  std::vector<size_t> hits;  // numbers in stops
  double time = dt;          // of the first hit
  for (size_t i = 0; i < holds->size(); ++i) {
    Hold hold = (*holds)[i];
    const double gap = std::max(contacts[i].gap, 0.0);
    const double gap_at_end = gap + hold.SpeedOut(way) * dt;
    if (std::min(gap, gap_at_end) > kTouching) continue;
    if (hold.SpeedOut(start) < -kBounceSpeed) {
      hits.push_back(stops.size());
      const double speed = -hold.SpeedOut(free);
      if (gap < time * speed) time = gap / speed;
    }
    hold.goal = 0.0;
    stops.push_back(hold);
    reached.push_back(i);
  }
  if (hits.empty()) return way;

  // It must not end up with more energy than it had at the hit, or than it had
  // at first and got from other forces on the way of this step
  const double most_at_end =
      0.5 * start.squaredNorm() + (free - start).dot(way);
  const std::vector<Hold> unsolved = stops;
  Motion stopped;
  double left;  // of the energy, when it stands still where it presses
  for (const double part_of_step : {time / dt, 1.0}) {
    // What other forces do after the hit only counts if it is needed for that
    const Motion before = start + part_of_step * (free - start);
    stops = unsolved;
    stopped = SolvePushes(before, surface.friction, &stops);
    left = std::min(0.5 * before.squaredNorm(), most_at_end) -
           0.5 * stopped.squaredNorm();
    for (const Hold& hold : stops) left += hold.Work();
    if (left >= 0.0) break;
  }

  // Several places together could throw the body faster than it came. So they
  // give back only as much as there is energy for
  Motion back = Motion::Zero();
  for (size_t i : hits) {
    stops[i].given = surface.restitution * stops[i].press;
    back += stops[i].given * stops[i].out;
  }
  const double needed = 0.5 * back.squaredNorm();
  double part = 1.0;
  if (needed > left) part = left > 0.0 ? std::sqrt(left / needed) : 0.0;

  std::vector<Hold> rest = stops;
  for (Hold& hold : rest) hold.given *= part;
  const Motion motion =
      SolvePushes(stopped + part * back, surface.friction, &rest);
  for (size_t i = 0; i < reached.size(); ++i) {
    Hold& hold = (*holds)[reached[i]];
    hold.press = stops[i].press + rest[i].given + rest[i].press;
    hold.rub = stops[i].rub + rest[i].rub;
  }
  return motion;
}

}  // namespace

Vector GetOwnTurn(const Matrix3& inertia, const Matrix3& inertia_inv,
                  const Vector& spin, double dt_sec) {
  // In parts in which it turns only a little. This is no longer possible if
  // something spins as fast as nothing real does, or is not even a number.
  constexpr double kMostAngle = 250.0;  // rad
  const double angle = spin.norm() * dt_sec;
  if (!(angle < kMostAngle)) return Vector::Zero();
  const int parts = 1 + static_cast<int>(4.0 * angle);
  Vector now = spin;
  for (int part = 0; part < parts; ++part) {
    // The mean of the spins before and after that keeps the energy
    Vector next = now;
    for (int i = 0; i < 6; ++i) {
      const Vector mean = 0.5 * (now + next);
      next = now - dt_sec / parts * inertia_inv * mean.cross(inertia * mean);
    }
    now = next;
  }
  return now - spin;
}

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
  std::vector<Hold> holds;
  holds.reserve(contacts->size());
  double reach = 0.0;
  bool obstacles_move = false;
  for (const auto& contact : *contacts) {
    holds.emplace_back(contact, scale);
    if (contact.gap > kTouching) holds.back().goal = -contact.gap / dt;
    reach = std::max(reach, contact.arm.norm());
    obstacles_move = obstacles_move || !contact.velocity.isZero(0.0);
  }

  // Step 2 - Find its way, and how it moves at the end of it
  Motion way = SolvePushes(free, surface.friction, &holds);
  bool in_the_way = false;
  for (const Hold& hold : holds) in_the_way = in_the_way || hold.press > 0.0;
  Motion motion = surface.restitution > 0.0f
                      ? Bounce(start, free, way, *contacts, surface, dt, &holds)
                      : way;
  for (size_t i = 0; i < holds.size(); ++i)
    (*contacts)[i].impulse = holds[i].Impulse();

  // Step 3 - Where the body is still too deep inside, move it out without
  // giving it any speed. This must not take it in anywhere else.
  std::vector<Hold> deep, limits;
  for (size_t i = 0; i < holds.size(); ++i) {
    const double gap = (*contacts)[i].gap;
    const double gap_at_end = gap + holds[i].SpeedOut(way) * dt;
    const double depth = -gap_at_end - kAllowedDepth;
    Hold hold = holds[i];
    hold.obstacle_out = 0.0;
    if (depth > kTooDeep) {
      // If a deep one wished for more, the others would hardly count beside it
      hold.goal = std::min(kRecovery * depth / dt, kMaxRecoverySpeed);
      deep.push_back(hold);
    } else {
      hold.goal = -std::max(gap_at_end, 0.0) / dt;
      limits.push_back(hold);
    }
  }
  if (!in_the_way && deep.empty()) {
    // It only bounces when it gets there, so nothing has pushed it yet
    for (Contact& contact : *contacts) contact.impulse.setZero();
    return false;
  }
  const auto get_fastest = [&](const Motion& motion) {
    return scale.Linear(motion).norm() + reach * scale.Angular(motion).norm();
  };
  Motion recovery = Motion::Zero();
  if (!deep.empty()) {
    deep.insert(deep.end(), limits.begin(), limits.end());
    recovery = FindWayOut(&deep);
    // Obstacles on two sides can ask for a huge jump together
    const double fastest = get_fastest(recovery);
    if (fastest > kMaxRecoverySpeed) recovery *= kMaxRecoverySpeed / fastest;
    // Between two of them it must not creep for ever
    if (fastest < kStill) recovery.setZero();
  }

  // Step 4 - Take the step
  // Where friction just carries the weight, it would creep on without an end
  const double most = std::min(kCreeping, 1.001 * get_fastest(start));
  const double still = obstacles_move ? 0.0 : std::max(kStill, most);
  const bool stands_still = get_fastest(motion) < still;
  if (stands_still) motion.setZero();
  if (get_fastest(way) < still) way.setZero();
  way += recovery;

  const Kinematics free_step = *next;
  next->twist.linear = scale.Linear(motion).cast<float>();
  next->twist.angular =
      (rotation.transpose() * scale.Angular(motion)).cast<float>();
  next->pose.position =
      (cur.pose.position.cast<double>() + scale.Linear(way) * dt).cast<float>();
  const Vector turn = scale.Angular(way) * dt;
  const double angle = turn.norm();
  next->pose.orientation = cur.pose.orientation;
  if (angle > 0.0) {
    next->pose.orientation = (Eigen::AngleAxisd(angle, turn / angle) * attitude)
                                 .normalized()
                                 .cast<float>();
  }
  SetAccelsAfterContact(cur, free_step, inertia_inv, stands_still, dt_sec,
                        next);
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
  const auto get_rate = [&](const Vector3& before, const Vector3& after) {
    return Vector3(((after - before).cast<double>() / dt_sec).cast<float>());
  };
  next->contact_accels.linear =
      get_rate(cur.twist.linear, next->twist.linear) - next->accels.linear;
  next->contact_accels.angular =
      get_rate(cur.twist.angular, next->twist.angular) - next->accels.angular;
  const Eigen::AngleAxisd turn(cur.pose.orientation.cast<double>().conjugate() *
                               next->pose.orientation.cast<double>());
  next->contact_spin =
      (turn.angle() / dt_sec * turn.axis()).cast<float>() - next->twist.angular;
}

}  // namespace projectairsim
}  // namespace microsoft
