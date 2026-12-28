// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "momentum_exchange.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

#include "contact_finder.hpp"
#include "contact_solver.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Affine3d;
using Eigen::AngleAxisd;
using Eigen::Translation3d;
using Eigen::Vector3d;

constexpr int kMaxSearches = 12;    // for spots where bodies touch
constexpr int kMaxRounds = 1000;    // for the impulses there
constexpr double kAccuracy = 1e-7;  // m/s

// Bodies are thicker than they look for each other. While only these edges of
// them are in each other, it is still clear in which direction they part. And a
// step is never exact when bodies spin.
constexpr double kMargin = 2e-3;  // m

// How the points of a body move in a step
Affine3d GetWay(const Vector3d& center, const MomentumExchange::Motion& motion,
                double dt) {
  const double angle = motion.spin.norm() * dt;
  Affine3d way = Affine3d::Identity();
  if (angle > 0.0) way = AngleAxisd(angle, motion.spin.normalized());
  return Translation3d(center + dt * motion.speed) * way *
         Translation3d(-center);
}

// Tells how far two solids are apart, or nothing if they are in each other
std::optional<Separation> FindRoom(const ConvexShape& a, const ConvexShape& b,
                                   const Vector3d& from_b_to_a) {
  constexpr double kTooClose = 1e-6;  // m, to tell the direction
  Separation separation;
  if (FindSeparation(a, b, from_b_to_a, &separation) &&
      separation.gap > kTooClose)
    return separation;
  return std::nullopt;
}

// How two solids lie to each other
struct Nearness {
  double room = 0.0;  // between them, negative if they are in each other
  Vector3d normal = Vector3d::UnitZ();  // from b to a
  Vector3d on_a = Vector3d::Zero();     // where a is the closest or deepest
  double level = 0.0;                   // how far b reaches there
};

// `apart` tells how far they are from each other if they are
Nearness FindNearness(const ConvexShape& a, const ConvexShape& b,
                      const std::optional<Separation>& apart) {
  const double radii = a.radius + b.radius;
  if (apart) {
    return {apart->gap - radii, apart->normal, apart->on_a,
            apart->normal.dot(apart->on_a) - apart->gap};
  }

  // The shortest way out is over a side of one of them. The corner of the other
  // one that is the deepest behind that side has to get out there.
  Nearness nearness;
  double depth = std::numeric_limits<double>::infinity();
  for (const ConvexShape* shape : {&b, &a}) {
    for (const auto& face : shape->faces) {
      const Vector3d out = shape == &a ? -face.normal : face.normal;
      const double highest = b.FindHighest(out), lowest = a.FindLowest(out);
      if (highest - lowest >= depth) continue;
      depth = highest - lowest;
      const ConvexShape& other = shape == &a ? b : a;
      const Vector3d corner = *std::min_element(
          other.points.begin(), other.points.end(),
          [&](const Vector3d& one, const Vector3d& another) {
            return face.normal.dot(one) < face.normal.dot(another);
          });
      nearness = {-depth - radii, out,
                  shape == &a ? corner - depth * out : corner, highest};
    }
  }
  return nearness;
}

Vector3d FindOwnTurn(const MomentumExchange::Body& body, const Vector3d& spin,
                     double dt) {
  if (body.mass_inv == 0.0) return Vector3d::Zero();
  return GetOwnTurn(body.inertia_inv.inverse(), body.inertia_inv, spin, dt);
}

// How fast a body can get if all of this energy is in it
double GetMostSpeed(const MomentumExchange::Body& body, double energy) {
  return std::sqrt(2.0 * energy * body.mass_inv) +
         std::sqrt(2.0 * energy * body.inertia_inv.norm()) * body.reach;
}

}  // namespace

std::vector<MomentumExchange::Hit> MomentumExchange::Solve() {
  for (Body& body : bodies_) body.shape.radius += kMargin;
  FindPairs();
  if (pairs_.empty()) return {};
  bodies_.emplace_back();  // stands for everything that holds the others
  eases_.assign(bodies_.size(), kExact);
  Motions free;
  std::vector<Affine3d> free_ways;
  for (const Body& body : bodies_) {
    starts_.push_back(body.start);
    own_turns_.push_back(FindOwnTurn(body, body.start.spin, dt_sec_));
    free.push_back({body.end.speed, body.end.spin - own_turns_.back()});
    free_ways.push_back(body.way);
  }
  for (int search = 0; search < kMaxSearches && FindNewSpots(); ++search) {
    if (search == 0) AddSupports();
    FindGroups(free);
    Motions motions;
    do EaseSpots();
    while (!SolveWithRealWays(free, &motions));
    // As after every contact, those who were pushed go on with the speed that
    // they have at the end
    std::vector<bool> is_pushed(bodies_.size(), false);
    for (const Spot& spot : spots_) {
      if (!spot.impulse.isZero(0.0))
        is_pushed[spot.a] = is_pushed[spot.b] = true;
    }
    for (size_t i = 0; i < bodies_.size(); ++i) {
      Body& body = bodies_[i];
      body.end = {motions[i].speed, motions[i].spin + own_turns_[i]};
      body.way =
          is_pushed[i] ? GetWay(body.center, body.end, dt_sec_) : free_ways[i];
    }
  }
  return GetHits();
}

void MomentumExchange::FindGroups(const Motions& free) {
  groups_.resize(bodies_.size());
  std::iota(groups_.begin(), groups_.end(), size_t{0});
  for (bool is_any_new = true; is_any_new;) {
    is_any_new = false;
    for (const Spot& spot : spots_) {
      size_t &a = groups_[spot.a], &b = groups_[spot.b];
      if (spot.pair < 0 || a == b) continue;
      a = b = std::min(a, b);
      is_any_new = true;
    }
  }

  // Whoever stops all others of a group, or moves them all, needs a push that
  // is about as large as their mass times the highest speed. If it takes much
  // more, there is no room for all of them.
  constexpr double kMuch = 2.0;
  constexpr double kSlow = 1.0;  // m/s, gravity and motors give less in a step
  std::vector<double> masses(bodies_.size(), 0.0);
  std::vector<double> speeds(bodies_.size(), kSlow);
  for (size_t i = 0; i + 1 < bodies_.size(); ++i) {
    const size_t group = groups_[i];
    eases_[group] = std::max(eases_[group], eases_[i]);
    masses[group] += 1.0 / bodies_[i].mass_inv;
    for (const Motion& motion : {starts_[i], free[i]}) {
      const double turning = bodies_[i].reach * motion.spin.norm();
      speeds[group] = std::max(speeds[group], motion.speed.norm() + turning);
    }
  }
  for (const Spot& spot : spots_) {
    double& speed = speeds[groups_[spot.a]];
    speed = std::max(speed, spot.velocity.norm());
  }
  most_pushes_.clear();
  for (size_t i = 0; i < bodies_.size(); ++i) {
    eases_[i] = eases_[groups_[i]];
    most_pushes_.push_back(kMuch * masses[i] * speeds[i]);
  }
}

void MomentumExchange::EaseGroup(size_t group) {
  const bool is_straight =
      std::all_of(spots_.begin(), spots_.end(), [&](const Spot& spot) {
        return groups_[spot.a] != group || spot.turning.isZero(0.0);
      });
  for (size_t i = 0; i < bodies_.size(); ++i)
    if (groups_[i] == group) eases_[i] = is_straight ? kStill : kStraight;
}

void MomentumExchange::EaseSpots() {
  for (Spot& spot : spots_) {
    if (spot.ease == eases_[spot.a]) continue;
    spot.ease = eases_[spot.a];
    spot.impulse.setZero();
    spot.turning.setZero();
    if (spot.ease != kStill) continue;
    spot.goal = std::min(spot.goal, 0.0);
    spot.bounce = spot.goal;
    spot.velocity.setZero();
  }
}

bool MomentumExchange::SolveWithRealWays(const Motions& free,
                                         Motions* motions) {
  constexpr int kMostTries = 10;
  constexpr double kClose = 1e-4;  // m/s
  constexpr double kFar = 1e-2;    // m/s
  for (int i = 1;; ++i) {
    if (!SolveWithBounce(free, motions)) return false;
    std::vector<Affine3d> ways;
    for (size_t j = 0; j < bodies_.size(); ++j) {
      const Body& body = bodies_[j];
      const Motion& motion = (*motions)[j];
      const Vector3d change = motion.spin - free[j].spin;
      own_turns_[j] = FindOwnTurn(body, starts_[j].spin + change, dt_sec_);
      const Motion end{motion.speed, motion.spin + own_turns_[j]};
      ways.push_back(GetWay(body.center, end, dt_sec_));
    }
    std::vector<double> changes(bodies_.size(), 0.0);  // of each group
    for (Spot& spot : spots_) {
      if (spot.ease != kExact) continue;
      const Vector3d place = bodies_[spot.a].center + spot.arm_a;
      const Vector3d way = ways[spot.b].inverse() * (ways[spot.a] * place) -
                           place - dt_sec_ * spot.velocity;
      const Vector3d turning = way / dt_sec_ - GetSpeed(spot, *motions);
      double& change = changes[groups_[spot.a]];
      change = std::max(change, (turning - spot.turning).norm());
      spot.turning = turning;
    }
    const double most_change =
        *std::max_element(changes.begin(), changes.end());
    if (most_change <= kClose) return true;
    if (i < kMostTries) continue;
    if (most_change <= kFar) return true;
    for (size_t group = 0; group < changes.size(); ++group)
      if (changes[group] > kFar) EaseGroup(group);
    return false;
  }
}

bool MomentumExchange::SolveWithBounce(const Motions& free, Motions* motions) {
  *motions = free;
  Motions& stopped = *motions;
  for (const Spot& spot : spots_) Push(spot, spot.impulse, &stopped);
  if (!SolveImpulses(&Spot::goal, &stopped)) return false;
  if (std::none_of(spots_.begin(), spots_.end(),
                   [](const Spot& spot) { return spot.bounce > spot.goal; })) {
    return true;
  }
  std::vector<Vector3d> stops;
  for (const Spot& spot : spots_) stops.push_back(spot.impulse);
  Motions bounced = stopped;
  if (!SolveImpulses(&Spot::bounce, &bounced)) return false;

  // Off-centre hits with friction could win energy. So this takes as much of
  // the bounce as does not. Their own turns never win any.
  const auto wins_energy = [&](double part) {
    double work = 0.0;
    for (size_t i = 0; i < spots_.size(); ++i) {
      const Vector3d impulse =
          (1.0 - part) * stops[i] + part * spots_[i].impulse;
      const Vector3d speed = (1.0 - part) * GetSpeed(spots_[i], stopped) +
                             part * GetSpeed(spots_[i], bounced);
      work += 0.5 * impulse.dot(GetSpeed(spots_[i], free) + speed);
    }
    return work > 0.0;
  };
  double part = 1.0;
  if (wins_energy(1.0)) {
    double low = 0.0;
    for (int i = 0; i < 30; ++i) {
      const double middle = 0.5 * (low + part);
      (wins_energy(middle) ? part : low) = middle;
    }
    part = low;
  }
  for (size_t i = 0; i < spots_.size(); ++i)
    spots_[i].impulse = (1.0 - part) * stops[i] + part * spots_[i].impulse;
  for (size_t i = 0; i < bodies_.size(); ++i) {
    stopped[i].speed += part * (bounced[i].speed - stopped[i].speed);
    stopped[i].spin += part * (bounced[i].spin - stopped[i].spin);
  }
  return true;
}

std::vector<MomentumExchange::Hit> MomentumExchange::GetHits() const {
  std::vector<Hit> hits;
  for (size_t i = 0; i < pairs_.size(); ++i) {
    Hit hit;
    hit.a = pairs_[i].a;
    hit.b = pairs_[i].b;
    hit.impulse = 0.0;
    for (const Spot& spot : spots_) {
      if (spot.pair != static_cast<int>(i) || spot.impulse.isZero(0.0))
        continue;
      hit.push_a.speed += spot.impulse;
      hit.push_a.spin += spot.arm_a.cross(spot.impulse);
      hit.push_b.speed -= spot.impulse;
      hit.push_b.spin -= spot.arm_b.cross(spot.impulse);
      if (spot.impulse.norm() <= hit.impulse) continue;
      hit.impulse = spot.impulse.norm();
      hit.normal = spot.normal;
      hit.place = bodies_[hit.a].center + spot.arm_a;
    }
    if (hit.impulse > 0.0) hits.push_back(hit);
  }
  return hits;
}

double MomentumExchange::FindEnergy(Motion Body::* motion) const {
  double mass = 0.0;
  Vector3d speed(0, 0, 0);
  for (const Body& body : bodies_) {
    mass += 1.0 / body.mass_inv;
    speed += (body.*motion).speed / body.mass_inv;
  }
  speed /= mass;
  double energy = 0.0;
  for (const Body& body : bodies_) {
    const Vector3d& spin = (body.*motion).spin;
    energy +=
        0.5 / body.mass_inv * ((body.*motion).speed - speed).squaredNorm() +
        0.5 * spin.dot(body.inertia_inv.inverse() * spin);
  }
  return energy;
}

void MomentumExchange::FindPairs() {
  // Nobody can get faster than if one of them had all of the energy, seen from
  // their common centre of gravity
  const double energy =
      std::max(FindEnergy(&Body::start), FindEnergy(&Body::end));
  std::vector<double> ranges;
  for (const Body& body : bodies_)
    ranges.push_back(dt_sec_ * GetMostSpeed(body, energy) + kSkin);
  for (size_t a = 0; a < bodies_.size(); ++a) {
    for (size_t b = 0; b < a; ++b) {
      const Body &body_a = bodies_[a], &body_b = bodies_[b];
      Pair pair;
      pair.a = a;
      pair.b = b;
      pair.range = ranges[a] + ranges[b];
      const Vector3d from_b_to_a = body_a.center - body_b.center;
      if (from_b_to_a.norm() > body_a.reach + body_b.reach + pair.range)
        continue;
      pair.separation = FindRoom(body_a.shape, body_b.shape, from_b_to_a);
      const double radii = body_a.shape.radius + body_b.shape.radius;
      if (pair.separation && pair.separation->gap - radii > pair.range)
        continue;
      pairs_.push_back(pair);
    }
  }
}

bool MomentumExchange::FindNewSpots() {
  bool is_any_new = false;
  for (size_t i = 0; i < pairs_.size(); ++i) {
    Pair& pair = pairs_[i];
    const Body &a = bodies_[pair.a], &b = bodies_[pair.b];
    const Affine3d way = b.way.inverse() * a.way;  // as seen from b
    const bool had_contacts = pair.has_contacts;
    std::vector<Contact> found;
    if (pair.separation) {
      // Whoever is fast could be on the other side at the end
      const Vector3d speed = a.start.speed - b.start.speed -
                             b.start.spin.cross(a.center - b.center);
      const ContactFinder finder(a.shape, way, a.center, speed,
                                 a.start.spin - b.start.spin, pair.range,
                                 dt_sec_, false);
      ContactFinder::Hit hit;
      if (finder.FindHit(b.shape, *pair.separation, had_contacts, &hit)) {
        finder.AddContacts(b.shape, hit, &found);
        if (AddSpots(i, found, hit.skin)) {
          is_any_new = true;
          continue;
        }
      }
    }

    // Are they in each other at the end, or do they start like that?
    constexpr double kInIt = 1e-5;  // m
    const bool is_in_it = !pair.separation && !had_contacts;
    ConvexShape shape = a.shape;
    if (!is_in_it) MoveShape(a.shape, way.linear(), way.translation(), &shape);
    const Nearness nearness = FindNearness(
        shape, b.shape, FindRoom(shape, b.shape, way * a.center - b.center));
    if (nearness.room >= -kInIt) continue;
    const Vector3d start =
        is_in_it ? nearness.on_a : way.inverse() * nearness.on_a;
    Contact contact;
    contact.arm = start - a.center;
    contact.normal = nearness.normal;
    contact.gap = nearness.normal.dot(start) - nearness.level - a.shape.radius -
                  b.shape.radius - kSkin;
    if (AddSpots(i, {contact}, kSkin)) is_any_new = true;
  }
  return is_any_new;
}

bool MomentumExchange::AddSpots(size_t pair,
                                const std::vector<Contact>& contacts,
                                double skin) {
  const Body &a = bodies_[pairs_[pair].a], &b = bodies_[pairs_[pair].b];
  bool is_any_new = false;
  for (const Contact& contact : contacts) {
    const bool is_known =
        std::any_of(spots_.begin(), spots_.end(), [&](const Spot& known) {
          return known.pair == static_cast<int>(pair) &&
                 known.normal.dot(contact.normal) > 1.0 - 1e-6 &&
                 (known.arm_a - contact.arm).norm() < 1e-3;
        });
    if (is_known) continue;
    Spot spot;
    spot.pair = static_cast<int>(pair);
    spot.a = pairs_[pair].a;
    spot.b = pairs_[pair].b;
    spot.normal = contact.normal;
    spot.arm_a = contact.arm;
    spot.arm_b = contact.arm + a.center - b.center;
    spot.friction = 0.5 * (a.friction + b.friction);
    SetGoals(contact.gap, contact.gap + skin, &spot);
    AddSpot(spot);
    is_any_new = true;
  }
  pairs_[pair].has_contacts = true;
  return is_any_new;
}

void MomentumExchange::AddSupports() {
  std::vector<bool> has_others(bodies_.size(), false);
  for (const Pair& pair : pairs_)
    has_others[pair.a] = has_others[pair.b] = true;
  for (size_t i = 0; i < bodies_.size(); ++i) {
    if (!has_others[i]) continue;
    for (const Contact& contact : bodies_[i].supports) {
      Spot spot;
      spot.a = i;
      spot.b = bodies_.size() - 1;
      spot.normal = contact.normal;
      spot.arm_a = contact.arm;
      spot.arm_b.setZero();
      spot.velocity = contact.velocity;
      spot.friction = bodies_[i].friction;
      AddSpot(spot);
    }
  }
}

void MomentumExchange::AddSpot(Spot spot) {
  spot.across[0] = spot.normal.unitOrthogonal();
  spot.across[1] = spot.normal.cross(spot.across[0]);
  spot.give[0] = GetResponse(spot, spot.normal);
  spot.give[1] = GetResponse(spot, spot.across[0]);
  spot.give[2] = GetResponse(spot, spot.across[1]);

  // Whoever rests gets the same pushes in every step
  const auto rest =
      std::find_if(rests_.begin(), rests_.end(), [&](const Rest& other) {
        return other.name_a == bodies_[spot.a].name &&
               other.name_b == bodies_[spot.b].name &&
               (other.arm - spot.arm_a).norm() < 0.01 &&
               other.normal.dot(spot.normal) > 0.999;
      });
  if (rest != rests_.end()) {
    spot.impulse = rest->impulse;
    rests_.erase(rest);
  }
  spots_.push_back(spot);
}

std::vector<MomentumExchange::Rest> MomentumExchange::GetRests() const {
  std::vector<Rest> rests;
  for (const Spot& spot : spots_) {
    if (spot.bounce > spot.goal || spot.impulse.isZero(0.0)) continue;
    rests.push_back({bodies_[spot.a].name, bodies_[spot.b].name, spot.arm_a,
                     spot.normal, spot.impulse});
  }
  return rests;
}

void MomentumExchange::SetGoals(double gap, double room, Spot* spot) const {
  // Who comes slowly stops when only the skin is left between them. Who is in
  // the other one goes back a part of the way.
  if (gap > kTouching) {
    spot->goal = -gap / dt_sec_;
  } else if (room < 0.0) {
    constexpr double kPartingSpeed = 0.3;  // m/s
    spot->goal = std::min(-kRecovery * room / dt_sec_, kPartingSpeed);
  }
  spot->bounce = spot->goal;

  // And who comes fast bounces off at once
  const double speed = GetSpeed(*spot, starts_).dot(spot->normal);
  if (speed > -kBounceSpeed) return;
  const double restitution =
      0.5 * (bodies_[spot->a].restitution + bodies_[spot->b].restitution);
  spot->goal = std::max(spot->goal, 0.0);
  spot->bounce = std::max(spot->goal, -restitution * speed);
}

bool MomentumExchange::SolveImpulses(double Spot::* goal, Motions* motions) {
  // Every round over all spots gets closer to the solution. When some bodies
  // stand on others that takes very long, so each round also goes on where the
  // last ones went. This is the method of conjugate gradients in the form of
  // Silcowitz, Niebe and Erleben (2010), doi.org/10.1007/s00371-010-0502-6
  std::vector<Vector3d> ways(spots_.size(), Vector3d::Zero());
  std::vector<Vector3d> before(spots_.size());
  double last_length = std::numeric_limits<double>::infinity();
  for (int round = 0; round < kMaxRounds; ++round) {
    for (size_t i = 0; i < spots_.size(); ++i) before[i] = spots_[i].impulse;
    double most_change = 0.0, length = 0.0;
    for (size_t i = 0; i < spots_.size(); ++i) {
      ImproveImpulse(spots_[i].*goal, &spots_[i], motions);
      const double change = (spots_[i].impulse - before[i]).squaredNorm();
      most_change =
          std::max(most_change, std::sqrt(change) * spots_[i].give[0]);
      length += change;
    }
    for (const Spot& spot : spots_) {
      const size_t group = groups_[spot.a];
      if (spot.ease == kStill || spot.impulse.norm() <= most_pushes_[group])
        continue;
      EaseGroup(group);
      return false;
    }
    if (most_change < kAccuracy || round + 1 == kMaxRounds) break;
    const double part = length / last_length;
    last_length = length;
    for (size_t i = 0; i < spots_.size(); ++i) {
      const Vector3d further = (part > 1.0 ? 0.0 : part) * ways[i];
      ways[i] = further + (spots_[i].impulse - before[i]);
      Push(spots_[i], further, motions);
      spots_[i].impulse += further;
    }
  }
  return true;
}

void MomentumExchange::ImproveImpulse(double goal, Spot* spot,
                                      Motions* motions) const {
  const Vector3d before = spot->impulse;
  const double parting =
      (GetSpeed(*spot, *motions) + spot->turning).dot(spot->normal);
  const double press = std::max(
      0.0, before.dot(spot->normal) + (goal - parting) / spot->give[0]);
  Vector3d change = (press - before.dot(spot->normal)) * spot->normal;
  Push(*spot, change, motions);
  spot->impulse += change;

  // Friction stops them from sliding, but not with more than its share
  const Vector3d speed = GetSpeed(*spot, *motions) + spot->turning;
  Vector3d rub(0, 0, 0);
  for (int i : {0, 1}) {
    const Vector3d& across = spot->across[i];
    rub += (spot->impulse.dot(across) - speed.dot(across) / spot->give[i + 1]) *
           across;
  }
  const double most_rub = spot->friction * press;
  if (rub.norm() > most_rub) rub *= most_rub / rub.norm();
  change = press * spot->normal + rub - spot->impulse;
  Push(*spot, change, motions);
  spot->impulse += change;
}

Vector3d MomentumExchange::GetSpeed(const Spot& spot,
                                    const Motions& motions) const {
  const Motion& a = motions[spot.a];
  const Motion& b = motions[spot.b];
  return a.speed + a.spin.cross(spot.arm_a) - b.speed -
         b.spin.cross(spot.arm_b) - spot.velocity;
}

void MomentumExchange::Push(const Spot& spot, const Vector3d& impulse,
                            Motions* motions) const {
  const size_t a = spot.a, b = spot.b;
  Motion &motion_a = (*motions)[a], &motion_b = (*motions)[b];
  motion_a.speed += bodies_[a].mass_inv * impulse;
  motion_a.spin += bodies_[a].inertia_inv * spot.arm_a.cross(impulse);
  motion_b.speed -= bodies_[b].mass_inv * impulse;
  motion_b.spin -= bodies_[b].inertia_inv * spot.arm_b.cross(impulse);
}

double MomentumExchange::GetResponse(const Spot& spot,
                                     const Vector3d& direction) const {
  const Body& a = bodies_[spot.a];
  const Body& b = bodies_[spot.b];
  const Vector3d turn_a = spot.arm_a.cross(direction);
  const Vector3d turn_b = spot.arm_b.cross(direction);
  return a.mass_inv + turn_a.dot(a.inertia_inv * turn_a) + b.mass_inv +
         turn_b.dot(b.inertia_inv * turn_b);
}

}  // namespace projectairsim
}  // namespace microsoft
