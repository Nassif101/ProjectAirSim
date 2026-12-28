// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_MOMENTUM_EXCHANGE_HPP_
#define PHYSICS_INCLUDE_MOMENTUM_EXCHANGE_HPP_

#include <Eigen/Geometry>
#include <optional>
#include <vector>

#include "contact_solver.hpp"
#include "convex_shape.hpp"
#include "core_sim/clock.hpp"

namespace microsoft {
namespace projectairsim {

// Bodies that may hit each other during a step. Together they keep their
// momentum, apart from what goes into the ground that holds some of them. And
// they never win energy.
class MomentumExchange {
 public:
  struct Motion {
    Eigen::Vector3d speed = Eigen::Vector3d::Zero();
    Eigen::Vector3d spin = Eigen::Vector3d::Zero();  // as seen in the world
  };

  struct Body {
    int name = -1;       // to know it again in the next step
    ConvexShape shape;   // where it is at the start of the step
    double reach = 0.0;  // of the shape from its centre of gravity
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    double mass_inv = 0.0;
    Eigen::Matrix3d inertia_inv = Eigen::Matrix3d::Zero();  // in the world
    double restitution = 0.0;
    double friction = 0.0;
    // Where something holds it that nobody can push, like the ground
    std::vector<Contact> supports;
    Motion start;
    // The end of the step, and how its points get there. Without the others
    // when it is added.
    Motion end;
    Eigen::Affine3d way = Eigen::Affine3d::Identity();
  };

  // What two bodies did to each other
  struct Hit {
    size_t a, b;
    Eigen::Vector3d place;   // where they pushed the hardest
    Eigen::Vector3d normal;  // from b to a
    double impulse;          // N s, there
    Motion push_a, push_b;   // N s and N m s, around their centres of gravity
  };

  // Pushes that hold a body in its place. The next step begins with them, so it
  // does not take long to find them again.
  struct Rest {
    int name_a, name_b;
    Eigen::Vector3d arm, normal, impulse;
  };

  explicit MomentumExchange(TimeSec dt_sec, std::vector<Rest> rests = {})
      : dt_sec_(dt_sec), rests_(std::move(rests)) {}

  void Add(const Body& body) { bodies_.push_back(body); }

  // Changes the ends of all who meet, so that none of them gets into another.
  // Those who are in each other already part slowly.
  std::vector<Hit> Solve();

  const Body& GetBody(size_t i) const { return bodies_[i]; }

  // Is there no room for it and the others because something that nobody can
  // push goes on into them? Then they do not make way for it, and it goes
  // through them.
  bool IsSqueezed(size_t i) const {
    return i < eases_.size() && eases_[i] == kStill;
  }
  std::vector<Rest> GetRests() const;

 private:
  struct Pair {
    size_t a, b;
    std::optional<Separation> separation;  // if they are apart
    double range;  // how far their points can move towards each other
    bool has_contacts = false;
  };

  // Not all goals can be reached together. What makes them easier, each one
  // includes those before it:
  enum Ease {
    kExact,     // nothing
    kStraight,  // points that turn go on straight ahead
    kStill      // nobody bounces, and whatever pushes stands still
  };

  // Where two bodies touch, or one of them and what holds it
  struct Spot {
    int pair = -1;  // -1 for what holds a body
    size_t a, b;
    Eigen::Vector3d normal;        // from b to a
    Eigen::Vector3d across[2];     // the other directions
    Eigen::Vector3d arm_a, arm_b;  // from their centres of gravity
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // of what holds a
    // How much faster it really gets there, because both turn during the step
    Eigen::Vector3d turning = Eigen::Vector3d::Zero();
    double goal = 0.0;    // how fast they have to part, in m/s
    double bounce = 0.0;  // the same with a bounce
    Ease ease = kExact;   // what is in these goals already
    double friction;
    double give[3];  // the change of their speed there by 1 N s, in the
                     // direction of the normal and across
    Eigen::Vector3d impulse = Eigen::Vector3d::Zero();  // on a
  };
  using Motions = std::vector<Motion>;

  // Of all together, without what they have because all go the same way
  double FindEnergy(Motion Body::* motion) const;

  void FindPairs();

  // Looks where bodies would get into each other. Returns false if the known
  // spots prevent that everywhere.
  bool FindNewSpots();
  bool AddSpots(size_t pair, const std::vector<Contact>& contacts, double skin);
  void AddSupports();
  void AddSpot(Spot spot);

  // `gap` is how far they may still come closer, and `room` what is between
  // them
  void SetGoals(double gap, double room, Spot* spot) const;

  // A group are bodies that touch each other, directly or over others
  void FindGroups(const Motions& free);
  void EaseGroup(size_t group);
  void EaseSpots();

  // The ends of all without their own turns, which change with their spins.
  // `free` is the same without impulses. This looks where the points where they
  // touch really get to. Returns false if it has made the goals of a group
  // easier because they cannot be reached. Then it has to begin again.
  bool SolveWithRealWays(const Motions& free, Motions* motions);

  // Changes the impulses until all part as fast as they have to. `motions` are
  // those with the impulses. Returns false like above.
  bool SolveImpulses(double Spot::* goal, Motions* motions);
  void ImproveImpulse(double goal, Spot* spot, Motions* motions) const;

  // The same with as much of the bounce as there is energy for
  bool SolveWithBounce(const Motions& free, Motions* motions);

  std::vector<Hit> GetHits() const;

  // How fast a goes there, as seen from b
  Eigen::Vector3d GetSpeed(const Spot& spot, const Motions& motions) const;
  void Push(const Spot& spot, const Eigen::Vector3d& impulse,
            Motions* motions) const;
  double GetResponse(const Spot& spot, const Eigen::Vector3d& direction) const;

  TimeSec dt_sec_;
  std::vector<Rest> rests_;
  std::vector<Body> bodies_;
  std::vector<Pair> pairs_;
  std::vector<Spot> spots_;
  // For each body: the number of the first one in its group, and what is easier
  // for this group
  std::vector<size_t> groups_;
  std::vector<Ease> eases_;
  std::vector<double> most_pushes_;  // N s, in each group
  Motions starts_;
  std::vector<Eigen::Vector3d> own_turns_;  // see GetOwnTurn()
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_MOMENTUM_EXCHANGE_HPP_
