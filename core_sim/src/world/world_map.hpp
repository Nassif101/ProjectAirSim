// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_WORLD_MAP_HPP_
#define CORE_SIM_SRC_WORLD_WORLD_MAP_HPP_

#include <vector>

#include "core_sim/world/generated_world.hpp"

namespace microsoft {
namespace projectairsim {

// m, from a place to the straight line between two others
double GetDistanceToLine(const Eigen::Vector2d& a, const Eigen::Vector2d& b,
                         const Eigen::Vector2d& place);

// A map from above of what is in the way of somebody who flies at the same
// height over the ground all the time. It knows only what stays where it is.
class WorldMap {
 public:
  // Looks at everything between two heights over the ground. The places that it
  // compares are `step` m apart, and beyond `farthest` m it measures nothing.
  WorldMap(const GeneratedWorld& world, double lowest, double highest,
           double step, double farthest);

  double GetStep() const { return step_; }

  // How far it is from there to the next obstacle, 0 in one, in m
  double GetRoom(const Eigen::Vector2d& place) const;

  // Finds a short way that keeps away from obstacles where it can. There is
  // none if the result is empty. `narrowest` is the narrowest gap on the widest
  // of all ways, which is not always this one. If two ways differ by less than
  // `step`, it can take the wrong one.
  std::vector<Eigen::Vector2d> FindWay(const Eigen::Vector2d& from,
                                       const Eigen::Vector2d& to,
                                       double* narrowest) const;

  // The same for somebody who needs this much room on each side. It takes the
  // first way that is wide enough.
  std::vector<Eigen::Vector2d> FindShortWay(const Eigen::Vector2d& from,
                                            const Eigen::Vector2d& to,
                                            double least_room) const;

  // Somebody who needs this much room on each side gets from one place to
  // another if the numbers of their nodes here are the same. It is -1 where
  // there is not enough room.
  std::vector<int> FindRegions(double least_room) const;

  // The number of the closest node
  int GetNode(const Eigen::Vector2d& place) const;

  // Is the whole straight line at least this far from everything?
  bool IsFree(const Eigen::Vector2d& from, const Eigen::Vector2d& to,
              double room) const;

  // How far something of this size gets on average if it starts anywhere and
  // goes straight on in any direction. Only places that somebody can reach from
  // `start` count, so for a house those outside of it do not.
  double GetFreeDistance(double size, const Eigen::Vector2d& start) const;

 private:
  // What a solid looks like at that height: a flat shape without dents
  struct Outline {
    std::vector<Eigen::Vector2d> corners;
    double radius;
    Eigen::AlignedBox2d box;  // around it
  };

  void AddOutline(Outline outline);
  static double GetDistance(const Outline& outline,
                            const Eigen::Vector2d& place);
  // The width of the gap in which this place is, if it is in one
  double MeasureGap(const Eigen::Vector2d& place) const;

  // Calls visit(neighbor, distance) for the up to 8 nodes around this one
  template <typename Visit>
  void ForNeighbors(int node, Visit&& visit) const;

  // Like GetRoom, but exactly there and not at the closest node
  double MeasureRoom(const Eigen::Vector2d& place) const;
  // The place up to one step away that is the farthest from everything
  Eigen::Vector2d MoveToMiddle(const Eigen::Vector2d& place) const;

  Eigen::Vector2d GetPlace(int node) const;

  Eigen::AlignedBox2d area_;
  double step_, farthest_;
  int rows_, columns_;
  std::vector<float> rooms_;  // of all nodes
  std::vector<Outline> outlines_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_WORLD_MAP_HPP_
