// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_FLOOR_PLAN_HPP_
#define CORE_SIM_SRC_WORLD_FLOOR_PLAN_HPP_

#include <Eigen/Geometry>
#include <utility>
#include <vector>

#include "world_random.hpp"

namespace microsoft {
namespace projectairsim {

// The walls run along the lines of a grid with squares of 5 cm
constexpr double kPlanUnit = 0.05;  // m

// A rectangle of the plan, from south to north and from west to east
using PlanBlock = Eigen::AlignedBox2i;

constexpr int kOutdoors = -1;
constexpr int kCorridor = 0;  // all parts of it together, the rooms follow

struct PlanArea {
  int number;  // kCorridor or that of the room
  PlanBlock block;
};

// A piece of wall between two areas
struct PlanWall {
  bool goes_north;    // or to the east
  int line;           // where it is in the other direction
  int from, to;       // units, where it starts and ends
  int before, after;  // the areas on its south or west side and on the other

  // The same two areas behind its start and behind its end. They tell which
  // other walls it meets there.
  std::pair<int, int> next[2];
};

struct PlanSizes {
  double first_room;  // m, or more if the corridor needs it
  double corridor;  // m, from the middle of one wall to that of the other
  double leg_low, leg_high;  // m, from one turn to the next
  double room_low, room_high;
  double wall_for_door;  // m that every room has at least along the corridor
  int turns;
};

// A floor with a corridor that has turns. It leads from room 1, which has the
// origin in its middle, to room 2. All other rooms are beside it.
class FloorPlan {
 public:
  // Returns false if it has found no room for all of that
  bool Draw(const PlanSizes& sizes, WorldRandom* random);

  const std::vector<PlanArea>& GetAreas() const { return areas_; }
  std::vector<PlanWall> FindWalls() const;
  PlanBlock GetBlock() const;  // around all areas

 private:
  bool AddLeg(const PlanSizes& sizes, const Eigen::Vector2i& start, int heading,
              int turns_left, WorldRandom* random);
  void AddRooms(const PlanSizes& sizes, const PlanArea& leg, int heading,
                WorldRandom* random);
  bool IsFree(const PlanBlock& block) const;
  // Also without walls that are close to each other, but not the same
  bool IsFreeForRoom(const PlanBlock& block) const;

  std::vector<PlanArea> areas_;
  std::vector<int> headings_;  // of the legs
  int tries_left_ = 0;
  int rooms_ = 0;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_FLOOR_PLAN_HPP_
