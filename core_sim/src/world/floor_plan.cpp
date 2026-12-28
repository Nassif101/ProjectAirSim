// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "floor_plan.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector2i;

// The headings are 0 for north, 1 for east, 2 for south and 3 for west
Vector2i GetWay(int heading) {
  const Vector2i ways[] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
  return ways[heading % 4];
}

int ToUnits(double meters) {
  return static_cast<int>(std::lround(meters / kPlanUnit));
}

int Pick(double low, double high, WorldRandom* random) {
  return 2 * (ToUnits(random->Get(low, high)) / 2);
}

// A rectangle that starts at the middle of its first side
PlanBlock MakeBlock(const Vector2i& start, int heading, int length, int width) {
  const Vector2i along = GetWay(heading), aside = GetWay(heading + 1);
  const Vector2i left = start - width / 2 * aside;
  PlanBlock block(left);
  block.extend(left + width * aside + length * along);
  return block;
}

PlanBlock Widen(const PlanBlock& block, int by) {
  return PlanBlock(block.min() - Vector2i::Constant(by),
                   block.max() + Vector2i::Constant(by));
}

// Do they share more than an edge?
bool DoOverlap(const PlanBlock& a, const PlanBlock& b) {
  return (a.min().array() < b.max().array()).all() &&
         (b.min().array() < a.max().array()).all();
}

// The sizes of a room in the order in which they are tried: first the wanted
// one, then larger ones, with which it may get to another wall close by, and
// then smaller ones
std::vector<int> GetSizes(int wanted, int lowest, int highest) {
  std::vector<int> sizes;
  for (int size = std::min(wanted, highest); size <= highest; ++size)
    sizes.push_back(size);
  for (int size = std::min(wanted, highest) - 1; size >= lowest; --size)
    sizes.push_back(size);
  return sizes;
}

// Two rooms are at least so far apart, if they have no wall together
constexpr double kNarrowest = 1.0;  // m

constexpr double kBesideCorridor = 0.3;  // m, see IsFreeForRoom

}  // namespace

bool FloorPlan::IsFree(const PlanBlock& block) const {
  return std::none_of(areas_.begin(), areas_.end(), [&](const PlanArea& area) {
    return DoOverlap(area.block, block);
  });
}

bool FloorPlan::IsFreeForRoom(const PlanBlock& block) const {
  const int narrowest = ToUnits(kNarrowest), next = ToUnits(0.3);
  return std::none_of(areas_.begin(), areas_.end(), [&](const PlanArea& area) {
    const PlanBlock& other = area.block;
    const int distance = std::max((other.min() - block.max()).maxCoeff(),
                                  (block.min() - other.max()).maxCoeff());
    if (distance != 0) return distance < narrowest;
    // Where they meet, their other walls either go on in one line or are
    // clearly beside each other
    for (int a = 0; a < 4; ++a) {
      for (int b = 0; b < 4; ++b) {
        const auto type = [](int i) {
          return static_cast<PlanBlock::CornerType>(i);
        };
        const int apart = (block.corner(type(a)) - other.corner(type(b)))
                              .cwiseAbs()
                              .maxCoeff();
        if (apart != 0 && apart < next) return true;
      }
    }
    return false;
  });
}

bool FloorPlan::Draw(const PlanSizes& sizes, WorldRandom* random) {
  // The rooms at both ends are wider than the corridor, so that they have a
  // wall on both sides of it
  const int least = ToUnits(sizes.corridor) + 2 * ToUnits(kBesideCorridor);
  const int half = (std::max(ToUnits(sizes.first_room), least) + 1) / 2;
  areas_ = {{1, PlanBlock(Vector2i(-half, -half), Vector2i(half, half))}};
  headings_.clear();
  tries_left_ = 3000;
  rooms_ = 2;
  if (!AddLeg(sizes, Vector2i(half, 0), 0, sizes.turns, random)) return false;

  const std::vector<PlanArea> fixed = areas_;
  int leg = 0;
  for (const PlanArea& area : fixed)
    if (area.number == kCorridor)
      AddRooms(sizes, area, headings_[leg++], random);
  return true;
}

bool FloorPlan::AddLeg(const PlanSizes& sizes, const Vector2i& start,
                       int heading, int turns_left, WorldRandom* random) {
  constexpr double kRoomBetween = 3.0;  // m, so rooms fit between two legs
  constexpr double kFarthest = 45.0;    // m from the start
  const int width = ToUnits(sizes.corridor);
  const Vector2i along = GetWay(heading);
  for (int i = 0; i < 6; ++i) {
    if (--tries_left_ < 0) return false;
    const int length = Pick(sizes.leg_low, sizes.leg_high, random);
    const PlanBlock leg = MakeBlock(start, heading, length, width);
    const PlanBlock around = Widen(leg, ToUnits(kRoomBetween));
    // The last area is the one from which it comes
    const bool is_free = std::none_of(areas_.begin(), areas_.end() - 1,
                                      [&](const PlanArea& area) {
                                        return DoOverlap(area.block, around);
                                      }) &&
                         IsFree(leg);
    if (!is_free || leg.min().cwiseAbs().maxCoeff() > ToUnits(kFarthest) ||
        leg.max().cwiseAbs().maxCoeff() > ToUnits(kFarthest)) {
      continue;
    }
    areas_.push_back({kCorridor, leg});
    headings_.push_back(heading);

    if (turns_left == 0) {
      // As far to one side as to the other
      const double least = sizes.corridor + 2.0 * kBesideCorridor;
      const int size =
          Pick(std::max(4.0, least), std::max(5.0, least + 0.5), random) +
          width % 2;
      const PlanBlock room =
          MakeBlock(start + length * along, heading, size, size);
      if (IsFreeForRoom(room)) {
        areas_.push_back({2, room});
        return true;
      }
    } else {
      const int first = random->IsTrue(0.5) ? 1 : 3;
      for (int turn : {first, 4 - first}) {
        const int next = (heading + turn) % 4;
        // From the middle of the last square of this leg to its side. An odd
        // width has no middle.
        const int less = width / 2, more = width - less;
        const Vector2i corner =
            start + (length - (turn == 1 ? less : more)) * along;
        const int aside = turn == 1 ? more : less;
        if (AddLeg(sizes, corner + aside * GetWay(next), next, turns_left - 1,
                   random)) {
          return true;
        }
      }
    }
    areas_.pop_back();
    headings_.pop_back();
  }
  return false;
}

void FloorPlan::AddRooms(const PlanSizes& sizes, const PlanArea& leg,
                         int heading, WorldRandom* random) {
  const int least_depth = ToUnits(2.4), more = ToUnits(kNarrowest);
  const int least_width =
      std::max(least_depth,
               static_cast<int>(std::ceil(sizes.wall_for_door / kPlanUnit)));
  const Vector2i size = leg.block.sizes();
  const Vector2i along = GetWay(heading);
  const int length = std::abs(size.dot(along));
  for (int side : {1, 3}) {
    const Vector2i out = GetWay(heading + side);
    // The corner of this side that comes first
    const auto get_first = [&](int axis) {
      const bool is_high = out[axis] != 0 ? out[axis] > 0 : along[axis] < 0;
      return is_high ? leg.block.max()[axis] : leg.block.min()[axis];
    };
    const Vector2i first(get_first(0), get_first(1));
    int place = 0;
    while (place + least_width <= length) {
      const int wanted_width =
          std::max(least_width, Pick(sizes.room_low, sizes.room_high, random));
      const int wanted_depth = Pick(sizes.room_low, sizes.room_high, random);
      const std::vector<int> depths =
          GetSizes(wanted_depth, least_depth, wanted_depth + more);
      bool is_done = false;
      for (int width :
           GetSizes(wanted_width, least_width,
                    std::min(wanted_width + more, length - place))) {
        for (int depth : depths) {
          PlanBlock room(first + place * along);
          room.extend(Vector2i(first + (place + width) * along + depth * out));
          if (!IsFreeForRoom(room)) continue;
          areas_.push_back({++rooms_, room});
          place += width;
          is_done = true;
          break;
        }
        if (is_done) break;
      }
      if (!is_done) place += ToUnits(0.4);
    }
  }
}

PlanBlock FloorPlan::GetBlock() const {
  PlanBlock block;
  for (const PlanArea& area : areas_) block.extend(area.block);
  return block;
}

std::vector<PlanWall> FloorPlan::FindWalls() const {
  // Which area each square belongs to, with some outdoors around everything
  const PlanBlock all = Widen(GetBlock(), 1);
  const Vector2i size = all.sizes();
  std::vector<int> squares(static_cast<size_t>(size.x()) * size.y(), kOutdoors);
  const auto at = [&](int north, int east) -> int& {
    return squares[static_cast<size_t>(north) * size.y() + east];
  };
  for (const PlanArea& area : areas_) {
    const Vector2i low = area.block.min() - all.min();
    const Vector2i high = area.block.max() - all.min();
    for (int north = low.x(); north < high.x(); ++north)
      for (int east = low.y(); east < high.y(); ++east)
        at(north, east) = area.number;
  }

  std::vector<PlanWall> walls;
  for (bool goes_north : {false, true}) {
    const int lines = goes_north ? size.y() : size.x();
    const int length = goes_north ? size.x() : size.y();
    const Vector2i origin = all.min();
    for (int line = 1; line < lines; ++line) {
      const auto get_areas = [&](int place) {
        return goes_north
                   ? std::make_pair(at(place, line - 1), at(place, line))
                   : std::make_pair(at(line - 1, place), at(line, place));
      };
      int from = 0;
      while (from < length) {
        const auto areas = get_areas(from);
        int to = from + 1;
        while (to < length && get_areas(to) == areas) ++to;
        if (areas.first != areas.second) {
          const int across = goes_north ? origin.y() : origin.x();
          const int along = goes_north ? origin.x() : origin.y();
          walls.push_back({goes_north,
                           across + line,
                           along + from,
                           along + to,
                           areas.first,
                           areas.second,
                           {get_areas(from - 1), get_areas(to)}});
        }
        from = to;
      }
    }
  }
  return walls;
}

}  // namespace projectairsim
}  // namespace microsoft
