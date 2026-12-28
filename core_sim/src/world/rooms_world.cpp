// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "core_sim/error.hpp"
#include "core_sim/math_utils.hpp"
#include "floor_plan.hpp"
#include "furniture_models.hpp"
#include "model_builder.hpp"
#include "world_filler.hpp"
#include "world_ground.hpp"
#include "world_random.hpp"
#include "world_traffic.hpp"
#include "world_types.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox2d;
using Eigen::Vector2d;
using Eigen::Vector3d;

constexpr double kThickness = 0.15;     // m, of the walls
constexpr double kBricks = 0.02;        // m, on their side to the outdoors
constexpr double kCeiling = 2.8;        // m over the floor
constexpr double kDoorHeight = 2.1;     // m
constexpr double kFlightHeight = 1.25;  // m, over tables and below doors
constexpr double kLargestPiece = 0.7;   // m, of walls, floors and ceilings

// A hole in a wall, in m
struct Opening {
  double from, to;   // along the wall
  double low, high;  // over the floor
  bool is_door;
};

struct Wall {
  PlanWall plan;
  std::vector<Opening> openings;

  double GetLength() const { return kPlanUnit * (plan.to - plan.from); }
  bool IsBetween(int a, int b) const {
    return (plan.before == a && plan.after == b) ||
           (plan.before == b && plan.after == a);
  }
  // A place along the wall, and this far to the north or east of its middle
  Vector2d GetPlace(double along, double beside) const {
    const double line = kPlanUnit * plan.line + beside;
    const double place = kPlanUnit * plan.from + along;
    return plan.goes_north ? Vector2d(place, line) : Vector2d(line, place);
  }
};

AlignedBox2d ToBox(const PlanBlock& block) {
  return AlignedBox2d(kPlanUnit * block.min().cast<double>(),
                      kPlanUnit * block.max().cast<double>());
}

// How much longer than on the plan a wall is at its start or its end, so that
// it meets the other walls there without a gap and without being in the same
// place. Where only two walls meet, the one to the north fills the corner.
double GetMoreAtEnd(const PlanWall& plan, const std::pair<int, int>& next) {
  constexpr double kHalf = 0.5 * kThickness;
  const bool goes_on = next.first != next.second;
  const bool is_open_before = plan.before == next.first;
  const bool is_open_after = plan.after == next.second;
  if (goes_on) {
    const bool is_crossing = !is_open_before && !is_open_after;
    return is_crossing && !plan.goes_north ? -kHalf : 0.0;
  }
  const bool is_corner = is_open_before || is_open_after;
  return is_corner && plan.goes_north ? kHalf : -kHalf;
}

// The same for the bricks on its side to the outdoors
double GetMoreBricksAtEnd(const PlanWall& plan,
                          const std::pair<int, int>& next) {
  constexpr double kHalf = 0.5 * kThickness;
  const bool is_before = plan.before == kOutdoors;
  const int outside = is_before ? next.first : next.second;
  const int inside = is_before ? next.second : next.first;
  // In a corner that is open to the outdoors, there are bricks on both walls
  if (outside != kOutdoors) return plan.goes_north ? -kHalf - kBricks : -kHalf;
  if (inside != kOutdoors) return 0.0;
  return plan.goes_north ? kHalf + kBricks : kHalf;
}

// Adds a layer of a wall without its openings, between two distances to the
// middle of the wall
void AddLayer(const Wall& wall, double begin, double end,
              double (*get_more)(const PlanWall&, const std::pair<int, int>&),
              const std::string& material, bool is_solid,
              ModelBuilder* builder) {
  const auto add = [&](double from, double to, double low, double high) {
    if (to - from < 1e-6 || high - low < 1e-6) return;
    const Vector2d a = wall.GetPlace(from, begin), b = wall.GetPlace(to, end);
    const Vector2d size = (b - a).cwiseAbs(), middle = 0.5 * (a + b);
    const Vector3d center(middle.x(), middle.y(), -0.5 * (low + high));
    const Vector3d box(size.x(), size.y(), high - low);
    if (is_solid) {
      builder->AddBox(center, box, material);
    } else {
      builder->AddThinBox(center, box, material);
    }
  };
  double place = -get_more(wall.plan, wall.plan.next[0]);
  for (const Opening& opening : wall.openings) {
    add(place, opening.from, 0.0, kCeiling);
    add(opening.from, opening.to, 0.0, opening.low);
    add(opening.from, opening.to, opening.high, kCeiling);
    place = opening.to;
  }
  add(place, wall.GetLength() + get_more(wall.plan, wall.plan.next[1]), 0.0,
      kCeiling);
}

WorldModel MakeWall(const Wall& wall) {
  constexpr double kHalf = 0.5 * kThickness;
  ModelBuilder builder("Brickwall");
  builder.SetLargestPiece(kLargestPiece);
  AddLayer(wall, -kHalf, kHalf, GetMoreAtEnd, "plaster", true, &builder);
  builder.SetLargestPiece(kCeiling);
  if (wall.plan.before == kOutdoors || wall.plan.after == kOutdoors) {
    const double side = wall.plan.before == kOutdoors ? -1.0 : 1.0;
    AddLayer(wall, side * kHalf, side * (kHalf + kBricks), GetMoreBricksAtEnd,
             "brick", false, &builder);
  }

  // Frames around the openings, where no bricks are
  constexpr double kWide = 0.07, kThick = 0.014;  // m
  for (const Opening& opening : wall.openings) {
    for (double side : {-1.0, 1.0}) {
      if ((side < 0.0 ? wall.plan.before : wall.plan.after) == kOutdoors)
        continue;
      const auto add = [&](double from, double to, double low, double high) {
        const Vector2d a = wall.GetPlace(from, side * kHalf);
        const Vector2d b = wall.GetPlace(to, side * (kHalf + kThick));
        const Vector2d size = (b - a).cwiseAbs(), middle = 0.5 * (a + b);
        builder.AddThinBox(
            Vector3d(middle.x(), middle.y(), -0.5 * (low + high)),
            Vector3d(size.x(), size.y(), high - low), "wood_white");
      };
      const double low = opening.is_door ? 0.0 : opening.low - kWide;
      add(opening.from - kWide, opening.from, low, opening.high);
      add(opening.to, opening.to + kWide, low, opening.high);
      add(opening.from - kWide, opening.to + kWide, opening.high,
          opening.high + kWide);
      if (!opening.is_door)
        add(opening.from, opening.to, opening.low - kWide, opening.low);
    }
  }
  return builder.Take();
}

WorldModel MakeWindow(const Wall& wall, const Opening& opening) {
  ModelBuilder builder("Window");
  const auto add = [&](double from, double to, double low, double high,
                       double thick, const std::string& material) {
    const Vector2d a = wall.GetPlace(from, -0.5 * thick);
    const Vector2d b = wall.GetPlace(to, 0.5 * thick);
    const Vector2d size = b - a, middle = 0.5 * (a + b);
    builder.AddBox(Vector3d(middle.x(), middle.y(), -0.5 * (low + high)),
                   Vector3d(size.x(), size.y(), high - low), material);
  };
  constexpr double kBar = 0.05;  // m
  const double middle = 0.5 * (opening.from + opening.to);
  constexpr double kIn = 0.5 * kBar;  // m, how far the glass is in the bars
  add(opening.from + kIn, opening.to - kIn, opening.low + kIn,
      opening.high - kIn, 0.012, "glass");
  add(opening.from, opening.to, opening.low, opening.low + kBar, 0.06,
      "wood_white");
  add(opening.from, opening.to, opening.high - kBar, opening.high, 0.06,
      "wood_white");
  for (double start : {opening.from, middle - 0.5 * kBar, opening.to - kBar}) {
    add(start, start + kBar, opening.low + kBar, opening.high - kBar, 0.06,
        "wood_white");
  }
  return builder.Take();
}

// A floor or a ceiling
WorldModel MakeSlab(const std::string& name, const AlignedBox2d& box,
                    double low, double high, const std::string& material) {
  ModelBuilder builder(name);
  builder.SetLargestPiece(kLargestPiece);
  builder.AddBox(
      Vector3d(box.center().x(), box.center().y(), -0.5 * (low + high)),
      Vector3d(box.sizes().x(), box.sizes().y(), high - low), material);
  return builder.Take();
}

// Puts furniture along the walls and keeps the ways free
class Furnisher {
 public:
  Furnisher(uint64_t seed, const std::vector<Wall>& walls, WorldFiller* filler)
      : walls_(walls), filler_(filler) {
    const auto add = [&](const std::string& name, int count,
                         Furniture (*make)(WorldRandom*)) {
      for (int i = 0; i < count; ++i) {
        WorldRandom random(seed, name + " " + std::to_string(i));
        const Furniture furniture = make(&random);
        pool_[name].push_back(
            {filler_->AddModel(furniture.model), furniture.size});
      }
    };
    add("table", 2, MakeTable);
    add("chair", 2, MakeChair);
    add("desk", 2, MakeDesk);
    add("shelf", 3, MakeShelf);
    add("sofa", 2, MakeSofa);
    add("cabinet", 3, MakeCabinet);
    add("plant", 3, MakePlant);
    add("boxes", 4, MakeBoxes);
    add("bin", 2, MakeBin);
  }

  void KeepFree(const AlignedBox2d& box) { taken_.push_back(box); }

  // Somewhere at a wall of this room. In front of it, `more` m are left free,
  // and other things keep `beside` m away from its sides. Returns false if
  // there is no space for it.
  bool PutAtWall(const std::string& name, const AlignedBox2d& room, double more,
                 double beside, WorldRandom* random) {
    const Item& item = Pick(name, random);
    const Vector2d size = item.size + Vector2d(more, 0.0);
    for (int i = 0; i < 25; ++i) {
      const int side = random->GetInt(0, 3);
      const double part = random->Get(0.0, 1.0);
      AlignedBox2d box;
      if (!FindPlaceAtWall(room, side, part, size, &box) || !IsFree(box) ||
          !HasWallBehind(box, side)) {
        continue;
      }
      Put(name, item, box, side, more, random);
      Vector2d wider = Vector2d::Zero();
      wider[1 - side % 2] = beside;
      taken_.emplace_back(box.min() - wider, box.max() + wider);
      return true;
    }
    return false;
  }

  // A table in the middle of a room, with chairs around it
  void PutTable(const AlignedBox2d& room, WorldRandom* random) {
    const Item& table = Pick("table", random);
    constexpr double kChairs = 0.6;  // m on the long sides
    const Vector2d half = 0.5 * table.size + Vector2d(kChairs, 0.1);
    const bool is_turned = random->IsTrue(0.5);
    const Vector2d reach = is_turned ? Vector2d(half.y(), half.x()) : half;
    const AlignedBox2d box(room.center() - reach, room.center() + reach);
    if (!IsFree(box) ||
        (reach.array() + 0.5 > 0.5 * room.sizes().array()).any()) {
      return;
    }
    taken_.push_back(box);
    const double heading = is_turned ? 0.5 * M_PI : 0.0;
    const Eigen::Rotation2Dd turn(heading);
    PutOnFloor(table.model, room.center(), heading);
    for (double side : {-1.0, 1.0}) {
      const int count = table.size.y() > 1.6 ? 2 : 1;
      for (int i = 0; i < count; ++i) {
        const Item& chair = Pick("chair", random);
        const double along =
            (count == 1 ? 0.0 : (i - 0.5) * 0.7) + random->Get(-0.05, 0.05);
        const Vector2d place(
            side * (0.5 * table.size.x() + random->Get(0.12, 0.3)), along);
        // Its back is away from the table
        PutOnFloor(
            chair.model, room.center() + turn * place,
            heading + (side > 0.0 ? M_PI : 0.0) + random->Get(-0.15, 0.15));
      }
    }
  }

 private:
  struct Item {
    int model;
    Vector2d size;
  };

  const Item& Pick(const std::string& name, WorldRandom* random) {
    const auto& items = pool_.at(name);
    return items[random->GetInt(0, static_cast<int>(items.size()) - 1)];
  }

  bool IsFree(const AlignedBox2d& box) const {
    return std::none_of(
        taken_.begin(), taken_.end(),
        [&](const AlignedBox2d& taken) { return taken.intersects(box); });
  }

  // Where two parts of the corridor meet, there is no wall between them
  bool HasWallBehind(const AlignedBox2d& box, int side) const {
    constexpr double kReach = kThickness;  // m, from the back to the middle
    const int across = side % 2, along = 1 - across;
    for (const double part : {0.0, 0.5, 1.0}) {
      Vector2d place;
      place[along] = box.min()[along] + part * box.sizes()[along];
      place[across] = side < 2 ? box.min()[across] : box.max()[across];
      const bool is_there =
          std::any_of(walls_.begin(), walls_.end(), [&](const Wall& wall) {
            AlignedBox2d middle(wall.GetPlace(0.0, 0.0));
            middle.extend(wall.GetPlace(wall.GetLength(), 0.0));
            return middle.sizes()[along] > middle.sizes()[across] &&
                   middle.exteriorDistance(place) < kReach;
          });
      if (!is_there) return false;
    }
    return true;
  }

  // The sides are 0 for the south, 1 for the west, 2 for the north and 3 for
  // the east. The size is from back to front and from side to side.
  static bool FindPlaceAtWall(const AlignedBox2d& room, int side, double part,
                              const Vector2d& size, AlignedBox2d* box) {
    constexpr double kGap = 0.5 * kThickness + 0.03;  // m, to the wall
    const int across = side % 2, along = 1 - across;
    const double low = room.min()[along] + kGap + 0.5 * size.y();
    const double high = room.max()[along] - kGap - 0.5 * size.y();
    if (high < low) return false;
    Vector2d place;
    place[along] = low + part * (high - low);
    place[across] = side < 2 ? room.min()[across] + kGap + 0.5 * size.x()
                             : room.max()[across] - kGap - 0.5 * size.x();
    Vector2d half;
    half[along] = 0.5 * size.y();
    half[across] = 0.5 * size.x();
    *box = AlignedBox2d(place - half, place + half);
    return true;
  }

  void Put(const std::string& name, const Item& item, const AlignedBox2d& box,
           int side, double more, WorldRandom* random) {
    const double heading = 0.5 * M_PI * side;
    const Vector2d front = GetHeading(heading).head<2>();
    const Vector2d place = box.center() - 0.5 * more * front;
    PutOnFloor(item.model, place, heading);
    if (name != "desk") return;
    const Item& chair = Pick("chair", random);
    const double away = 0.5 * item.size.x() + random->Get(0.1, 0.25);
    PutOnFloor(chair.model, place + away * front,
               heading + M_PI + random->Get(-0.4, 0.4));
  }

  void PutOnFloor(int model, const Vector2d& place, double heading) {
    filler_->Add(model, Vector3d(place.x(), place.y(), 0.0), heading);
  }

  const std::vector<Wall>& walls_;
  WorldFiller* filler_;
  std::map<std::string, std::vector<Item>> pool_;
  std::vector<AlignedBox2d> taken_;
};

// What stands in a room, the most important things first
struct RoomUse {
  const char* floor;
  bool has_table;
  std::vector<std::string> furniture;
};

RoomUse PickUse(WorldRandom* random) {
  const RoomUse uses[] = {
      {"carpet", false, {"desk", "shelf", "cabinet", "plant", "bin", "desk"}},
      {"wood_floor", true, {"cabinet", "plant", "shelf", "bin", "chair"}},
      {"wood_floor", false, {"sofa", "shelf", "plant", "cabinet", "sofa"}},
      {"tiles", false, {"shelf", "boxes", "shelf", "boxes", "shelf", "boxes"}}};
  return uses[random->GetInt(0, 3)];
}

constexpr double kBeside = 0.1;  // m of wall that is left beside a door

// Doors and windows
void AddOpenings(double door, int rooms, WorldRandom* random,
                 std::vector<Wall>* walls) {
  const double needed = door + 2.0 * kBeside + kThickness;
  const auto add_door = [&](Wall* wall, double part) {
    const double low = kBeside + 0.5 * kThickness;
    const double from = low + part * (wall->GetLength() - door - 2.0 * low);
    wall->openings.push_back({from, from + door, 0.0, kDoorHeight, true});
  };
  for (int room = 1; room <= rooms; ++room) {
    std::vector<Wall*> choice;
    for (Wall& wall : *walls) {
      if (wall.IsBetween(room, kCorridor) && wall.openings.empty() &&
          wall.GetLength() > needed - 1e-9) {
        choice.push_back(&wall);
      }
    }
    if (choice.empty()) throw Error("A room has no space for its door.");
    Wall* wall = choice[random->GetInt(0, static_cast<int>(choice.size()) - 1)];
    // Rooms 1 and 2 are at the ends of the corridor
    add_door(wall, room <= 2 ? 0.5 : random->Get(0.0, 1.0));
  }
  for (Wall& wall : *walls) {
    const bool is_outside =
        wall.plan.before == kOutdoors || wall.plan.after == kOutdoors;
    const bool is_corridor =
        wall.plan.before == kCorridor || wall.plan.after == kCorridor;
    if (!is_outside && !is_corridor) {
      if (wall.GetLength() > needed + 0.3 && random->IsTrue(0.25))
        add_door(&wall, random->Get(0.0, 1.0));
    } else if (is_outside) {
      constexpr double kWindow = 1.2;  // m wide
      const int count = static_cast<int>(wall.GetLength() / 2.0);
      for (int i = 0; i < count; ++i) {
        const double middle = (i + 0.5) / count * wall.GetLength();
        wall.openings.push_back(
            {middle - 0.5 * kWindow, middle + 0.5 * kWindow, 0.9, 2.1, false});
      }
    }
  }
}

}  // namespace

void MakeRooms(const RobotPlaces& robots, WorldSettings* settings,
               GeneratedWorld* world) {
  const uint64_t seed = settings->GetSeed();
  const double corridor = settings->Get("corridor-width", 2.4, 1.5, 0.8, 5.0);
  const double door = settings->Get("door-width", 1.4, 1.2, 0.6, 3.0);
  const int turns = settings->GetCount("turns", 1.0, 6.0, 0, 12);
  const double clutter = settings->Get("clutter", 0.4, 1.0, 0.0, 1.0);
  const double dark = settings->Get("dark-rooms", 0.0, 0.4, 0.0, 1.0);

  if (door + 2.0 * kBeside > corridor + 1e-9) {
    throw Error(
        "The corridor-width has to be at least 0.2 m more than the "
        "door-width.");
  }

  FloorPlan plan;
  PlanSizes sizes;
  // Never narrower than it should be
  sizes.corridor =
      kPlanUnit * std::ceil((corridor + kThickness) / kPlanUnit - 1e-6);
  // Robots can start next to each other in the first room
  const AlignedBox2d robots_box = GetStartBox(robots, 5.0);
  sizes.first_room =
      std::max(4.0, 2.0 + 2.0 * std::max(robots_box.max().maxCoeff(),
                                         -robots_box.min().minCoeff()));
  sizes.leg_low = 3.4 + 2.0 * sizes.corridor;
  sizes.leg_high = sizes.leg_low + 3.0;
  sizes.room_low = 3.0;
  sizes.room_high = 5.6;
  sizes.wall_for_door = door + 2.0 * kBeside + kThickness;
  sizes.turns = turns;
  bool is_drawn = false;
  for (int attempt = 0; attempt < 50 && !is_drawn; ++attempt) {
    WorldRandom random(seed, "plan " + std::to_string(attempt));
    is_drawn = plan.Draw(sizes, &random);
  }
  if (!is_drawn) throw Error("There is no space for so many turns.");

  std::vector<Wall> walls;
  for (const PlanWall& wall : plan.FindWalls()) walls.push_back({wall, {}});
  int rooms = 0;
  for (const PlanArea& area : plan.GetAreas())
    rooms = std::max(rooms, area.number);
  WorldRandom random(seed, "doors");
  AddOpenings(door, rooms, &random, &walls);

  const AlignedBox2d building = ToBox(plan.GetBlock());
  world->ground = MakeFlatGround(building, 40.0, 0.06, "grass");
  world->is_indoors = true;
  world->area.min() << building.min(), -kCeiling;
  world->area.max() << building.max(), 0.0;

  WorldFiller filler(world);
  for (const Wall& wall : walls) {
    filler.AddPiece(MakeWall(wall));
    for (const Opening& opening : wall.openings) {
      if (opening.is_door) continue;
      filler.AddPiece(MakeWindow(wall, opening));
    }
  }

  Furnisher furnisher(seed, walls, &filler);
  // In front of and behind the doors
  for (const Wall& wall : walls) {
    for (const Opening& opening : wall.openings) {
      if (!opening.is_door) continue;
      AlignedBox2d box(wall.GetPlace(opening.from - 0.1, -0.9));
      box.extend(wall.GetPlace(opening.to + 0.1, 0.9));
      furnisher.KeepFree(box);
    }
  }
  const auto keep_free = [&](const Vector2d& place, double radius) {
    const Vector2d half = Vector2d::Constant(radius);
    furnisher.KeepFree(AlignedBox2d(place - half, place + half));
  };
  for (const Vector3d& robot : robots) keep_free(robot.head<2>(), 1.0);
  // The middle of the rooms at both ends, and what the doors leave of the way
  // to it
  for (const PlanArea& area : plan.GetAreas()) {
    if (area.number == 1 || area.number == 2) {
      keep_free(ToBox(area.block).center(), std::max(1.2, 0.5 * door + 0.1));
    }
  }

  const int lamp = filler.AddModel(MakeCeilingLamp());
  const auto add_lamps = [&](const AlignedBox2d& box, float lumens) {
    const int along = box.sizes().x() > box.sizes().y() ? 0 : 1;
    const int count = 1 + static_cast<int>(box.sizes()[along] / 4.5);
    for (int i = 0; i < count; ++i) {
      Vector2d place = box.center();
      place[along] = box.min()[along] + (i + 0.5) / count * box.sizes()[along];
      const Vector3d hook(place.x(), place.y(), -kCeiling);
      filler.Add(lamp, hook);
      world->lamps.push_back({hook + 0.08 * Vector3d::UnitZ(),
                              Eigen::Vector3f(1.0f, 0.92f, 0.8f), lumens,
                              9.0f});
    }
  };

  random = WorldRandom(seed, "furniture");
  for (const PlanArea& area : plan.GetAreas()) {
    const AlignedBox2d box = ToBox(area.block);
    const bool is_corridor = area.number == kCorridor;
    const RoomUse use = PickUse(&random);
    const std::string floor = is_corridor ? "tiles" : use.floor;
    filler.AddPiece(MakeSlab("Floor", box, -0.1, 0.0, floor));
    filler.AddPiece(
        MakeSlab("Ceiling", box, kCeiling, kCeiling + 0.15, "ceiling"));
    const bool is_dark = random.IsTrue(dark);
    if (is_corridor || area.number <= 2 || !is_dark)
      add_lamps(box, is_corridor ? 2200.0f : 3600.0f);

    if (is_corridor) {
      // Only small things, never one across from another, and only if what is
      // left beside them is as wide as a door
      const double left = corridor - 0.75;
      for (int i = 0; i < 2; ++i) {
        const char* const kSmall[] = {"boxes", "plant", "bin", "chair"};
        const char* const thing = kSmall[random.GetInt(0, 3)];
        if (random.IsTrue(clutter) && left > door)
          furnisher.PutAtWall(thing, box, left, door, &random);
      }
      continue;
    }
    if (area.number == 2) world->goal << box.center(), -kFlightHeight;
    if (use.has_table && area.number > 2) furnisher.PutTable(box, &random);
    for (const std::string& name : use.furniture) {
      if (!random.IsTrue(0.2 + 0.8 * clutter)) continue;
      furnisher.PutAtWall(name, box, name == "desk" ? 0.6 : 0.1, 0.0, &random);
    }
  }

  const WorldMap map(*world, kFlightHeight - 0.3, kFlightHeight + 0.3, 0.1,
                     1.6);
  if (!filler.FindRoute(map, kFlightHeight))
    throw Error("The drone cannot get to the goal of this building.");
  for (Vector3d& place : world->route) place.z() = -kFlightHeight;
  AddPeople(4.0, 0.1, robots, settings, world);
  AddOtherDrones(1.0, kFlightHeight, map, robots, settings, world);
}

}  // namespace projectairsim
}  // namespace microsoft
