// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include "core_sim/error.hpp"
#include "core_sim/math_utils.hpp"
#include "furniture_models.hpp"
#include "model_builder.hpp"
#include "warehouse_models.hpp"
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

constexpr double kFlightHeight = 1.5;  // m, of the route
constexpr double kHallHeight = 8.0;    // m
constexpr double kThickness = 0.2;     // m, of walls
constexpr double kBeamHeight = 0.5;    // m, below the roof
constexpr double kDouble = 2.5;        // m, two racks back to back with their
                                       // pallets
constexpr double kAtWall = 0.4;        // m, for the columns
constexpr double kArrival = 5.0;       // m, before and behind the start
constexpr double kCross = 4.5;         // m, between the two blocks of racks
constexpr double kEnd = 4.5;           // m, behind them

// Racks stand in two blocks one after the other. The aisles of the second one
// are half a step to the side, so nobody gets through on a straight line.
struct Plan {
  double aisle;               // m
  int aisles, bays;           // of the first block
  double step;                // m, from one aisle to the next
  double first, second, end;  // m to the north, where the blocks begin

  Plan(double aisle_width, double length, double width)
      : aisle(aisle_width), step(aisle_width + kDouble) {
    const double for_aisles = width - 2.0 * kAtWall;
    aisles = std::max(2, static_cast<int>(std::lround(for_aisles / step)));
    const double for_racks = length - 2.0 * kArrival - kCross - kEnd;
    bays = std::max(2, static_cast<int>(std::lround(0.5 * for_racks / kBay)));
    first = kArrival;
    second = first + bays * kBay + kCross;
    end = second + bays * kBay + kEnd;
  }

  AlignedBox2d GetHall() const {
    const double half = 0.5 * aisles * step + kAtWall;
    return AlignedBox2d(Vector2d(-kArrival, -half), Vector2d(end, half));
  }

  // The middles of all aisles of a block
  std::vector<double> GetAisles(double block) const {
    std::vector<double> middles;
    const double shift = block == first ? 0.5 : 1.0;
    for (int i = 0; i + shift < aisles; ++i)
      middles.push_back((i + shift - 0.5 * aisles) * step);
    return middles;
  }

  // The middles of all its racks
  std::vector<double> GetRacks(double block) const {
    std::vector<double> middles;
    const double beside = 0.25 * kDouble;
    const double shift = block == first ? 0.0 : 0.5;
    const double half = 0.5 * aisles * step;
    for (int i = 0; i + shift <= aisles; ++i) {
      for (double side : {-beside, beside}) {
        const double middle = (i + shift) * step - half + side;
        if (std::abs(middle) < half) middles.push_back(middle);
      }
    }
    return middles;
  }
};

// A box of the hall. Light changes along it.
WorldModel MakePiece(const std::string& name, const AlignedBox2d& base,
                     double low, double high, const std::string& material) {
  ModelBuilder builder(name);
  builder.SetLargestPiece(1.2);
  builder.AddBoard(base.min().x(), base.max().x(), base.min().y(),
                   base.max().y(), low, high, material);
  return builder.Take();
}

// Concrete below and sheet metal above. Walls have the same name in all worlds
// and with that the same label in pictures.
WorldModel MakeWall(const AlignedBox2d& base) {
  constexpr double kConcrete = 1.2;  // m
  ModelBuilder builder("Brickwall");
  builder.SetLargestPiece(1.2);
  const auto& low = base.min();
  const auto& high = base.max();
  builder.AddBoard(low.x(), high.x(), low.y(), high.y(), 0.0, kConcrete,
                   "concrete");
  builder.AddBoard(low.x(), high.x(), low.y(), high.y(), kConcrete, kHallHeight,
                   "sheet_white");
  return builder.Take();
}

// A closed one in the southern wall
WorldModel MakeGate() {
  constexpr double kHalf = 1.6, kHeight = 3.8;  // m
  ModelBuilder builder("Rollgate");
  builder.SetLargestPiece(1.2);
  builder.AddBoard(0.0, 0.04, -kHalf, kHalf, 0.0, kHeight, "sheet_gray");
  for (double side : {-kHalf - 0.1, kHalf})
    builder.AddBoard(0.0, 0.12, side, side + 0.1, 0.0, kHeight, "paint_yellow");
  builder.AddBoard(0.0, 0.3, -kHalf - 0.1, kHalf + 0.1, kHeight, kHeight + 0.35,
                   "paint_yellow");
  return builder.Take();
}

// Yellow lines beside the racks and around the start
WorldModel MakeMarking(const Plan& plan) {
  constexpr double kLine = 0.1, kHigh = 0.002;  // m
  ModelBuilder builder("Marking");
  builder.SetLargestPiece(1.5);
  const auto add = [&](double south, double north, double west, double east) {
    builder.AddThinBox(
        Vector3d(0.5 * (south + north), 0.5 * (west + east), -0.5 * kHigh),
        Vector3d(north - south, east - west, kHigh), "paint_yellow");
  };
  for (double block : {plan.first, plan.second}) {
    for (double middle : plan.GetAisles(block)) {
      for (double side : {-1.0, 1.0}) {
        const double line = middle + side * (0.5 * plan.aisle - kLine);
        add(block - 0.3, block + plan.bays * kBay + 0.3, line - 0.5 * kLine,
            line + 0.5 * kLine);
      }
    }
  }
  constexpr double kStart = 1.2;  // m
  for (double side : {-kStart, kStart - kLine}) {
    add(-kStart, kStart, side, side + kLine);
    add(side, side + kLine, -kStart + kLine, kStart - kLine);
  }
  return builder.Take();
}

void AddHall(const Plan& plan, WorldFiller* filler) {
  const AlignedBox2d hall = plan.GetHall();
  const Vector2d low = hall.min(), high = hall.max();
  filler->AddPiece(MakePiece("Floor", hall, -0.1, 0.0, "concrete"));
  filler->AddPiece(MakePiece("Ceiling", hall, kHallHeight, kHallHeight + 0.15,
                             "sheet_white"));
  const Vector2d thick(kThickness, kThickness);
  for (double north : {low.x() - kThickness, high.x()})
    filler->AddPiece(MakeWall(
        {Vector2d(north, low.y()), Vector2d(north + kThickness, high.y())}));
  for (double east : {low.y() - kThickness, high.y()})
    filler->AddPiece(
        MakeWall({Vector2d(low.x() - kThickness, east),
                  Vector2d(high.x() + kThickness, east + kThickness)}));

  // Three gates, or only the middle one if the hall is too narrow for them
  constexpr double kGateWidth = 3.4;  // m, with its frame
  const int gate = filler->AddModel(MakeGate());
  const double between = hall.sizes().y() / 3.2;
  for (double part : {-1.0, 0.0, 1.0})
    if (part == 0.0 || between > kGateWidth + 0.1)
      filler->Add(gate, Vector3d(low.x(), part * between, 0.0));

  // Beams from side to side, with a column under both ends
  constexpr double kColumn = 0.24;  // m
  const double beam_low = kHallHeight - kBeamHeight;
  const int beam = filler->AddModel(
      MakePiece("Beam", {Vector2d(-0.1, low.y()), Vector2d(0.1, high.y())}, 0.0,
                kBeamHeight, "paint_gray"));
  const int column = filler->AddModel(MakePiece(
      "Column",
      {Vector2d::Constant(-0.5 * kColumn), Vector2d::Constant(0.5 * kColumn)},
      0.0, beam_low, "paint_gray"));
  const int beams = static_cast<int>(hall.sizes().x() / 6.0);
  for (int i = 1; i <= beams; ++i) {
    const double north = low.x() + i * hall.sizes().x() / (beams + 1);
    filler->Add(beam, Vector3d(north, 0.0, -beam_low));
    for (double east : {low.y() + 0.5 * kColumn, high.y() - 0.5 * kColumn})
      filler->Add(column, Vector3d(north, east, 0.0));
  }
  filler->AddPiece(MakeMarking(plan));
}

void AddRacks(uint64_t seed, const Plan& plan, WorldFiller* filler) {
  constexpr int kKinds = 24;
  constexpr double kFilled = 0.85;
  std::vector<int> goods;
  for (int i = 0; i < kKinds; ++i) {
    WorldRandom random(seed, "goods " + std::to_string(i));
    goods.push_back(filler->AddModel(MakeGoods(kFilled, &random)));
  }
  WorldRandom random(seed, "racks");
  const int rack = filler->AddModel(MakeRack(plan.bays));
  for (double block : {plan.first, plan.second}) {
    for (double middle : plan.GetRacks(block)) {
      filler->Add(rack, Vector3d(block, middle, 0.0));
      for (int bay = 0; bay < plan.bays; ++bay) {
        const int kind = goods[random.GetInt(0, kKinds - 1)];
        const double heading = random.IsTrue(0.5) ? M_PI : 0.0;
        filler->Add(kind, Vector3d(block + (bay + 0.5) * kBay, middle, 0.0),
                    heading);
      }
    }
  }
}

// Over the aisles, and over the ways in front of the racks, between them and
// behind them
void AddLamps(const Plan& plan, WorldFiller* filler, GeneratedWorld* world) {
  constexpr double kWire = 0.7;   // m
  constexpr double kApart = 6.5;  // m, about
  constexpr float kLumens = 18000.0f, kReach = 16.0f, kAngle = 110.0f;
  const int lamp = filler->AddModel(MakeCeilingLamp(kWire));
  const auto add = [&](double north, double east) {
    const Vector3d hook(north, east, kWire - kHallHeight);
    filler->Add(lamp, hook);
    world->lamps.push_back({hook + 0.08 * Vector3d::UnitZ(),
                            Eigen::Vector3f(1.0f, 0.96f, 0.9f), kLumens, kReach,
                            kAngle});
  };
  const double racks = plan.bays * kBay;
  const int along = std::max(1, static_cast<int>(std::lround(racks / kApart)));
  for (double block : {plan.first, plan.second}) {
    for (double middle : plan.GetAisles(block))
      for (int i = 0; i < along; ++i)
        add(block + (i + 0.5) * racks / along, middle);
  }
  const double width = plan.GetHall().sizes().y();
  const int across = std::max(1, static_cast<int>(std::lround(width / kApart)));
  for (double north : {0.0, plan.second - 0.5 * kCross, plan.end - 0.5 * kEnd})
    for (int i = 0; i < across; ++i)
      add(north, ((i + 0.5) / across - 0.5) * width);
}

// What people have left in the ways. `clutter` goes from 0 to 1.
void AddClutter(double clutter, const Plan& plan, const std::string& again,
                uint64_t seed, WorldFiller* filler) {
  struct Item {
    int model;
    Vector2d size;
  };
  std::vector<Item> small, large;
  const auto pick = [](const std::vector<Item>& items, WorldRandom* random) {
    return items[random->GetInt(0, static_cast<int>(items.size()) - 1)];
  };
  for (int i = 0; i < 4; ++i) {
    WorldRandom random(seed, "clutter " + std::to_string(i));
    const Furniture boxes = MakeBoxes(&random);
    small.push_back({filler->AddModel(boxes.model), boxes.size});
  }
  for (int i = 0; i < 12; ++i) {
    WorldRandom random(seed, "pallet " + std::to_string(i));
    const Furniture pallet = MakePallet(&random);
    large.push_back({filler->AddModel(pallet.model), pallet.size});
  }

  // At one side of an aisle, so that somebody small may still get past
  WorldRandom random(seed, "aisles" + again);
  for (double block : {plan.first, plan.second}) {
    for (double middle : plan.GetAisles(block)) {
      for (double north = 1.5; north < plan.bays * kBay - 1.0; north += 3.0) {
        const bool is_there = random.IsTrue(0.4 * clutter);
        const bool is_large = random.IsTrue(0.7);
        const Item item = pick(is_large ? large : small, &random);
        const double side = random.IsTrue(0.5) ? 1.0 : -1.0;
        const double at = block + north + random.Get(-0.6, 0.6);
        const Vector2d place(at, middle + side * (0.5 * plan.aisle -
                                                  0.5 * item.size.x() - 0.05));
        const double radius = 0.5 * item.size.norm();
        if (!is_there || !filler->IsFree(place, radius)) continue;
        filler->KeepFree(place, radius);
        filler->Add(item.model, filler->GetGround(place), 0.5 * M_PI * side);
      }
    }
  }

  // Where things arrive and leave
  random = WorldRandom(seed, "arrival" + again);
  const AlignedBox2d hall = plan.GetHall();
  const Vector2d edge = Vector2d::Constant(1.0);
  const AlignedBox2d arrival(
      hall.min() + edge, Vector2d(kArrival - 1.0, hall.max().y() - edge.y()));
  const AlignedBox2d leaving(
      Vector2d(plan.end - kEnd + 1.0, hall.min().y() + edge.y()),
      hall.max() - edge);
  for (const AlignedBox2d& area : {arrival, leaving}) {
    const double many = area.sizes().prod() / 12.0 * (0.2 + 0.8 * clutter);
    for (int i = static_cast<int>(many); i > 0; --i) {
      const Item item = pick(random.IsTrue(0.7) ? large : small, &random);
      Vector2d place;
      if (!filler->TakePlace(area, 0.5 * item.size.norm(), &random, &place))
        break;
      const double turn = 0.5 * M_PI * random.GetInt(0, 3);
      filler->Add(item.model, filler->GetGround(place),
                  turn + random.Get(-0.15, 0.15));
    }
  }
}

// The world tells if two aisles need a wider hall than there should be
void TellIfWider(const Plan& plan, double width, GeneratedWorld* world) {
  const double has = plan.GetHall().sizes().y();
  if (plan.aisles > 2 || has <= width + 0.5 * plan.step + 1e-6) return;
  std::ostringstream text;
  text << "The hall is " << std::round(10.0 * has) / 10.0
       << " m wide instead of " << width
       << " m, because it has at least two aisles.";
  world->remarks.push_back(text.str());
}

}  // namespace

void MakeWarehouse(const RobotPlaces& robots, WorldSettings* settings,
                   GeneratedWorld* world) {
  constexpr int kMostTries = 30;
  const uint64_t seed = settings->GetSeed();
  const double aisle = settings->Get("aisle-width", 3.2, 1.8, 1.2, 10.0);
  const double clutter = settings->Get("clutter", 0.3, 1.0, 0.0, 1.0);
  const double length = settings->Get("length", 47.0, 47.0, 30.0, 100.0);
  const double width = settings->Get("width", 26.0, 26.0, 8.0, 100.0);
  const Plan plan(aisle, length, width);

  const AlignedBox2d hall = plan.GetHall();
  TellIfWider(plan, width, world);
  world->ground = MakeFlatGround(hall, 40.0, 0.06, "grass");
  world->is_indoors = true;
  world->area.min() << hall.min(), -(kHallHeight - kBeamHeight);
  world->area.max() << hall.max(), 0.0;
  WorldRandom random(seed, "goal");
  const double side = random.Get(-0.35, 0.35) * hall.sizes().y();
  world->goal << plan.end - 0.5 * kEnd, side, -kFlightHeight;

  WorldFiller filler(world);
  AddHall(plan, &filler);
  AddRacks(seed, plan, &filler);
  AddLamps(plan, &filler, world);
  filler.KeepFree(world->start.head<2>(), 2.0);
  filler.KeepFree(world->goal.head<2>(), 1.2);
  for (const Vector3d& robot : robots) filler.KeepFree(robot.head<2>(), 1.5);

  // What stands around can block all ways. Then other places have to do.
  const auto before = *world;
  const auto filled = filler;
  const double needed = std::min(aisle - 0.1, 1.05);
  for (int attempt = 0; attempt < kMostTries; ++attempt) {
    *world = before;
    filler = filled;
    AddClutter(clutter, plan, " " + std::to_string(attempt), seed, &filler);
    const WorldMap map(*world, kFlightHeight - 0.4, kFlightHeight + 0.4, 0.1,
                       2.0);
    if (!filler.FindRoute(map, kFlightHeight) ||
        world->measures.narrowest_gap < needed) {
      continue;
    }
    for (Vector3d& place : world->route) place.z() = -kFlightHeight;
    // The others get around them
    AddForklifts(2.0, 0.15, robots, settings, world);
    AddPeople(3.0, 0.15, robots, settings, world);
    AddOtherDrones(1.0, kFlightHeight, map, robots, settings, world);
    return;
  }
  throw Error(
      "There is no way through this warehouse. Give it more aisle-width or "
      "less clutter.");
}

}  // namespace projectairsim
}  // namespace microsoft
