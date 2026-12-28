// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "building_models.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "core_sim/math_utils.hpp"
#include "model_builder.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;

constexpr double kFoot = 1.2;  // m, how far walls go into the ground

// The rest of a building is added as if this wall was the front: ahead is away
// from the wall, and `along` goes to the east if it is the front.
void FaceWall(int wall, const Vector2d& size, double along, double height,
              ModelBuilder* builder) {
  const double angle = 0.5 * M_PI * wall;
  const double out = 0.5 * (wall % 2 == 0 ? size.x() : size.y());
  builder->SetPlace(Eigen::AngleAxisd(angle, Vector3d::UnitZ()) *
                    Eigen::Translation3d(out, along, -height));
}

void EndWall(ModelBuilder* builder) {
  builder->SetPlace(Eigen::Affine3d::Identity());
}

// In the middle of the last place. It is closed and dark behind the glass.
void AddWindow(double width, double height, ModelBuilder* builder) {
  constexpr double kFrame = 0.07;  // m
  builder->AddThinBox(Vector3d(0.0, 0.0, 0.0), Vector3d(0.06, width, height),
                      "wood_white");
  const int panes = std::max(1, static_cast<int>(std::lround(width / 0.65)));
  const double pane = (width - kFrame) / panes;
  for (int i = 0; i < panes; ++i) {
    builder->AddThinBox(Vector3d(0.0, (i - 0.5 * (panes - 1)) * pane, 0.0),
                        Vector3d(0.076, pane - kFrame, height - 2.0 * kFrame),
                        "window");
  }
  builder->AddThinBox(Vector3d(0.0, 0.0, 0.5 * height + 0.03),
                      Vector3d(0.13, width + 0.1, 0.05), "concrete");
}

void AddDoor(double width, double height, const std::string& material,
             ModelBuilder* builder) {
  constexpr double kFrame = 0.08;  // m
  builder->AddThinBox(Vector3d(0.0, 0.0, -0.5 * height),
                      Vector3d(0.06, width + 2.0 * kFrame, height + kFrame),
                      "wood_white");
  builder->AddThinBox(Vector3d(0.0, 0.0, -0.5 * (height - kFrame)),
                      Vector3d(0.08, width, height - kFrame), material);
}

// Two sloping sides over walls of this size. It returns how high the ridge is.
double AddRoof(const Vector2d& walls, double eaves, double pitch, double over,
               const std::string& wall, const std::string& roof,
               ModelBuilder* builder) {
  constexpr double kThick = 0.18;  // m
  const double half = 0.5 * walls.x(), side = 0.5 * walls.y();
  const double ridge = eaves + half * std::tan(pitch);
  builder->AddPrism(
      {{-half, -side, -eaves}, {half, -side, -eaves}, {0.0, -side, -ridge}},
      walls.y() * kEast, wall);
  const double low = eaves - over * std::tan(pitch);
  const double up = kThick / std::cos(pitch);
  const double edge = side + 0.7 * over;
  for (double way : {-1.0, 1.0}) {
    builder->AddPrism({{0.0, -edge, -ridge},
                       {way * (half + over), -edge, -low},
                       {way * (half + over), -edge, -low - up},
                       {0.0, -edge, -ridge - up}},
                      2.0 * edge * kEast, roof);
  }
  return ridge + up;
}

}  // namespace

Building MakeHouse(WorldRandom* random) {
  const int floors = random->IsTrue(0.6) ? 2 : 1;
  const double depth = random->Get(7.5, 9.5), width = random->Get(9.0, 13.5);
  constexpr double kFloor = 2.8;  // m, from one to the next
  const double eaves = floors * kFloor + 0.35;
  const double pitch = random->Get(35.0, 45.0) * M_PI / 180.0;
  const char* const kWalls[] = {"plaster", "plaster", "brick", "wood_white"};
  const std::string wall = kWalls[random->GetInt(0, 3)];
  const Vector2d size(depth, width);
  constexpr double kOver = 0.5;  // m

  ModelBuilder builder("House");
  builder.AddBoard(-0.5 * depth, 0.5 * depth, -0.5 * width, 0.5 * width, -kFoot,
                   eaves, wall);
  const double ridge =
      AddRoof(size, eaves, pitch, kOver, wall,
              random->IsTrue(0.75) ? "roof_tiles" : "sheet_gray", &builder);
  const double chimney = random->Get(-0.3, 0.3) * width;
  builder.AddBoard(0.4, 1.0, chimney - 0.35, chimney + 0.35, eaves, ridge + 0.6,
                   "brick");

  // The door is in the front, next to the middle
  constexpr double kDoorHeight = 2.15, kStep = 0.18;  // m
  const double door = random->Get(-0.2, 0.2) * width;
  FaceWall(0, size, door, kStep, &builder);
  AddDoor(1.0, kDoorHeight, "wood_dark", &builder);
  builder.AddBox(Vector3d(0.6, 0.0, 0.5 * kStep + 0.2),
                 Vector3d(1.2, 1.8, kStep + 0.4), "concrete");

  for (int side = 0; side < 4; ++side) {
    const double length = side % 2 == 0 ? width : depth;
    const int count = static_cast<int>(length / random->Get(2.4, 3.2));
    for (int floor = 0; floor < floors; ++floor) {
      for (int i = 0; i < count; ++i) {
        const double along = ((i + 0.5) / count - 0.5) * length;
        if (side == 0 && floor == 0 && std::abs(along - door) < 1.45) continue;
        if (random->IsTrue(0.1)) continue;
        FaceWall(side, size, along, floor * kFloor + 1.75, &builder);
        AddWindow(1.25, 1.3, &builder);
      }
    }
    if (side % 2 == 1) {  // below the roof
      FaceWall(side, size, 0.0, eaves + 1.2, &builder);
      AddWindow(0.9, 1.0, &builder);
    }
  }
  EndWall(&builder);
  return {builder.Take(), size + Vector2d(2.0 * kOver, 1.4 * kOver)};
}

Building MakeBarn(WorldRandom* random) {
  const double depth = random->Get(9.0, 12.0), width = random->Get(14.0, 22.0);
  const double eaves = random->Get(3.9, 5.2);
  const double pitch = random->Get(16.0, 26.0) * M_PI / 180.0;
  const char* const kWalls[] = {"wood_dark", "sheet_red", "sheet_green",
                                "wood"};
  const char* const kRoofs[] = {"sheet_gray", "sheet_gray", "sheet_red",
                                "roof_tiles"};
  const std::string wall = kWalls[random->GetInt(0, 3)];
  const std::string roof = kRoofs[random->GetInt(0, 3)];
  const Vector2d size(depth, width);
  constexpr double kOver = 0.6;  // m

  ModelBuilder builder("Barn");
  builder.AddBoard(-0.5 * depth, 0.5 * depth, -0.5 * width, 0.5 * width, -kFoot,
                   eaves, wall);
  AddRoof(size, eaves, pitch, kOver, wall, roof, &builder);

  // A gate with crossed boards, and small windows high up
  constexpr double kGateWidth = 4.0, kGateHeight = 3.4;  // m
  const double gate = random->Get(-0.25, 0.25) * width;
  FaceWall(0, size, gate, 0.0, &builder);
  AddDoor(kGateWidth, kGateHeight, wall == "wood" ? "wood_dark" : "wood",
          &builder);
  for (double side : {-1.0, 1.0}) {
    const Vector3d low(0.035, side * 0.05 * kGateWidth, -0.15);
    const Vector3d high(0.035, side * 0.45 * kGateWidth, 0.25 - kGateHeight);
    const Vector3d other(0.035, high.y(), low.z());
    const Vector3d last(0.035, low.y(), high.z());
    builder.AddTube({low, high}, {0.03, 0.03}, 4, "wood_white");
    builder.AddTube({other, last}, {0.03, 0.03}, 4, "wood_white");
  }
  for (int side = 1; side < 4; ++side) {
    const double length = side % 2 == 0 ? width : depth;
    const int count = static_cast<int>(length / 3.5);
    for (int i = 0; i < count; ++i) {
      FaceWall(side, size, ((i + 0.5) / count - 0.5) * length, eaves - 0.9,
               &builder);
      AddWindow(1.3, 0.7, &builder);
    }
  }
  EndWall(&builder);
  return {builder.Take(), size + Vector2d(2.0 * kOver, 1.4 * kOver)};
}

Building MakeGarage(WorldRandom* random) {
  const int gates = random->GetInt(1, 3);
  const double depth = random->Get(5.8, 6.6), width = 3.3 * gates + 0.4;
  constexpr double kHeight = 2.7, kOver = 0.2;  // m
  const Vector2d size(depth, width);
  const std::string wall = random->IsTrue(0.6) ? "plaster" : "concrete";
  const std::string gate = random->IsTrue(0.5) ? "sheet_white" : "sheet_green";

  ModelBuilder builder("Garage");
  builder.AddBoard(-0.5 * depth, 0.5 * depth, -0.5 * width, 0.5 * width, -kFoot,
                   kHeight, wall);
  builder.AddBoard(-0.5 * depth - kOver, 0.5 * depth + kOver,
                   -0.5 * width - kOver, 0.5 * width + kOver, kHeight,
                   kHeight + 0.2, "sheet_gray");
  for (int i = 0; i < gates; ++i) {
    FaceWall(0, size, 3.3 * (i - 0.5 * (gates - 1)), 0.0, &builder);
    AddDoor(2.6, 2.2, gate, &builder);
  }
  FaceWall(2, size, 0.0, 1.8, &builder);
  AddWindow(1.3, 0.8, &builder);
  EndWall(&builder);
  return {builder.Take(), size + Vector2d::Constant(2.0 * kOver)};
}

Building MakeSilo(WorldRandom* random) {
  const double radius = random->Get(1.6, 2.5), height = random->Get(7.0, 11.0);
  const Vector3d foot = -kFoot * kUpwards, top = height * kUpwards;
  const Vector3d tip = (height + 0.5 * radius) * kUpwards;
  ModelBuilder builder("Silo");
  builder.AddTube({foot, top}, {radius, radius}, 28,
                  random->IsTrue(0.6) ? "sheet_white" : "sheet_gray",
                  "sheet_gray");
  const Vector3d edge = top - 0.05 * kUpwards;
  builder.AddTube({edge, tip}, {radius + 0.06, 0.15}, 28, "sheet_gray",
                  "sheet_gray");
  builder.AddSolidCone(foot, radius, top, radius);
  builder.AddSolidCone(edge, radius + 0.06, tip, 0.15);
  return {builder.Take(), Vector2d::Constant(2.0 * radius + 0.12)};
}

Building MakeHangar() {
  constexpr double kEaves = 4.2, kOver = 0.3;  // m
  constexpr double kPitch = 14.0 * M_PI / 180.0;
  const Vector2d size(11.0, 15.0);
  ModelBuilder builder("Hangar");
  builder.AddBoard(-0.5 * size.x(), 0.5 * size.x(), -0.5 * size.y(),
                   0.5 * size.y(), -kFoot, kEaves, "sheet_white");
  AddRoof(size, kEaves, kPitch, kOver, "sheet_white", "sheet_gray", &builder);
  for (double along : {-1.5, -0.5, 0.5, 1.5}) {  // a wide gate that folds
    FaceWall(0, size, 2.7 * along, 0.0, &builder);
    AddDoor(2.5, 3.6, "sheet_green", &builder);
  }
  for (double along : {-1.0, 0.0, 1.0}) {
    FaceWall(2, size, 4.5 * along, 2.6, &builder);
    AddWindow(2.0, 0.9, &builder);
  }
  EndWall(&builder);
  return {builder.Take(), size + Vector2d(2.0 * kOver, 1.4 * kOver)};
}

WorldModel MakeFence(bool is_second) {
  // On uneven ground the boards of two pieces overlap, so they are not in line
  const double shift = is_second ? 0.006 : 0.0;  // m
  ModelBuilder builder("Fence");
  for (double north : {0.25, 0.75}) {
    const Vector3d post = north * kFenceLength * kNorth;
    builder.AddPost(post - 0.5 * kUpwards, post + 1.2 * kUpwards, 0.05, 7,
                    "wood");
  }
  for (double height : {0.45, 0.95}) {
    builder.AddBoard(0.0, kFenceLength, 0.045 + shift, 0.08 + shift,
                     height - shift, height + 0.12 - shift, "wood");
  }
  return builder.Take();
}

namespace {

// Where the cables are at a mast, to the side and over the ground, in m
constexpr double kHooks[3][2] = {
    {-1.05, kCableHeight}, {0.0, kCableHeight + 0.48}, {1.05, kCableHeight}};

}  // namespace

WorldModel MakeMast() {
  ModelBuilder builder("Mast");
  builder.AddPost(-kFoot * kUpwards, 9.0 * kUpwards, 0.13, 12, "bark_smooth");
  builder.AddBoard(-0.06, 0.06, -1.2, 1.2, 8.38, 8.52, "wood_dark");
  for (const auto& hook : kHooks) {
    const Vector3d top = hook[0] * kEast + hook[1] * kUpwards;
    builder.AddPost(top - 0.24 * kUpwards, top, 0.04, 8, "ceramic");
  }
  return builder.Take();
}

WorldModel MakeCables(const Vector3d& to_next, double sag) {
  constexpr int kPieces = 12;
  constexpr double kRadius = 0.013;  // m
  ModelBuilder builder("Cable");
  for (const auto& hook : kHooks) {
    std::vector<Vector3d> places;
    for (int i = 0; i <= kPieces; ++i) {
      const double part = static_cast<double>(i) / kPieces;
      places.push_back(
          hook[0] * kEast + part * to_next +
          (hook[1] - kCableHeight - 4.0 * sag * part * (1.0 - part)) *
              kUpwards);
      if (i > 0) builder.AddSolid({places[i - 1], places[i]}, kRadius);
    }
    builder.AddTube(places, std::vector<double>(places.size(), kRadius), 5,
                    "plastic_black");
  }
  return builder.Take();
}

WorldModel MakeRunway(double length, double width) {
  constexpr double kStripe = 6.0, kDash = 10.0;  // m
  ModelBuilder builder("Runway");
  const auto paint = [&](double south, double north, double west, double east,
                         double height, const std::string& material) {
    builder.AddSide({{south, west, -height},
                     {south, east, -height},
                     {north, east, -height},
                     {north, west, -height}},
                    material);
  };
  const auto add_line = [&](double south, double north, double along,
                            double line_width) {
    paint(south, north, along - 0.5 * line_width, along + 0.5 * line_width,
          0.014, "paint_white");
  };
  paint(0.0, length, -0.5 * width, 0.5 * width, 0.01, "asphalt");
  const double edge = 0.5 * width - 0.4;
  for (double side : {-edge, edge}) add_line(0.0, length, side, 0.15);
  // Stripes where it starts and ends, and dashes in its middle between them
  const double between = length - 2.0 * (kStripe + 4.0);
  const int stripes = static_cast<int>((edge - 0.6) / 1.2);
  for (double south : {2.0, length - 2.0 - kStripe})
    for (int i = 0; i < stripes; ++i)
      for (double side : {-1.0, 1.0})
        add_line(south, south + kStripe, side * 1.2 * (i + 0.75), 0.6);
  const int dashes = static_cast<int>(between / kDash);
  for (int i = 0; i < dashes; ++i) {
    const double middle = 0.5 * length + (i - 0.5 * (dashes - 1)) * kDash;
    add_line(middle - 0.3 * kDash, middle + 0.3 * kDash, 0.0, 0.2);
  }
  return builder.Take();
}

WorldModel MakeStrawbale() {
  constexpr double kRadius = 0.65, kHalf = 0.6;  // m
  const Vector3d center = (kRadius - 0.02) * kUpwards, half = kHalf * kEast;
  ModelBuilder builder("Strawbale");
  builder.AddTube({center - half, center + half}, {kRadius, kRadius}, 24,
                  "straw", "straw");
  builder.AddSolidCone(center - half, kRadius, center + half, kRadius);
  return builder.Take();
}

}  // namespace projectairsim
}  // namespace microsoft
