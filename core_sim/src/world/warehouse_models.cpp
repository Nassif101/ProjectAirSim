// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "warehouse_models.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "model_builder.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector3d;

constexpr double kLevels[] = {0.0, 1.8, 3.4, 5.0};  // m, where pallets stand
constexpr double kRackHeight = 5.8;                 // m
constexpr double kPalletHeight = 0.144;             // m
constexpr double kPalletDepth = 0.8, kPalletWidth = 1.2;  // m

// Four pieces of wood, about like a real one
void AddEmptyPallet(double low, ModelBuilder* builder) {
  for (double side : {-0.55, 0.0, 0.55}) {
    builder->AddThinBox(Vector3d(0.0, side, -low - 0.05),
                        Vector3d(kPalletDepth, 0.1, 0.1), "wood", kUpperSide);
  }
  builder->AddThinBox(Vector3d(0.0, 0.0, -low - 0.122),
                      Vector3d(kPalletDepth, kPalletWidth, 0.044), "wood");
}

// Some layers of boxes. A few may be gone from the uppermost one, starting at
// one end. Returns the height of the others.
double AddCartons(double highest, ModelBuilder* builder, WorldRandom* random) {
  constexpr double kSeam = 0.012;  // m, between two of them
  const int across = random->GetInt(2, 3);
  const double height = random->Get(0.26, 0.44);
  const int layers =
      std::max(1, static_cast<int>((highest - kPalletHeight) / height));
  int on_top = 2 * across;
  if (layers > 1 && random->IsTrue(0.5))
    on_top -= random->GetInt(1, 2 * across - 1);

  // Most of their sides are hidden, and between them it is dark
  const Vector3d size(0.5 * kPalletDepth, kPalletWidth / across, height);
  const auto get_center = [&](int layer, int i) {
    return Vector3d((i % 2 - 0.5) * size.x(),
                    (i / 2 - 0.5 * (across - 1)) * size.y(),
                    -kPalletHeight - (layer + 0.5) * height);
  };
  const auto add = [&](int layer, int i, int hidden_sides) {
    builder->AddThinBox(get_center(layer, i),
                        size - Vector3d(kSeam, kSeam, 0.004), "cardboard",
                        hidden_sides | kLowerSide);
  };
  const int full = std::max(1, layers - 1);
  for (int layer = 0; layer < full; ++layer) {
    for (int i = 0; i < 2 * across; ++i) {
      int hidden_sides = i % 2 == 0 ? kNorthSide : kSouthSide;
      if (i / 2 > 0) hidden_sides |= kWestSide;
      if (i / 2 < across - 1) hidden_sides |= kEastSide;
      if (layer < full - 1 || (layers > 1 && i < on_top))
        hidden_sides |= kUpperSide;
      add(layer, i, hidden_sides);
    }
  }
  const double dark = full * height - 0.5 * kSeam;
  builder->AddThinBox(
      Vector3d(0.0, 0.0, -kPalletHeight - 0.5 * dark),
      Vector3d(kPalletDepth - 2.0 * kSeam, kPalletWidth - 2.0 * kSeam, dark),
      "plastic_black", kLowerSide);
  if (layers == 1) return kPalletHeight + height;
  for (int i = 0; i < on_top; ++i) add(layers - 1, i, 0);
  if (on_top == 2 * across) return kPalletHeight + layers * height;

  // Vehicles hit the ones on top, but not where some are gone
  const int pairs = on_top / 2;
  if (pairs > 0) {
    const Vector3d middle =
        0.5 * (get_center(full, 0) + get_center(full, 2 * pairs - 1));
    builder->AddSolidBox(middle,
                         Vector3d(kPalletDepth, pairs * size.y(), height));
  }
  if (on_top % 2 == 1) builder->AddSolidBox(get_center(full, on_top - 1), size);
  return kPalletHeight + full * height;
}

double AddWrapped(double highest, ModelBuilder* builder, WorldRandom* random) {
  const double height = random->Get(0.6, 1.0) * (highest - kPalletHeight);
  builder->AddThinBox(
      Vector3d(0.0, 0.0, -kPalletHeight - 0.5 * height),
      Vector3d(kPalletDepth - 0.04, kPalletWidth - 0.04, height),
      random->IsTrue(0.7) ? "wrap" : "plastic_black", kLowerSide);
  return kPalletHeight + height;
}

double AddBarrels(ModelBuilder* builder, WorldRandom* random) {
  constexpr double kRadius = 0.29, kHeight = 0.88;  // m
  const char* const material = random->IsTrue(0.6) ? "plastic_blue" : "metal";
  for (double side : {-0.3, 0.3}) {
    const Vector3d foot = side * kEast + kPalletHeight * kUpwards;
    builder->AddTube(
        {foot, foot + 0.3 * kUpwards, foot + 0.32 * kUpwards,
         foot + 0.34 * kUpwards, foot + 0.58 * kUpwards, foot + 0.6 * kUpwards,
         foot + 0.62 * kUpwards, foot + kHeight * kUpwards},
        {kRadius, kRadius, kRadius + 0.012, kRadius, kRadius, kRadius + 0.012,
         kRadius, kRadius},
        12, material, material);
    builder->AddSolidCone(foot, kRadius, foot + kHeight * kUpwards, kRadius);
  }
  return kPalletHeight;
}

double AddCrate(double highest, ModelBuilder* builder, WorldRandom* random) {
  const double height = random->Get(0.6, 0.95) * (highest - kPalletHeight);
  const double middle = kPalletHeight + 0.5 * height;
  builder->AddThinBox(
      Vector3d(0.0, 0.0, -middle),
      Vector3d(kPalletDepth - 0.08, kPalletWidth - 0.08, height), "wood",
      kLowerSide);
  // Boards at its edges
  for (double north : {-1.0, 1.0}) {
    for (double east : {-1.0, 1.0}) {
      builder->AddThinBox(Vector3d(north * (0.5 * kPalletDepth - 0.05),
                                   east * (0.5 * kPalletWidth - 0.05), -middle),
                          Vector3d(0.09, 0.09, height + 0.01), "wood_dark",
                          (north < 0.0 ? kNorthSide : kSouthSide) |
                              (east < 0.0 ? kEastSide : kWestSide));
    }
  }
  return kPalletHeight + height;
}

enum class Load { kCartons, kWrapped, kBarrels, kCrate };

Load PickLoad(WorldRandom* random) {
  const double pick = random->Get(0.0, 1.0);
  if (pick < 0.5) return Load::kCartons;
  if (pick < 0.75) return Load::kWrapped;
  return pick < 0.87 ? Load::kBarrels : Load::kCrate;
}

// A pallet with its longer side to the east
void AddPallet(Load load, double highest, ModelBuilder* builder,
               WorldRandom* random) {
  AddEmptyPallet(0.0, builder);
  double height = 0.0;  // m, as far up as it is as large as the pallet
  switch (load) {
    case Load::kCartons:
      height = AddCartons(highest, builder, random);
      break;
    case Load::kWrapped:
      height = AddWrapped(highest, builder, random);
      break;
    case Load::kBarrels:
      height = AddBarrels(builder, random);
      break;
    case Load::kCrate:
      height = AddCrate(highest, builder, random);
      break;
  }
  builder->AddSolidBox(Vector3d(0.0, 0.0, -0.5 * height),
                       Vector3d(kPalletDepth, kPalletWidth, height));
}

// One wheel that rolls. Dark spots on its hub show how far it has turned.
void AddWheel(const Vector3d& center, double radius, double width,
              ModelBuilder* builder) {
  WorldPart wheel;
  wheel.pivot = center;
  wheel.axis = -kEast;
  wheel.turns_per_m = 1.0 / (2.0 * M_PI * radius);
  builder->AddPart(wheel);
  const Vector3d half = 0.5 * width * kEast;
  builder->AddTube({center - half, center + half}, {radius, radius}, 20,
                   "plastic_black", "plastic_black");
  builder->AddTube({center - 1.02 * half, center + 1.02 * half},
                   {0.6 * radius, 0.6 * radius}, 16, "metal", "metal");
  for (int i = 0; i < 5; ++i) {
    const double angle = 2.0 * M_PI * i / 5;
    const Vector3d bolt =
        center +
        0.38 * radius * (std::cos(angle) * kNorth + std::sin(angle) * kUpwards);
    builder->AddThinBox(bolt,
                        Vector3d(0.14 * radius, 1.06 * width, 0.14 * radius),
                        "plastic_black");
  }
}

}  // namespace

WorldModel MakeRack(int bays) {
  constexpr double kPost = 0.09, kHalf = 0.5 * (kRackDepth - kPost);  // m
  ModelBuilder builder("Rack");
  builder.SetLargestPiece(1.5);
  for (int i = 0; i <= bays; ++i) {
    const double north = i * kBay;
    for (double side : {-kHalf, kHalf}) {
      builder.AddThinBox(Vector3d(north, side, -0.5 * kRackHeight),
                         Vector3d(kPost, kPost, kRackHeight), "paint_blue");
    }
    // Between the posts it goes to and fro
    constexpr double kUp = 0.9;  // m
    double side = kHalf;
    for (double low = 0.2; low + kUp < kRackHeight; low += kUp, side = -side) {
      builder.AddTube(
          {Vector3d(north, -side, -low), Vector3d(north, side, -low - kUp)},
          {0.02, 0.02}, 4, "paint_blue");
    }
    // Nothing gets through there
    builder.AddSolidBox(Vector3d(north, 0.0, -0.5 * kRackHeight),
                        Vector3d(kPost, kRackDepth, kRackHeight));
  }
  constexpr double kBeam = 0.12;  // m
  for (double level : kLevels) {
    if (level == 0.0) continue;
    // A little behind the front of the posts
    for (double side : {-0.5 * kRackDepth + 0.01, 0.5 * kRackDepth - 0.06}) {
      builder.AddBoard(0.0, bays * kBay, side, side + 0.05, level - kBeam,
                       level, "paint_orange");
    }
  }
  return builder.Take();
}

WorldModel MakeGoods(double filled, WorldRandom* random) {
  constexpr double kNext = 0.88;     // m, from one pallet to the next
  constexpr double kHighest = 1.42;  // m, with the pallet
  ModelBuilder builder("Goods");
  for (double level : kLevels) {
    // Things of the same kind often stand beside each other
    const Load usual = PickLoad(random);
    for (int i = -1; i <= 1; ++i) {
      if (!random->IsTrue(filled)) continue;
      const Load load = random->IsTrue(0.7) ? usual : PickLoad(random);
      const Vector3d place(i * kNext + random->Get(-0.03, 0.03),
                           random->Get(-0.015, 0.015), -level);
      builder.SetPlace(Eigen::Affine3d(
          Eigen::Translation3d(place) *
          Eigen::AngleAxisd(random->Get(-0.02, 0.02), Vector3d::UnitZ())));
      AddPallet(load, random->Get(0.8, kHighest), &builder, random);
    }
  }
  return builder.Take();
}

Furniture MakePallet(WorldRandom* random) {
  const Eigen::Vector2d size(kPalletDepth, kPalletWidth);
  if (random->IsTrue(0.2)) {
    ModelBuilder builder("Pallet");
    const int count = random->GetInt(1, 10);
    for (int i = 0; i < count; ++i) AddEmptyPallet(i * kPalletHeight, &builder);
    const double height = count * kPalletHeight;
    builder.AddSolidBox(Vector3d(0.0, 0.0, -0.5 * height),
                        Vector3d(kPalletDepth, kPalletWidth, height));
    return {builder.Take(), size};
  }
  const Load load = PickLoad(random);
  ModelBuilder builder(load == Load::kCartons   ? "Boxes"
                       : load == Load::kWrapped ? "Pallet"
                       : load == Load::kBarrels ? "Barrel"
                                                : "Crate");
  AddPallet(load, random->Get(0.7, 1.9), &builder, random);
  return {builder.Take(), size};
}

WorldModel MakeForklift(WorldRandom* random) {
  const std::string paint =
      random->IsTrue(0.6) ? "paint_yellow" : "paint_orange";
  constexpr double kMast = 0.22, kHighest = 2.1;  // m
  ModelBuilder builder("Forklift");
  // Its body with the counterweight at the back, which is a little wider
  builder.AddBoard(-1.18, 0.1, -0.5, 0.5, 0.14, 0.72, paint);
  builder.AddBoard(-1.3, -0.8, -0.54, 0.54, 0.35, 1.0, "plastic_gray");
  // A roof on posts with a scanner on it, by which it finds its way
  for (double side : {-0.46, 0.46}) {
    builder.AddPost(Vector3d(-0.85, side, -1.0), Vector3d(-0.7, side, -1.98),
                    0.03, 6, "plastic_black");
    builder.AddPost(Vector3d(0.05, side, -0.72), Vector3d(-0.15, side, -1.98),
                    0.03, 6, "plastic_black");
  }
  builder.AddBoard(-0.75, -0.1, -0.5, 0.5, 1.97, 2.03, "plastic_black");
  builder.AddTube({Vector3d(-0.4, 0.0, -2.03), Vector3d(-0.4, 0.0, -2.12)},
                  {0.06, 0.06}, 12, "plastic_gray", "plastic_gray");
  // The cabinet with its computer, where others have the driver
  builder.AddBoard(-0.78, -0.35, -0.3, 0.3, 0.72, 1.3, "plastic_gray");
  // The mast and the forks
  for (double side : {-0.34, 0.34}) {
    builder.AddBoard(kMast - 0.08, kMast, side - 0.05, side + 0.05, 0.08,
                     kHighest, "plastic_black");
    builder.AddBoard(kMast + 0.04, 0.5 * kForkliftLength, side - 0.13,
                     side - 0.01, 0.1, 0.14, "metal");
  }
  for (double height : {0.25, 0.6, 1.15, kHighest - 0.1}) {
    builder.AddBoard(kMast - 0.06, kMast + 0.04, -0.4, 0.4, height,
                     height + 0.08, "plastic_black");
  }
  if (random->IsTrue(0.75)) {
    builder.SetPlace(Eigen::Affine3d(
        Eigen::Translation3d(kMast + 0.06 + 0.5 * kPalletDepth, 0.0, -0.1)));
    AddPallet(PickLoad(random), random->Get(0.6, 1.3), &builder, random);
    builder.SetPlace(Eigen::Affine3d::Identity());
  }
  for (double side : {-1.0, 1.0}) {
    AddWheel(Vector3d(-0.05, side * 0.49, -0.27), 0.27, 0.2, &builder);
    AddWheel(Vector3d(-0.95, side * 0.44, -0.2), 0.2, 0.16, &builder);
  }
  return builder.Take();
}

}  // namespace projectairsim
}  // namespace microsoft
