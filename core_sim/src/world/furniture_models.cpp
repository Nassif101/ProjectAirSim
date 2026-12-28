// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "furniture_models.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "core_sim/math_utils.hpp"
#include "model_builder.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;

void AddLegs(const Vector2d& size, double height, double thickness,
             const std::string& material, ModelBuilder* builder) {
  for (double north : {-1.0, 1.0}) {
    for (double east : {-1.0, 1.0}) {
      const double x = north * (0.5 * size.x() - thickness);
      const double y = east * (0.5 * size.y() - thickness);
      const double half = 0.5 * thickness;
      builder->AddBoard(x - half, x + half, y - half, y + half, 0.0, height,
                        material);
    }
  }
}

std::string PickWood(WorldRandom* random) {
  return random->IsTrue(0.5) ? "wood" : "wood_dark";
}

std::string PickFabric(WorldRandom* random) {
  const char* const kFabrics[] = {"fabric_gray", "fabric_blue", "fabric_red"};
  return kFabrics[random->GetInt(0, 2)];
}

}  // namespace

Furniture MakeTable(WorldRandom* random) {
  const double depth = random->Get(0.8, 1.0);
  const double width = random->Get(1.2, 2.0);
  const std::string wood = PickWood(random);
  const Vector2d size(depth, width);
  ModelBuilder builder("Table");
  AddLegs(size, 0.71, 0.06, wood, &builder);
  builder.AddBoard(-0.5 * depth, 0.5 * depth, -0.5 * width, 0.5 * width, 0.71,
                   0.75, wood);
  return {builder.Take(), size};
}

Furniture MakeChair(WorldRandom* random) {
  const double size = random->Get(0.42, 0.48), half = 0.5 * size;
  const std::string wood = PickWood(random);
  const std::string seat = random->IsTrue(0.5) ? PickFabric(random) : wood;
  ModelBuilder builder("Chair");
  AddLegs({size, size}, 0.43, 0.04, wood, &builder);
  builder.AddBoard(-half, half, -half, half, 0.43, 0.47, seat);
  builder.AddBoard(-half, -half + 0.03, -half, half, 0.55, 0.92, seat);
  for (double side : {-half + 0.02, half - 0.02}) {
    builder.AddBoard(-half, -half + 0.03, side - 0.02, side + 0.02, 0.47, 0.55,
                     wood);
  }
  return {builder.Take(), {size, size}};
}

Furniture MakeDesk(WorldRandom* random) {
  const double width = random->Get(1.2, 1.6), half = 0.5 * width;
  const std::string wood = PickWood(random);
  ModelBuilder builder("Desk");
  builder.AddBoard(-0.35, 0.35, -half, half, 0.72, 0.75, wood);
  builder.AddBoard(-0.33, 0.33, -half, -half + 0.03, 0.0, 0.72, wood);
  builder.AddBoard(-0.33, 0.3, half - 0.42, half, 0.05, 0.72, wood);
  // A screen, a keyboard and a stack of paper
  builder.AddBoard(-0.2, -0.17, -0.3, 0.3, 0.87, 1.22, "plastic_black");
  builder.AddBoard(-0.22, -0.18, -0.03, 0.03, 0.75, 0.95, "plastic_black");
  builder.AddBoard(-0.27, -0.09, -0.12, 0.12, 0.75, 0.765, "plastic_black");
  builder.AddBoard(0.05, 0.19, -0.22, 0.22, 0.75, 0.77, "plastic_black");
  const double paper = random->Get(0.02, 0.12);
  builder.AddBoard(-0.1, 0.2, half - 0.35, half - 0.14, 0.75, 0.75 + paper,
                   "paper");
  return {builder.Take(), {0.7, width}};
}

Furniture MakeShelf(WorldRandom* random) {
  const double width = random->Get(0.8, 1.2), half = 0.5 * width;
  const double height = random->Get(1.6, 2.1);
  const std::string wood = PickWood(random);
  constexpr double kBoard = 0.025;  // m thick
  ModelBuilder builder("Shelf");
  builder.AddBoard(-0.16, 0.16, -half, -half + kBoard, 0.0, height, wood);
  builder.AddBoard(-0.16, 0.16, half - kBoard, half, 0.0, height, wood);
  builder.AddBoard(-0.16, -0.15, -half + kBoard, half - kBoard, 0.0, height,
                   wood);
  const int boards = static_cast<int>(height / 0.36);
  const double between = (height - kBoard) / boards;
  for (int i = 0; i <= boards; ++i) {
    const double low = i * between;
    builder.AddBoard(-0.15, 0.16, -half + kBoard, half - kBoard, low,
                     low + kBoard, wood);
    if (i == boards) break;
    // Books, with some space left. One solid is enough for all of them.
    const double start = -half + kBoard + 0.01;
    double place = start;
    const double end = place + random->Get(0.2, 0.95) * (width - 0.1);
    while (place < end) {
      const double thick = random->Get(0.04, 0.16);
      const double tall = random->Get(0.55, 0.85) * (between - kBoard);
      const char* const kBooks[] = {"book_red", "book_blue", "book_green",
                                    "paper"};
      const char* const book = kBooks[random->GetInt(0, 3)];
      const double next = std::min(place + thick, half - kBoard);
      builder.AddThinBox(
          Vector3d(-0.025, 0.5 * (place + next), -(low + kBoard + 0.5 * tall)),
          Vector3d(0.21, next - place, tall), book);
      place = next + 0.004;
      if (place > half - kBoard - 0.05) break;
    }
    const double tall = 0.7 * (between - kBoard);
    builder.AddSolidBox(
        Vector3d(-0.025, 0.5 * (start + place), -(low + kBoard + 0.5 * tall)),
        Vector3d(0.21, place - start, tall));
  }
  return {builder.Take(), {0.32, width}};
}

Furniture MakeSofa(WorldRandom* random) {
  const double width = random->Get(1.6, 2.2), half = 0.5 * width;
  const std::string fabric = PickFabric(random);
  ModelBuilder builder("Sofa");
  builder.AddBoard(-0.45, 0.45, -half, half, 0.06, 0.28, fabric);
  builder.AddBoard(-0.45, -0.22, -half, half, 0.28, 0.82, fabric);
  builder.AddBoard(-0.22, 0.45, -half, -half + 0.18, 0.28, 0.6, fabric);
  builder.AddBoard(-0.22, 0.45, half - 0.18, half, 0.28, 0.6, fabric);
  builder.AddBoard(-0.22, 0.44, -half + 0.19, -0.005, 0.28, 0.44, fabric);
  builder.AddBoard(-0.22, 0.44, 0.005, half - 0.19, 0.28, 0.44, fabric);
  AddLegs({0.86, width - 0.04}, 0.06, 0.05, "wood_dark", &builder);
  return {builder.Take(), {0.9, width}};
}

Furniture MakeCabinet(WorldRandom* random) {
  const double width = random->Get(0.8, 1.2), half = 0.5 * width;
  const double height = random->Get(0.8, 1.9);
  const bool is_white = random->IsTrue(0.5);
  const std::string board = is_white ? "plastic_white" : PickWood(random);
  ModelBuilder builder("Cabinet");
  builder.AddBoard(-0.225, 0.2, -half, half, 0.0, height, board);
  for (double side : {-1.0, 1.0}) {  // its doors
    const double middle = 0.5 * side * half;
    const double wide = 0.5 * half - 0.006;
    builder.AddBoard(0.2, 0.22, middle - wide, middle + wide, 0.05,
                     height - 0.01, board);
    const double handle = side * 0.05;
    builder.AddBoard(0.22, 0.235, handle - 0.008, handle + 0.008,
                     0.5 * height - 0.08, 0.5 * height + 0.08, "metal");
  }
  return {builder.Take(), {0.46, width}};
}

Furniture MakePlant(WorldRandom* random) {
  const double height = random->Get(0.9, 1.6);
  ModelBuilder builder("Plant");
  builder.AddTube({Vector3d::Zero(), 0.32 * kUpwards}, {0.13, 0.17}, 14,
                  "ceramic", "soil");
  builder.AddSolidCone(Vector3d::Zero(), 0.13, 0.32 * kUpwards, 0.17);
  std::vector<Vector3d> leaves;
  for (int i = 0; i < 16; ++i) {
    const double heading = 2.4 * i + random->Get(-0.3, 0.3);
    const double steep = random->Get(0.6, 2.4);
    const Vector3d along =
        (GetHeading(heading) + steep * kUpwards).normalized();
    const double size = random->Get(0.55, 1.0) * (height - 0.3);
    const Vector3d base = 0.3 * kUpwards;
    const Vector3d to_tip =
        std::min(size, 0.42 / along.head<2>().norm()) * along;
    builder.AddLeaf(base, to_tip, 0.22 * size * GetAcross(along),
                    (along + kUpwards).normalized(), "leaves");
    leaves.push_back(base);
    leaves.push_back(base + 0.4 * to_tip);
  }
  builder.AddSolidAround(leaves);
  Furniture plant = {builder.Take(), Vector2d::Zero()};
  // As far as the leaves get to any side
  for (const WorldMesh& mesh : plant.model.looks[0])
    for (const Eigen::Vector3f& point : mesh.points)
      plant.size =
          plant.size.cwiseMax(2.0 * point.head<2>().cast<double>().cwiseAbs());
  return plant;
}

Furniture MakeBoxes(WorldRandom* random) {
  const double depth = random->Get(0.3, 0.5), width = random->Get(0.35, 0.6);
  ModelBuilder builder("Boxes");
  double low = 0.0;
  for (int i = random->GetInt(1, 3); i > 0; --i) {
    const double high = low + random->Get(0.22, 0.4);
    const double turn = low > 0.0 ? random->Get(-0.2, 0.2) : 0.0;
    builder.SetPlace(
        Eigen::Affine3d(Eigen::AngleAxisd(turn, Vector3d::UnitZ())));
    const double part = low > 0.0 ? 0.85 : 1.0;
    builder.AddBoard(-0.5 * part * depth, 0.5 * part * depth,
                     -0.5 * part * width, 0.5 * part * width, low, high,
                     "cardboard");
    low = high;
  }
  return {builder.Take(), {depth, width}};
}

Furniture MakeBin(WorldRandom* random) {
  const double height = random->Get(0.35, 0.6), radius = 0.4 * height;
  const char* const material = random->IsTrue(0.5) ? "metal" : "plastic_black";
  ModelBuilder builder("Basket");
  builder.AddPost(Vector3d::Zero(), height * kUpwards, radius, 16, material);
  return {builder.Take(), {2.0 * radius, 2.0 * radius}};
}

WorldModel MakeCeilingLamp(double wire) {
  ModelBuilder builder("Lamp");
  builder.AddBox(Vector3d(0.0, 0.0, 0.02), Vector3d(0.62, 0.62, 0.04),
                 "plastic_white");
  builder.AddThinBox(Vector3d(0.0, 0.0, 0.042), Vector3d(0.56, 0.56, 0.006),
                     "lamp");
  for (double side : {-0.25, 0.25}) {
    if (wire == 0.0) break;
    builder.AddBox(Vector3d(0.0, side, -0.5 * wire),
                   Vector3d(0.012, 0.012, wire), "metal");
  }
  return builder.Take();
}

}  // namespace projectairsim
}  // namespace microsoft
