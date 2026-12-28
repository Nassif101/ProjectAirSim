// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "vehicle_models.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "core_sim/math_utils.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector3d;

// Corners in a plane across the vehicle
using Section = std::vector<Vector3d>;

// A cut through a car: how far it goes to the sides at three heights, in m
struct Cut {
  double north;
  double low, low_side;
  double middle, middle_side;
  double high, high_side;
};

Section ToSection(const Cut& cut) {
  return {{cut.north, -cut.low_side, -cut.low},
          {cut.north, cut.low_side, -cut.low},
          {cut.north, cut.middle_side, -cut.middle},
          {cut.north, cut.high_side, -cut.high},
          {cut.north, -cut.high_side, -cut.high},
          {cut.north, -cut.middle_side, -cut.middle}};
}

// A closed body through some sections, from the back to the front
void AddHull(const std::vector<Section>& sections, const std::string& material,
             ModelBuilder* builder) {
  const size_t corners = sections[0].size();
  std::vector<Vector3d> all;
  for (size_t i = 0; i < sections.size(); ++i) {
    all.insert(all.end(), sections[i].begin(), sections[i].end());
    if (i == 0) continue;
    const Section &back = sections[i - 1], &front = sections[i];
    for (size_t k = 0; k < corners; ++k) {
      const size_t next = (k + 1) % corners;
      // Such a side can be a bit twisted, but triangles are always flat
      builder->AddSide({back[k], front[k], front[next]}, material);
      builder->AddSide({back[k], front[next], back[next]}, material);
    }
  }
  builder->AddSide(sections.front(), material);
  builder->AddSide({sections.back().rbegin(), sections.back().rend()},
                   material);
  builder->AddSolid(all);
}

struct CarShape {
  double length, width;     // m
  double hood, belt, roof;  // m, heights. The windows start at the belt.
  // m from the front: the lower and the upper end of the windshield, and the
  // same for the window at the back
  double front_low, front_high, back_high, back_low;
  double wheel;  // m, radius
};

void AddCarBody(const CarShape& shape, const std::string& paint,
                ModelBuilder* builder) {
  const double front = 0.5 * shape.length, back = -front;
  const double side = 0.5 * shape.width;
  const double windshield = front - shape.front_low;
  const Cut cuts[] = {
      {back, 0.34, 0.74 * side, 0.60, 0.80 * side, shape.belt - 0.12,
       0.72 * side},
      {back + 0.15, 0.24, 0.90 * side, 0.62, 0.97 * side, shape.belt - 0.02,
       0.85 * side},
      {back + 0.8, 0.20, 0.94 * side, 0.66, side, shape.belt, 0.88 * side},
      {windshield, 0.20, 0.94 * side, 0.66, side, shape.belt, 0.88 * side},
      {front - 0.35, 0.20, 0.92 * side, 0.60, 0.96 * side, shape.hood,
       0.80 * side},
      {front - 0.06, 0.26, 0.82 * side, 0.50, 0.88 * side, shape.hood - 0.10,
       0.72 * side},
      {front, 0.34, 0.74 * side, 0.46, 0.80 * side, shape.hood - 0.18,
       0.66 * side}};
  std::vector<Section> sections;
  for (const Cut& cut : cuts) sections.push_back(ToSection(cut));
  AddHull(sections, paint, builder);

  // The windows are four flat sides that lean towards the roof
  const double low_side = 0.86 * side, high_side = 0.70 * side;
  const double norths[] = {windshield, front - shape.front_high,
                           front - shape.back_high, front - shape.back_low};
  const auto get_corner = [&](int i, double to_side) {
    const bool is_high = i == 1 || i == 2;
    return Vector3d(norths[i], to_side * (is_high ? high_side : low_side),
                    is_high ? -shape.roof : 0.02 - shape.belt);
  };
  std::vector<Vector3d> cabin;
  for (double to_side : {-1.0, 1.0})
    for (int i = 0; i < 4; ++i) cabin.push_back(get_corner(i, to_side));
  builder->AddSide({cabin[0], cabin[1], cabin[5], cabin[4]}, "window");
  builder->AddSide({cabin[3], cabin[7], cabin[6], cabin[2]}, "window");
  builder->AddSide({cabin[0], cabin[3], cabin[2], cabin[1]}, "window");
  builder->AddSide({cabin[4], cabin[5], cabin[6], cabin[7]}, "window");
  builder->AddSolid(cabin);
  for (double to_side : {-1.0, 1.0}) {
    builder->AddTube({get_corner(0, to_side), get_corner(1, to_side),
                      get_corner(2, to_side), get_corner(3, to_side)},
                     {0.035, 0.035, 0.035, 0.035}, 6, paint);
    const double between = 0.5 * (norths[1] + norths[2]);
    builder->AddTube({Vector3d(between, to_side * low_side, -shape.belt),
                      Vector3d(between, to_side * high_side, -shape.roof)},
                     {0.035, 0.035}, 6, paint);
  }
  const double roof = norths[1] - norths[2];
  builder->AddThinBox(
      Vector3d(0.5 * (norths[1] + norths[2]), 0.0, -shape.roof - 0.012),
      Vector3d(roof + 0.03, 2.0 * high_side + 0.03, 0.05), paint);

  for (double to_side : {-1.0, 1.0}) {
    builder->AddThinBox(
        Vector3d(front - 0.05, to_side * 0.56 * side, 0.12 - shape.hood),
        Vector3d(0.08, 0.3 * side, 0.1), "plastic_white");
    builder->AddThinBox(
        Vector3d(back + 0.06, to_side * 0.66 * side, 0.22 - shape.belt),
        Vector3d(0.1, 0.24 * side, 0.12), "book_red");
    for (double north : {-0.5 * kCarWheelbase, 0.5 * kCarWheelbase}) {
      // It is dark around the wheel, but not below the car
      std::vector<Vector3d> arch;
      for (int i = 0; i <= 12; ++i) {
        const double angle = M_PI * (i - 1.0) / 10.0;
        const double radius = shape.wheel + 0.06;
        arch.emplace_back(north + radius * std::cos(angle),
                          to_side * (side + 0.004),
                          -shape.wheel - radius * std::sin(angle));
      }
      if (to_side > 0.0) std::reverse(arch.begin(), arch.end());
      builder->AddPrism(arch, -to_side * 0.2 * kEast, "plastic_black");
    }
  }
  builder->AddThinBox(Vector3d(front - 0.02, 0.0, -0.4),
                      Vector3d(0.06, 0.52, 0.11), "plastic_white");
  builder->AddThinBox(Vector3d(back + 0.02, 0.0, -0.5),
                      Vector3d(0.06, 0.52, 0.11), "plastic_white");
}

void AddCarWheels(const CarShape& shape, ModelBuilder* builder) {
  constexpr double kWidth = 0.21;  // m
  const double side = 0.5 * shape.width - 0.093;
  for (double to_side : {-side, side}) {
    for (double north : {-0.5 * kCarWheelbase, 0.5 * kCarWheelbase}) {
      const Vector3d center(north, to_side, -shape.wheel);
      const Vector3d half = 0.5 * kWidth * kEast;
      builder->AddSolidCone(center - half, shape.wheel, center + half,
                            shape.wheel);
      AddWheel(center, shape.wheel, kWidth, builder);
    }
  }
}

}  // namespace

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

WorldModel MakeCar(WorldRandom* random) {
  const CarShape shapes[] = {
      // With a trunk, without one, and a higher one
      {4.5, 1.80, 0.74, 0.92, 1.42, 1.25, 2.00, 3.30, 4.00, 0.32},
      {4.1, 1.76, 0.76, 0.95, 1.47, 1.05, 1.75, 3.60, 4.02, 0.32},
      {4.6, 1.90, 0.94, 1.08, 1.68, 1.30, 1.95, 4.10, 4.52, 0.36}};
  const char* const kPaints[] = {"paint_white",   "paint_gray", "paint_blue",
                                 "plastic_black", "paint_red",  "paint_green",
                                 "paint_white"};
  ModelBuilder builder("Car");
  const CarShape& shape = shapes[random->GetInt(0, 2)];
  AddCarBody(shape, kPaints[random->GetInt(0, 6)], &builder);
  AddCarWheels(shape, &builder);
  return builder.Take();
}

WorldModel MakeVan(WorldRandom* random) {
  const char* const kPaints[] = {"paint_white", "paint_white", "paint_yellow",
                                 "paint_blue", "paint_red"};
  ModelBuilder builder("Van");
  const std::string paint = kPaints[random->GetInt(0, 4)];
  const CarShape shape = {5.16, 1.94, 0.98, 1.18, 2.2,
                          0.75, 1.45, 5.0,  5.12, 0.35};
  AddCarBody(shape, paint, &builder);
  // Behind the seats it has walls in front of the windows
  const double side = 0.5 * shape.width + 0.01;
  for (double to_side : {-side, side}) {
    std::vector<Vector3d> wall = {{-2.44, 0.88 * to_side, -1.18},
                                  {0.1, 0.88 * to_side, -1.18},
                                  {0.1, 0.72 * to_side, -2.2},
                                  {-2.40, 0.72 * to_side, -2.2}};
    if (to_side < 0.0) std::reverse(wall.begin(), wall.end());
    builder.AddSide(wall, paint);
  }
  AddCarWheels(shape, &builder);
  return builder.Take();
}

WorldModel MakeTractor(WorldRandom* random) {
  const char* const kPaints[] = {"paint_green", "paint_red", "paint_blue"};
  const std::string paint = kPaints[random->GetInt(0, 2)];
  constexpr double kBack = -0.95, kFront = 1.35;  // m, where its wheels are
  ModelBuilder builder("Tractor");
  builder.AddBoard(-1.3, 1.5, -0.28, 0.28, 0.45, 0.85, "plastic_gray");
  // The hood with its grill, the exhaust and the lights
  builder.AddBoard(0.25, 1.95, -0.36, 0.36, 0.85, 1.5, paint);
  builder.AddThinBox(Vector3d(1.95, 0.0, -1.15), Vector3d(0.04, 0.56, 0.5),
                     "plastic_black");
  for (double side : {-0.2, 0.2})
    builder.AddThinBox(Vector3d(1.97, side, -1.3), Vector3d(0.04, 0.14, 0.1),
                       "plastic_white");
  builder.AddPost(Vector3d(0.9, 0.3, -1.4), Vector3d(0.9, 0.3, -2.4), 0.04, 8,
                  "metal");
  // The cabin is almost all glass
  builder.AddBoard(-1.15, 0.25, -0.62, 0.62, 0.95, 1.35, paint);
  builder.AddBoard(-1.1, 0.2, -0.58, 0.58, 1.35, 2.45, "window");
  for (double north : {-1.1, 0.2})
    for (double side : {-0.58, 0.58})
      builder.AddPost(Vector3d(north, side, -1.3), Vector3d(north, side, -2.5),
                      0.04, 6, "plastic_black");
  builder.AddBoard(-1.25, 0.35, -0.7, 0.7, 2.45, 2.58, paint);
  // Fenders over the large wheels
  for (double side : {-1.0, 1.0}) {
    builder.AddBoard(kBack - 0.6, kBack + 0.6,
                     std::min(side * 0.64, side * 1.1),
                     std::max(side * 0.64, side * 1.1), 1.68, 1.73, paint);
    builder.AddSolidCone(Vector3d(kBack, side * 0.63, -0.82), 0.82,
                         Vector3d(kBack, side * 1.09, -0.82), 0.82);
    builder.AddSolidCone(Vector3d(kFront, side * 0.6, -0.5), 0.5,
                         Vector3d(kFront, side * 0.94, -0.5), 0.5);
  }
  for (double side : {-1.0, 1.0}) {
    AddWheel(Vector3d(kBack, side * 0.86, -0.82), 0.82, 0.46, &builder);
    AddWheel(Vector3d(kFront, side * 0.77, -0.5), 0.5, 0.34, &builder);
  }
  return builder.Take();
}

WorldModel Park(WorldModel vehicle) {
  std::vector<WorldMesh>& look = vehicle.looks[0];
  for (const WorldPart& part : vehicle.parts) {
    for (const WorldMesh& mesh : part.look) {
      const auto same =
          std::find_if(look.begin(), look.end(), [&](const WorldMesh& other) {
            return other.material == mesh.material;
          });
      if (same == look.end()) {
        look.push_back(mesh);
        continue;
      }
      const int before = static_cast<int>(same->points.size());
      for (int point : mesh.triangles)
        same->triangles.push_back(before + point);
      same->points.insert(same->points.end(), mesh.points.begin(),
                          mesh.points.end());
      same->normals.insert(same->normals.end(), mesh.normals.begin(),
                           mesh.normals.end());
      same->picture_places.insert(same->picture_places.end(),
                                  mesh.picture_places.begin(),
                                  mesh.picture_places.end());
    }
  }
  vehicle.parts.clear();
  return vehicle;
}

}  // namespace projectairsim
}  // namespace microsoft
