// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Tests of the light that the surfaces in a building throw on each other

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "../src/world/model_builder.hpp"
#include "core_sim/math_utils.hpp"
#include "core_sim/world/world_generator.hpp"
#include "core_sim/world/world_light.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

using Eigen::Vector3d;
using Eigen::Vector3f;
using projectairsim::GeneratedWorld;
using projectairsim::ModelBuilder;
using projectairsim::WorldLamp;
using projectairsim::WorldLight;
using projectairsim::WorldMesh;

namespace {

void AddBox(const std::string& name, const Vector3d& low, const Vector3d& high,
            const std::string& material, GeneratedWorld* world) {
  ModelBuilder builder(name);
  builder.SetLargestPiece(0.5);
  builder.AddThinBox(0.5 * (low + high), high - low, material);
  world->things.emplace_back();
  world->things.back().name = name;
  world->things.back().model = static_cast<int>(world->models.size());
  world->models.push_back(builder.Take());
}

// A closed room of 6 x 4 x 3 m with walls of 20 cm. The floor is at 0.
GeneratedWorld MakeRoom(const std::string& material) {
  GeneratedWorld world;
  AddBox("Floor", {-3.2, -2.2, 0.0}, {3.2, 2.2, 0.2}, material, &world);
  AddBox("Ceiling", {-3.2, -2.2, -3.2}, {3.2, 2.2, -3.0}, material, &world);
  AddBox("South", {-3.2, -2.2, -3.0}, {-3.0, 2.2, 0.0}, material, &world);
  AddBox("North", {3.0, -2.2, -3.0}, {3.2, 2.2, 0.0}, material, &world);
  AddBox("West", {-3.2, -2.2, -3.0}, {3.2, -2.0, 0.0}, material, &world);
  AddBox("East", {-3.2, 2.0, -3.0}, {3.2, 2.2, 0.0}, material, &world);
  world.lamps.push_back({{0.5, 0.3, -2.9}, {1.0f, 0.5f, 0.1f}, 1000.0f, 1e6f});
  return world;
}

struct Part {
  Vector3d place, normal;
  double area;
  Vector3f light;
};

// All triangles of a thing
std::vector<Part> GetParts(const GeneratedWorld& world, const WorldLight& light,
                           int thing) {
  std::vector<Part> parts;
  const auto lights = light.GetLight(thing);
  size_t first = 0;
  for (const WorldMesh& mesh :
       world.models[world.things[thing].model].looks[0]) {
    for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
      const int* corners = &mesh.triangles[i];
      const Vector3f& a = mesh.points[corners[0]];
      const Vector3f& b = mesh.points[corners[1]];
      const Vector3f& c = mesh.points[corners[2]];
      const Vector3f across = (b - a).cross(c - a);
      parts.push_back(
          {((a + b + c) / 3.0f).cast<double>(),
           across.normalized().cast<double>(), 0.5 * across.norm(),
           (lights[first + corners[0]] + lights[first + corners[1]] +
            lights[first + corners[2]]) /
               3.0f});
    }
    first += mesh.points.size();
  }
  EXPECT_EQ(first, lights.size());
  return parts;
}

}  // namespace

TEST(WorldLamp, SendsAllOfItsLightIntoItsCone) {
  for (const float angle : {180.0f, 130.0f, 60.0f}) {
    WorldLamp lamp;
    lamp.lumens = 500.0f;
    lamp.angle = angle;
    double sum = 0.0;
    constexpr int kSteps = 100000;
    for (int i = 0; i < kSteps; ++i)
      sum += lamp.GetLight((i + 0.5f) / kSteps) * 2.0 * M_PI / kSteps;
    EXPECT_NEAR(sum, 500.0, 0.5);

    // Like a flat lamp, but with an edge
    const auto get = [&](float degrees) {
      return lamp.GetLight(std::cos(degrees * static_cast<float>(M_PI) / 180));
    };
    EXPECT_NEAR(get(0.25f * angle), get(0.0f) * std::cos(angle * M_PI / 720),
                0.001 * get(0.0f));
    EXPECT_NEAR(get(0.5f * angle + 0.1f), 0.0, 0.01);
    EXPECT_EQ(get(120.0f), 0.0f);
  }
}

// Of the light that gets to a surface, a share gets to the next one, and so on.
// All of that together is what the lamp sends out times share / (1 - share).
TEST(WorldLight, LosesNothingInAClosedRoom) {
  const struct {
    std::string material;
    Vector3f share;
    float angle;
  } kRooms[] = {{"plaster", {0.70f, 0.67f, 0.62f}, 180.0f},
                {"metal", {0.25f, 0.25f, 0.25f}, 180.0f},
                {"plaster", {0.70f, 0.67f, 0.62f}, 120.0f}};
  for (const auto& [material, share, angle] : kRooms) {
    GeneratedWorld room = MakeRoom(material);
    room.lamps[0].angle = angle;
    const WorldLight light(room);
    const Eigen::AlignedBox3d inside(Vector3d(-3.01, -2.01, -3.01),
                                     Vector3d(3.01, 2.01, 0.01));
    Vector3f sum = Vector3f::Zero();
    double area = 0.0;
    for (int thing = 0; thing < 6; ++thing) {
      for (const Part& part : GetParts(room, light, thing)) {
        // Without the parts inside of walls and the outer sides
        if (!inside.contains(part.place) ||
            part.normal.dot(Vector3d(0, 0, -1.5) - part.place) < 0.0) {
          continue;
        }
        sum += static_cast<float>(part.area) * part.light;
        area += part.area;
      }
    }
    EXPECT_NEAR(area, 2 * (6 * 4 + 6 * 3 + 4 * 3), 12.0);
    const double true_area = 2 * (6 * 4 + 6 * 3 + 4 * 3);
    for (int color = 0; color < 3; ++color) {
      const double expected = 1000.0 * room.lamps[0].color[color] *
                              share[color] / (1.0 - share[color]) / true_area;
      EXPECT_NEAR(sum[color] / area, expected, 0.05 * expected)
          << material << ", color " << color << ", angle " << angle;
    }
  }
}

// The floor also reaches under the walls. It must not get dark towards them.
TEST(WorldLight, HasNoDarkEdges) {
  const GeneratedWorld room = MakeRoom("plaster");
  const WorldLight light(room);
  const auto lights = light.GetLight(0);
  const WorldMesh& floor = room.models[0].looks[0][0];
  float least = 1e6f, most = 0.0f;
  for (size_t i = 0; i < floor.points.size(); ++i) {
    if (floor.normals[i].z() > -0.5f) continue;
    least = std::min(least, lights[i].x());
    most = std::max(most, lights[i].x());
  }
  EXPECT_GT(least, 0.6f * most);
}

// The ceilings of real rooms have nothing on them, so close points are about as
// bright
TEST(WorldLight, HasEvenCeilings) {
  for (int seed = 1; seed < 5; ++seed) {
    const GeneratedWorld world = projectairsim::MakeWorld(
        {{"type", "rooms"}, {"seed", seed}, {"difficulty", 0.3 * seed - 0.3}},
        {}, 0.9);
    const WorldLight light(world);
    for (size_t thing = 0; thing < world.things.size(); ++thing) {
      if (world.things[thing].name.compare(0, 7, "Ceiling") != 0) continue;
      const auto lights = light.GetLight(static_cast<int>(thing));
      const WorldMesh& mesh =
          world.models[world.things[thing].model].looks[0][0];
      for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
        const int* corners = &mesh.triangles[i];
        if (mesh.normals[corners[0]].z() < 0.5f) continue;  // the upper side
        const auto [least, most] =
            std::minmax({lights[corners[0]].x(), lights[corners[1]].x(),
                         lights[corners[2]].x()});
        const Vector3f place = mesh.points[corners[0]];
        ASSERT_GE(least, 0.4f * most - 1.0f)
            << world.things[thing].name << " at " << place.transpose()
            << " with seed " << seed;
      }
    }
  }
}

// In a second room without a lamp, there is only light if a door is open
TEST(WorldLight, GetsAroundCornersButNotThroughWalls) {
  for (bool is_open : {false, true}) {
    GeneratedWorld world = MakeRoom("plaster");
    // Like in the worlds with rooms, no triangle of the floor reaches from one
    // side of this wall to the other
    AddBox("Middle", {-0.35, -2.0, -3.0}, {-0.15, is_open ? 1.0 : 2.0, 0.0},
           "plaster", &world);
    const WorldLight light(world);
    const float bright = light.GetLightAt({2.0, 0.0, -1.5}).col(0).x();
    const float dark = light.GetLightAt({-2.0, 0.0, -1.5}).col(0).x();
    EXPECT_GT(bright, 10.0f);
    if (is_open) {
      EXPECT_GT(dark, 0.03f * bright);
      EXPECT_LT(dark, 0.5f * bright);
    } else {
      EXPECT_EQ(dark, 0.0f);
    }
  }
}

// What a robot gets is what a box in its place would get
TEST(WorldLight, KnowsTheLightInBetween) {
  GeneratedWorld world = MakeRoom("wood");
  const Vector3d place(-1.5, -0.8, -1.2), half(0.05, 0.05, 0.05);
  const auto around = WorldLight(world).GetLightAt(place);
  AddBox("Box", place - half, place + half, "metal", &world);
  const WorldLight light(world);
  int sides = 0;
  for (const Part& part :
       GetParts(world, light, static_cast<int>(world.things.size()) - 1)) {
    const Vector3f expected =
        around.col(0) + around.rightCols<3>() * part.normal.cast<float>();
    ++sides;
    for (int color = 0; color < 3; ++color) {
      EXPECT_NEAR(part.light[color], expected[color], 0.2f * around(color, 0))
          << "side to " << part.normal.transpose();
    }
  }
  EXPECT_EQ(sides, 12);
  // The floor is brighter than the ceiling
  EXPECT_GT(around(0, 3), 0.1f * around(0, 0));
}

// From farther away, a thing has fewer points. They are as bright.
TEST(WorldLight, LightsAllLooks) {
  GeneratedWorld world = MakeRoom("plaster");
  AddBox("Box", {1.0, -1.0, -1.0}, {1.6, -0.4, -0.4}, "metal", &world);
  auto& looks = world.models.back().looks;
  looks.push_back(looks[0]);
  looks[1][0].material = "wood";
  const WorldLight light(world);
  const int box = static_cast<int>(world.things.size()) - 1;
  const auto close = light.GetLight(box, 0), far_away = light.GetLight(box, 1);
  ASSERT_EQ(close.size(), far_away.size());
  for (size_t i = 0; i < close.size(); ++i)
    EXPECT_NEAR(far_away[i].x(), close[i].x(), 0.3f * close[i].x());
}

// Nobody would see anything on the floor if a camera were set for that light
TEST(WorldLight, IsNotBrighterBecauseOfThingsCloseToALamp) {
  GeneratedWorld world;
  AddBox("Floor", {-6.0, -6.0, 0.0}, {6.0, 6.0, 0.2}, "concrete", &world);
  world.lamps.push_back({{0.0, 0.0, -7.0}, {1.0f, 1.0f, 1.0f}, 20000.0f, 1e6f});
  const float before = WorldLight(world).GetBrightness();
  EXPECT_GT(before, 0.0f);
  for (const double south : {-5.0, 1.0})
    AddBox("Shelf", {south, -3.0, -4.1}, {south + 4.0, 3.0, -4.0}, "wood",
           &world);
  EXPECT_NEAR(WorldLight(world).GetBrightness(), before, 0.25f * before);
}

TEST(WorldLight, IsTheSameEveryTime) {
  const GeneratedWorld world = projectairsim::MakeWorld(
      {{"type", "rooms"}, {"seed", 3}, {"turns", 1}}, {}, 0.9);
  const WorldLight a(world), b(world);
  EXPECT_EQ(a.GetBrightness(), b.GetBrightness());
  for (int thing = 0; thing < static_cast<int>(world.things.size()); ++thing)
    ASSERT_EQ(a.GetLight(thing), b.GetLight(thing));
}
