// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "core_sim/rays/surroundings.hpp"
#include "core_sim/world/generated_world.hpp"
#include "core_sim/world/world_generator.hpp"
#include "core_sim/world/world_surfaces.hpp"
#include "gtest/gtest.h"
#include "world/leaf_pictures.hpp"
#include "world/model_builder.hpp"
#include "world/world_materials.hpp"

namespace projectairsim = microsoft::projectairsim;

using Eigen::Vector3d;
using Eigen::Vector3f;
using projectairsim::GeneratedWorld;
using projectairsim::HiddenThings;
using projectairsim::ModelBuilder;
using projectairsim::MoverStep;
using projectairsim::Ray;
using projectairsim::RayHit;
using projectairsim::Surroundings;
using projectairsim::WorldMesh;
using projectairsim::WorldModel;
using projectairsim::WorldSurfaces;
using projectairsim::WorldThing;

namespace {

const Vector3d kNorth = Vector3d::UnitX(), kEast = Vector3d::UnitY(),
               kDown = Vector3d::UnitZ();

void AddThing(const std::string& name, WorldModel model, const Vector3d& place,
              GeneratedWorld* world) {
  WorldThing thing;
  thing.name = name;
  thing.place = place;
  thing.model = static_cast<int>(world->models.size());
  world->things.push_back(thing);
  world->models.push_back(std::move(model));
}

WorldModel MakeBox(const Vector3d& center, const Vector3d& size,
                   const std::string& material) {
  ModelBuilder builder("Box");
  builder.AddThinBox(center, size, material);
  return builder.Take();
}

// Looks at a world like a sensor does
class Viewer {
 public:
  explicit Viewer(GeneratedWorld world,
                  WorldSurfaces::GetMoverStep get_step = nullptr)
      : world_(std::make_shared<GeneratedWorld>(std::move(world))) {
    surroundings_.Add(std::make_shared<WorldSurfaces>(
        world_, std::move(get_step), &surroundings_.GetThings()));
  }

  std::vector<RayHit> Look(const std::vector<Ray>& rays) {
    return surroundings_.Look(rays, &hidden_);
  }

  RayHit Look(const Vector3d& from, const Vector3d& direction,
              double still_to_come = 0.0) {
    Ray ray;
    ray.from = from;
    ray.direction = direction.normalized();
    ray.farthest = 200.0;
    ray.still_to_come = still_to_come;
    return Look({ray})[0];
  }

  std::string GetName(const RayHit& hit) const {
    return surroundings_.GetThings().GetName(hit.thing);
  }

  void Hide(const std::string& name) { hidden_ = HiddenThings({name}); }

  const GeneratedWorld& GetWorld() const { return *world_; }

 private:
  std::shared_ptr<const GeneratedWorld> world_;
  Surroundings surroundings_;
  HiddenThings hidden_;
};

float GetInfrared(const std::string& material) {
  return projectairsim::GetMaterial(material).infrared;
}

}  // namespace

TEST(WorldMaterials, KnowAllThatWorldsUse) {
  std::set<std::string> used;
  for (const std::string& type : projectairsim::GetWorldTypes()) {
    for (double difficulty : {0.2, 0.9}) {
      const GeneratedWorld world = projectairsim::MakeWorld(
          {{"type", type}, {"seed", 3}, {"difficulty", difficulty}}, {}, 0.9);
      used.insert(world.ground.materials.begin(), world.ground.materials.end());
      for (const WorldModel& model : world.models) {
        for (const auto& look : model.looks)
          for (const WorldMesh& mesh : look) used.insert(mesh.material);
        for (const auto& part : model.parts)
          for (const WorldMesh& mesh : part.look) used.insert(mesh.material);
      }
    }
  }
  EXPECT_GT(used.size(), 40u);
  for (const std::string& name : used) {
    EXPECT_TRUE(projectairsim::HasMaterial(name)) << name;
    EXPECT_GT(GetInfrared(name), 0.0f) << name;
    EXPECT_LE(GetInfrared(name), 1.0f) << name;
  }
  EXPECT_FALSE(projectairsim::HasMaterial("gold"));
  EXPECT_GT(GetInfrared("gold"), 0.0f);
}

TEST(WorldSurfaces, TellWhatIsThere) {
  GeneratedWorld world;
  AddThing("Crate", MakeBox({0, 0, -0.5}, {1, 1, 1}, "wood"), {5, 0, 0},
           &world);
  // Twice as large and turned by 30 degrees
  AddThing("Tyre", MakeBox({0, 0, -0.5}, {1, 1, 1}, "plastic_black"),
           {0, 10, 0}, &world);
  world.things.back().size = 2.0;
  world.things.back().turn = Eigen::AngleAxisd(M_PI / 6, kDown);
  Viewer viewer(std::move(world));

  RayHit hit = viewer.Look({0, 0.2, -0.3}, kNorth);
  EXPECT_EQ(viewer.GetName(hit), "Crate");
  EXPECT_NEAR(hit.distance, 4.5, 1e-5);
  EXPECT_LT((hit.normal + kNorth.cast<float>()).norm(), 1e-5f);
  EXPECT_FLOAT_EQ(hit.reflectivity, GetInfrared("wood"));

  hit = viewer.Look({0, 0, -1.5}, kEast);
  EXPECT_EQ(viewer.GetName(hit), "Tyre");
  EXPECT_NEAR(hit.distance, 10.0 - 1.0 / std::cos(M_PI / 6), 1e-5);
  const Vector3f normal(std::sin(M_PI / 6), -std::cos(M_PI / 6), 0.0f);
  EXPECT_LT((hit.normal - normal).norm(), 1e-5f);
  EXPECT_FLOAT_EQ(hit.reflectivity, GetInfrared("plastic_black"));

  EXPECT_EQ(viewer.Look({0, 0, -2.1}, kEast).thing, -1);
  EXPECT_EQ(viewer.Look({0, 0, -0.5}, -kNorth).thing, -1);
  // From the inside there is nothing to be seen, as in pictures
  EXPECT_EQ(viewer.Look({5, 0, -0.5}, kNorth).thing, -1);

  viewer.Hide("Crate");
  EXPECT_EQ(viewer.Look({0, 0.2, -0.3}, kNorth).thing, -1);
  EXPECT_EQ(viewer.GetName(viewer.Look({0, 0, -1.5}, kEast)), "Tyre");
}

TEST(WorldSurfaces, LetLasersThroughGlass) {
  GeneratedWorld world;
  AddThing("Pane", MakeBox({0, 0, -1}, {0.01, 2, 2}, "glass"), {3, 0, 0},
           &world);
  AddThing("Wall", MakeBox({0, 0, -1}, {0.2, 2, 2}, "plaster"), {6, 0, 0},
           &world);
  Viewer viewer(std::move(world));
  const RayHit hit = viewer.Look({0, 0, -1}, kNorth);
  EXPECT_EQ(viewer.GetName(hit), "Wall");
  EXPECT_NEAR(hit.distance, 5.9, 1e-5);
}

TEST(WorldSurfaces, HaveLeavesWithHoles) {
  for (const std::string material : {"leaves", "needles"}) {
    GeneratedWorld world;
    ModelBuilder builder("Leaf");  // of 1 x 1 m, upright
    builder.AddLeaf(Vector3d::Zero(), -kDown, 0.5 * kEast, -kNorth, material);
    AddThing("Leaf", builder.Take(), {2, 0, 0}, &world);
    Viewer viewer(std::move(world));
    const uint64_t* picture = projectairsim::GetLeafPicture(material);
    ASSERT_NE(picture, nullptr);
    int count = 0;
    constexpr int kSide = 50;
    for (int i = 0; i < kSide * kSide; ++i) {
      const double right = (i % kSide + 0.5) / kSide;
      const double up = (i / kSide + 0.5) / kSide;
      const Vector3d place(0, right - 0.5, -up);
      const RayHit front = viewer.Look(place, kNorth);
      const RayHit back = viewer.Look({4, place.y(), place.z()}, -kNorth);
      ASSERT_EQ(front.thing, back.thing) << right << " " << up;
      if (front.thing < 0) continue;
      ++count;
      ASSERT_TRUE(front.is_leaf && back.is_leaf);
      ASSERT_NEAR(front.distance, 2.0, 1e-5);
      ASSERT_LT((front.normal + kNorth.cast<float>()).norm(), 1e-5f);
      ASSERT_LT((back.normal - kNorth.cast<float>()).norm(), 1e-5f);
    }
    // About as much as in the pictures
    EXPECT_NEAR(count, 0.48 * kSide * kSide, 0.06 * kSide * kSide) << material;
  }
  EXPECT_EQ(projectairsim::GetLeafPicture("bark"), nullptr);
}

// The stalk is at the lower edge in the middle, and the leaves are above it
TEST(WorldSurfaces, HaveLeavesTheRightWayUp) {
  const uint64_t* picture = projectairsim::GetLeafPicture("leaves");
  const auto count = [&](float low, float high, float left, float right) {
    int covered = 0;
    for (int i = 0; i < 1000; ++i) {
      const Eigen::Vector2f place(left + (right - left) * (i % 40 + 0.5f) / 40,
                                  low + (high - low) * (i / 40 + 0.5f) / 25);
      covered += projectairsim::IsCovered(picture, place);
    }
    return covered;
  };
  EXPECT_GT(count(0.0f, 0.05f, 0.4f, 0.6f), 0);
  EXPECT_EQ(count(0.0f, 0.05f, 0.0f, 0.4f), 0);
  EXPECT_EQ(count(0.0f, 0.05f, 0.6f, 1.0f), 0);
  EXPECT_GT(count(0.4f, 0.6f, 0.2f, 0.8f), 500);
}

TEST(WorldSurfaces, HaveTheirGroundAndAPlainAroundIt) {
  GeneratedWorld world;
  world.ground.place = {-10.0, -10.0};
  world.ground.step = 5.0;
  world.ground.count = 5;
  world.ground.materials = {"grass", "asphalt"};
  for (int north = 0; north < 5; ++north) {
    for (int east = 0; east < 5; ++east) {
      const bool is_edge = north % 4 == 0 || east % 4 == 0;
      world.ground.depths.push_back(is_edge ? 1.0f : 0.1f * north - 0.2f);
      world.ground.shares.push_back(north < 2 ? 255 : 51);
      world.ground.shares.push_back(north < 2 ? 0 : 204);
    }
  }
  Viewer viewer(world);
  const float grass = GetInfrared("grass"), asphalt = GetInfrared("asphalt");

  for (const Vector3d& from : std::vector<Vector3d>{
           {-3, 2, -5}, {3, 1, -5}, {-5, -5, -5}, {8, -7, -5}}) {
    const RayHit hit = viewer.Look(from, kDown);
    EXPECT_EQ(viewer.GetName(hit), "Ground");
    EXPECT_NEAR(hit.distance, 5.0 + world.ground.GetDepth(from.x(), from.y()),
                1e-5);
  }
  EXPECT_NEAR(viewer.Look({-5, 0, -5}, kDown).reflectivity, grass, 1e-5);
  const float both = 0.2f * grass + 0.8f * asphalt;
  EXPECT_NEAR(viewer.Look({2, 0, -5}, kDown).reflectivity, both, 1e-5);
  EXPECT_NEAR(viewer.Look({-2.5, 0, -5}, kDown).reflectivity,
              0.5f * (grass + both), 1e-5);

  // Beyond the edge
  const RayHit hit = viewer.Look({50, 30, -5}, {1, 0, 1});
  EXPECT_EQ(viewer.GetName(hit), "Ground");
  EXPECT_NEAR(hit.distance, 6.0 * std::sqrt(2.0), 1e-5);
  EXPECT_LT((hit.normal + kDown.cast<float>()).norm(), 1e-5f);
  EXPECT_FLOAT_EQ(hit.reflectivity, grass);
  EXPECT_EQ(viewer.Look({50, 30, 2}, -kDown).thing, -1);  // from below

  viewer.Hide("Ground");
  EXPECT_EQ(viewer.Look({50, 30, -5}, kDown).thing, -1);
  EXPECT_EQ(viewer.Look({0, 0, -5}, kDown).thing, -1);
}

// The plain is as low as the lowest ground, so here both are at the same place
TEST(WorldSurfaces, ShowFlatGroundAndNotThePlainInIt) {
  GeneratedWorld world;
  world.ground.place = {-10.0, -10.0};
  world.ground.step = 5.0;
  world.ground.count = 5;
  world.ground.materials = {"grass", "asphalt"};
  world.ground.depths.assign(25, 0.3f);
  for (int i = 0; i < 25; ++i) {
    world.ground.shares.push_back(0);
    world.ground.shares.push_back(255);
  }
  Viewer viewer(world);
  for (int i = 0; i < 1000; ++i) {
    const Vector3d from(0.007 * i, -0.003 * i, -1.1 - 0.003 * i);
    const RayHit hit = viewer.Look(from, {0.3, 0.001 * i, 1.0});
    ASSERT_NEAR(hit.reflectivity, GetInfrared("asphalt"), 1e-5) << i;
  }
  EXPECT_FLOAT_EQ(viewer.Look({20, 0, -5}, kDown).reflectivity,
                  GetInfrared("grass"));
}

namespace {

// A cart with a flag that goes around once per second
GeneratedWorld MakeWorldWithCart() {
  GeneratedWorld world;
  ModelBuilder builder("Cart");
  builder.AddThinBox({0, 0, -0.5}, {2, 1, 1}, "paint_red");
  projectairsim::WorldPart flag;
  flag.pivot = {0, 0, -1};
  flag.turns_per_s = 1.0;
  builder.AddPart(flag);
  builder.AddThinBox({1.0, 0, -1.5}, {2.0, 0.02, 1}, "fabric_blue");
  projectairsim::WorldPart wheel;
  wheel.pivot = {0, 1, -0.3};
  wheel.turns_per_m = 0.25;
  builder.AddPart(wheel);
  builder.AddThinBox({0.15, 1, -0.3}, {0.3, 0.1, 0.02}, "plastic_black");
  world.models.push_back(builder.Take());
  projectairsim::WorldMover cart;
  cart.name = "Cart";
  world.movers.push_back(cart);
  return world;
}

}  // namespace

TEST(WorldSurfaces, ShowMoversWhereTheyWereAtThatTime) {
  MoverStep step;
  step.place.start = {10, 0, 0};
  step.place.end = {11, 0, 0};
  step.start_time = 2.0;
  step.end_time = 2.1;
  Viewer viewer(MakeWorldWithCart(), [&](int mover) {
    EXPECT_EQ(mover, 0);
    return step;
  });
  const Vector3d from(0, 0, -0.5);
  RayHit hit = viewer.Look(from, kNorth);
  EXPECT_EQ(viewer.GetName(hit), "Cart");
  EXPECT_NEAR(hit.distance, 10.0, 1e-5);
  EXPECT_FLOAT_EQ(hit.reflectivity, GetInfrared("paint_red"));
  EXPECT_LT((hit.movement - Vector3f(1, 0, 0)).norm(), 1e-5f);
  EXPECT_NEAR(viewer.Look(from, kNorth, 0.5).distance, 9.5, 1e-5);
  EXPECT_NEAR(viewer.Look(from, kNorth, 1.0).distance, 9.0, 1e-5);

  // It turns to the side during the step, and its short side comes in front
  step.place.end = step.place.start;
  step.place.end_turn = Eigen::AngleAxisd(M_PI / 2, kDown);
  EXPECT_NEAR(viewer.Look(from, kNorth, 1.0).distance, 9.0, 1e-5);
  hit = viewer.Look(from, kNorth);
  EXPECT_NEAR(hit.distance, 9.5, 1e-5);
  // What is in front now was on its right side before
  EXPECT_LT((hit.movement - Vector3f(-0.5, -0.5, 0)).norm(), 1e-5f);
  hit = viewer.Look({0, 0.2, -0.5}, kNorth, 0.5);
  EXPECT_NEAR(hit.distance, 10.0 + 0.2 - std::sqrt(0.5), 1e-5);
  EXPECT_LT((hit.normal - Vector3f(-1, 1, 0).normalized()).norm(), 1e-5f);

  viewer.Hide("Cart");
  EXPECT_EQ(viewer.Look(from, kNorth).thing, -1);
}

TEST(WorldSurfaces, ShowTheTurningPartsOfMovers) {
  MoverStep step;
  step.place.start = step.place.end = {10, 0, 0};
  step.start_time = 2.0;
  step.end_time = 2.5;
  step.start_way = 7.0;
  step.end_way = 8.0;
  Viewer viewer(MakeWorldWithCart(), [&](int) { return step; });
  // At the end of the step the flag shows to the south, at its start to the
  // north and in between to the east
  const Vector3d high(0, 0, -1.5);
  RayHit hit = viewer.Look(high, kNorth);
  EXPECT_EQ(viewer.GetName(hit), "Cart");
  EXPECT_FLOAT_EQ(hit.reflectivity, GetInfrared("fabric_blue"));
  EXPECT_NEAR(hit.distance, 8.0, 1e-5);
  EXPECT_NEAR(viewer.Look(high, kNorth, 1.0).distance, 10.0, 1e-5);
  EXPECT_EQ(viewer.Look({0, 1, -1.5}, kNorth).thing, -1);
  EXPECT_NEAR(viewer.Look({0, 1, -1.5}, kNorth, 0.5).distance, 9.99, 1e-5);

  // After 8 m the wheel is where it was at the start, after 7 m it has a
  // quarter of a turn less
  hit = viewer.Look({11, 1, -0.3}, -kNorth);
  EXPECT_FLOAT_EQ(hit.reflectivity, GetInfrared("plastic_black"));
  EXPECT_NEAR(hit.distance, 0.7, 1e-5);
  EXPECT_NEAR(viewer.Look({11, 0.9, -0.3}, -kNorth, 1.0).distance, 0.95, 1e-5);
}

// Rays also hit the turning parts of the cart, and some only just miss it
TEST(WorldSurfaces, TellWhatMoves) {
  MoverStep step;
  step.place.start = {10, -0.5, 0};
  step.place.end = {10, 0, 0};
  step.start_time = step.end_time = 0.25;  // The flag shows to the side
  GeneratedWorld world = MakeWorldWithCart();
  AddThing("Wall", MakeBox({0, 0, -2}, {1, 20, 4}, "concrete"), {20, 0, 0},
           &world);
  Viewer viewer(world, [&](int) { return step; });
  int on_cart = 0, on_flag = 0, on_wall = 0;
  for (double east = -3.0; east < 3.0; east += 0.05) {
    for (double height = 0.02; height < 3.0; height += 0.05) {
      const RayHit hit = viewer.Look({0, east, -height}, kNorth);
      const bool is_cart = viewer.GetName(hit) == "Cart";
      EXPECT_EQ(hit.movement, is_cart ? Vector3f(0, 0.5, 0) : Vector3f(0, 0, 0))
          << east << " " << height;
      ++(is_cart ? (height < 1.0 ? on_cart : on_flag) : on_wall);
    }
  }
  EXPECT_GT(on_cart, 300);
  EXPECT_GT(on_flag, 300);
  EXPECT_GT(on_wall, 3000);
}

// It does not matter what a ray has found before
TEST(WorldSurfaces, StandStillInFrontOfThingsThatMove) {
  auto world = std::make_shared<GeneratedWorld>();
  world->ground.place = {-10.0, -10.0};
  world->ground.step = 5.0;
  world->ground.count = 5;
  world->ground.materials = {"grass"};
  world->ground.depths.assign(25, 0.3f);
  world->ground.shares.assign(25, 255);
  AddThing("Crate", MakeBox({0, 0, -0.5}, {1, 1, 1}, "wood"), {5, 0, 0},
           world.get());
  Surroundings surroundings;
  WorldSurfaces surfaces(world, nullptr, &surroundings.GetThings());
  for (const Vector3d& from :
       std::vector<Vector3d>{{-3, 2, -5}, {5, 0, -5}, {50, 30, -5}}) {
    Ray ray;
    ray.from = from;
    ray.direction = kDown;
    RayHit hit;
    hit.distance = 100.0;
    hit.thing = 7;
    hit.movement = {1, 2, 3};
    hit.is_leaf = true;
    surfaces.Prepare(Eigen::AlignedBox3d(from, from + 100.0 * kDown));
    surfaces.Find(ray, HiddenThings(), &hit);
    EXPECT_LT(hit.distance, 6.0);
    EXPECT_EQ(hit.movement, Vector3f(0, 0, 0)) << from.transpose();
    EXPECT_FALSE(hit.is_leaf) << from.transpose();
  }
}

TEST(WorldSurfaces, ShowPartsThatHangOnOthers) {
  // An arm of three pieces, 5 m each. Only the first one turns, once in 4 s.
  GeneratedWorld world;
  ModelBuilder builder("Crane");
  for (int i = 0; i < 3; ++i) {
    projectairsim::WorldPart piece;
    piece.parent = i - 1;
    piece.pivot = {5.0 * i, 0, -2};
    piece.turns_per_s = i == 0 ? 0.25 : 0.0;
    builder.AddPart(piece);
    builder.AddThinBox({5.0 * i + 2.5, 0, -2}, {5, 0.2, 0.2}, "paint_red");
  }
  world.models.push_back(builder.Take());
  projectairsim::WorldMover crane;
  crane.name = "Crane";
  world.movers.push_back(crane);
  MoverStep step;
  step.start_time = 0.0;
  step.end_time = 1.0;
  Viewer viewer(world, [&](int) { return step; });

  for (const double distance : {1.0, 6.0, 14.5}) {
    const Vector3d ahead(distance, 0, -5), aside(0, distance, -5);
    EXPECT_NEAR(viewer.Look(ahead, kDown, 1.0).distance, 2.9, 1e-5);
    EXPECT_EQ(viewer.Look(aside, kDown, 1.0).thing, -1);
    EXPECT_NEAR(viewer.Look(aside, kDown).distance, 2.9, 1e-5);
    EXPECT_EQ(viewer.Look(ahead, kDown).thing, -1);
  }
}

namespace {

// Tries all triangles, one after the other
RayHit LookAtAll(const GeneratedWorld& world, const Ray& ray) {
  RayHit best;
  best.distance = ray.farthest;
  for (size_t number = 0; number < world.things.size(); ++number) {
    const WorldThing& thing = world.things[number];
    const Eigen::Affine3d place = Eigen::Translation3d(thing.place) *
                                  thing.turn * Eigen::Scaling(thing.size);
    for (const WorldMesh& mesh : world.models[thing.model].looks[0]) {
      if (mesh.material == "glass") continue;
      const uint64_t* picture = projectairsim::GetLeafPicture(mesh.material);
      for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
        const int* corners = &mesh.triangles[i];
        Vector3d at[3];
        for (int k = 0; k < 3; ++k)
          at[k] = place * mesh.points[corners[k]].cast<double>();
        Eigen::Matrix3d sides;
        sides << at[1] - at[0], at[2] - at[0], -ray.direction;
        if (std::abs(sides.determinant()) < 1e-15) continue;
        const Vector3d found = sides.inverse() * (ray.from - at[0]);
        const double u = found[0], v = found[1], distance = found[2];
        if (u < 0 || v < 0 || u + v > 1 || distance <= 0 ||
            distance >= best.distance)
          continue;
        const Vector3d normal =
            (at[1] - at[0]).cross(at[2] - at[0]).normalized();
        if (picture != nullptr) {
          const auto& places = mesh.picture_places;
          const Eigen::Vector2f in_picture =
              static_cast<float>(1 - u - v) * places[corners[0]] +
              static_cast<float>(u) * places[corners[1]] +
              static_cast<float>(v) * places[corners[2]];
          if (!projectairsim::IsCovered(picture, in_picture)) continue;
        } else if (normal.dot(ray.direction) >= 0) {
          continue;
        }
        best.distance = distance;
        best.thing = static_cast<int>(number);
        best.normal = normal.cast<float>() *
                      (normal.dot(ray.direction) > 0 ? -1.0f : 1.0f);
        best.reflectivity = GetInfrared(mesh.material);
      }
    }
  }
  return best;
}

}  // namespace

TEST(WorldSurfaces, AreTheSameAsIfAllTrianglesWereTried) {
  for (const std::string type : {"rooms", "warehouse", "forest"}) {
    nlohmann::json settings = {{"type", type}, {"seed", 5}};
    if (type == "forest") settings.update({{"length", 40.0}, {"width", 30.0}});
    GeneratedWorld made = projectairsim::MakeWorld(settings, {}, 0.9);
    made.movers.clear();
    Viewer viewer(std::move(made));
    viewer.Hide("Ground");
    const GeneratedWorld& world = viewer.GetWorld();
    std::mt19937 dice(4);
    std::uniform_real_distribution<double> any(-1.0, 1.0);
    std::vector<Ray> rays;
    for (int i = 0; i < 60; ++i) {
      Ray ray;
      ray.from = world.route[dice() % world.route.size()];
      ray.direction = {any(dice), any(dice), 0.5 * any(dice)};
      ray.direction.normalize();
      ray.farthest = 60.0;
      rays.push_back(ray);
    }
    const auto hits = viewer.Look(rays);
    int count = 0;
    for (size_t i = 0; i < rays.size(); ++i) {
      const RayHit all = LookAtAll(world, rays[i]);
      const std::string name =
          all.thing < 0 ? "" : world.things[all.thing].name;
      EXPECT_EQ(viewer.GetName(hits[i]), name) << type << " " << i;
      EXPECT_NEAR(hits[i].distance, all.distance, 1e-4) << type << " " << i;
      if (all.thing < 0) continue;
      ++count;
      EXPECT_GT(hits[i].normal.dot(all.normal), 0.999f) << type << " " << i;
      EXPECT_FLOAT_EQ(hits[i].reflectivity, all.reflectivity);
    }
    EXPECT_GT(count, 20) << type;
  }
}
