// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.
// Tests for the models of those who move through a world

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "core_sim/math_utils.hpp"
#include "core_sim/world/generated_world.hpp"
#include "gtest/gtest.h"
#include "world/model_builder.hpp"
#include "world/moving_models.hpp"
#include "world/vehicle_models.hpp"
#include "world/warehouse_models.hpp"
#include "world/world_random.hpp"

namespace projectairsim = microsoft::projectairsim;

using Eigen::AlignedBox3d;
using Eigen::Isometry3d;
using Eigen::Vector3d;
using projectairsim::GetPartPlaces;
using projectairsim::kEast;
using projectairsim::kNorth;
using projectairsim::kUpwards;
using projectairsim::ModelBuilder;
using projectairsim::WorldMesh;
using projectairsim::WorldModel;
using projectairsim::WorldPart;
using projectairsim::WorldRandom;
using projectairsim::WorldSolid;

namespace {

// The normals show to the outside, and there is no hole anywhere
void ExpectGoodMesh(const WorldMesh& mesh) {
  using Corner = std::tuple<int, int, int>;
  const auto get_corner = [&](int point) {
    const Eigen::Vector3f place = mesh.points[point] * 1e5f;
    return Corner(std::lround(place.x()), std::lround(place.y()),
                  std::lround(place.z()));
  };
  std::map<std::pair<Corner, Corner>, int> edges;
  int wrong = 0;
  for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
    const int* corners = &mesh.triangles[i];
    const Eigen::Vector3f across =
        (mesh.points[corners[1]] - mesh.points[corners[0]])
            .cross(mesh.points[corners[2]] - mesh.points[corners[0]]);
    for (int j = 0; j < 3; ++j) {
      wrong += mesh.normals[corners[j]].dot(across) <= 0.0f;
      const Corner from = get_corner(corners[j]);
      const Corner to = get_corner(corners[(j + 1) % 3]);
      if (from == to) continue;
      ++edges[{from, to}];
      --edges[{to, from}];
    }
  }
  EXPECT_EQ(wrong, 0) << mesh.material;
  int open = 0;
  for (const auto& [edge, count] : edges) open += count != 0;
  EXPECT_EQ(open, 0) << mesh.material;
}

// All that can be seen of it, after it has gone this far
AlignedBox3d GetBox(const WorldModel& model, double way) {
  AlignedBox3d box;
  for (const WorldMesh& mesh : model.looks[0])
    for (const auto& point : mesh.points) box.extend(point.cast<double>());
  const auto places = GetPartPlaces(model, way, 0.0);
  for (size_t i = 0; i < model.parts.size(); ++i)
    for (const WorldMesh& mesh : model.parts[i].look)
      for (const auto& point : mesh.points)
        box.extend(places[i] * point.cast<double>());
  return box;
}

// How far a part points to the front, as an angle, if it hangs down at rest
double GetAngle(const WorldPart& part, const Isometry3d& place) {
  const Vector3d down = place.linear() * -kUpwards;
  EXPECT_NEAR((place * part.pivot - part.pivot).x(), 0.0, 0.5);
  return std::atan2(down.dot(kNorth), -down.dot(kUpwards));
}

// It stands on four wheels. Where one of them touches the ground, it goes back
// as fast as the vehicle goes ahead.
void ExpectFourWheels(const WorldModel& vehicle) {
  ASSERT_EQ(vehicle.parts.size(), 4u);
  const double way = 0.001;
  const auto places = GetPartPlaces(vehicle, way, 0.0);
  Vector3d middle = Vector3d::Zero();
  for (size_t i = 0; i < 4; ++i) {
    const WorldPart& wheel = vehicle.parts[i];
    const Vector3d foot(wheel.pivot.x(), wheel.pivot.y(), 0.0);
    middle += 0.25 * foot;
    EXPECT_NEAR((places[i] * foot - foot).x(), -way, 0.01 * way);
    AlignedBox3d around;
    for (const WorldMesh& mesh : wheel.look) {
      ExpectGoodMesh(mesh);
      for (const auto& point : mesh.points) around.extend(point.cast<double>());
    }
    EXPECT_NEAR(around.max().z(), 0.0, 1e-6) << "It stands on the ground";
    EXPECT_NEAR(around.center().z(), wheel.pivot.z(), 1e-3);
  }
  EXPECT_NEAR(middle.y(), 0.0, 1e-9);
}

// Others count on this size when they keep out of its way
void ExpectSize(const WorldModel& vehicle, double length, double width,
                double height) {
  const AlignedBox3d box = GetBox(vehicle, 0.0);
  const Vector3d half(0.5 * length, 0.5 * width, 0.0);
  const Vector3d edge(0.005, 0.005, 1e-6);
  const AlignedBox3d allowed(-half - height * Vector3d::UnitZ() - edge,
                             half + edge);
  EXPECT_TRUE(allowed.contains(box)) << box.min() << "\n" << box.max();
  AlignedBox3d solid;
  for (const WorldSolid& part : vehicle.solids)
    for (const Vector3d& point : part.points) solid.extend(point);
  EXPECT_LT((solid.min() - box.min()).cwiseAbs().maxCoeff(), 0.1);
  EXPECT_LT((solid.max() - box.max()).cwiseAbs().maxCoeff(), 0.1);
}

}  // namespace

class RoundBody : public testing::TestWithParam<bool> {};

TEST_P(RoundBody, IsClosedAndLitFromOutside) {
  ModelBuilder builder("Egg");
  // An ellipsoid with half axes of 0.3, 0.2 and 0.5 m
  std::vector<ModelBuilder::Ring> rings;
  for (int i = 0; i <= 32; ++i) {
    const double angle = M_PI * (i + 0.05) / 32.1;
    rings.push_back({-0.5 * std::cos(angle) * kUpwards,
                     0.2 * std::sin(angle) * kEast,
                     0.3 * std::sin(angle) * kNorth});
  }
  if (GetParam()) std::reverse(rings.begin(), rings.end());
  builder.AddBody(rings, 32, "rock");
  const WorldModel egg = builder.Take();
  ASSERT_EQ(egg.looks[0].size(), 1u);
  const WorldMesh& mesh = egg.looks[0][0];
  ExpectGoodMesh(mesh);
  double worst = 1.0, volume = 0.0;
  for (size_t i = 0; i < mesh.points.size(); ++i) {
    const Vector3d point = mesh.points[i].cast<double>();
    if (std::abs(point.z()) > 0.48) continue;
    const Vector3d normal(point.x() / 0.09, point.y() / 0.04, point.z() / 0.25);
    worst = std::min(worst,
                     normal.normalized().dot(mesh.normals[i].cast<double>()));
  }
  EXPECT_GT(worst, 0.995) << "It is lit like an egg";
  for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
    const Vector3d a = mesh.points[mesh.triangles[i]].cast<double>();
    const Vector3d b = mesh.points[mesh.triangles[i + 1]].cast<double>();
    const Vector3d c = mesh.points[mesh.triangles[i + 2]].cast<double>();
    volume += a.dot(b.cross(c)) / 6.0;
  }
  EXPECT_NEAR(volume, 4.0 / 3.0 * M_PI * 0.3 * 0.2 * 0.5, 0.002);
}

INSTANTIATE_TEST_SUITE_P(BothWays, RoundBody, testing::Bool());

TEST(WorldModel, TurnsItsPartsWithTheWayAndTheTime) {
  WorldModel model;
  WorldPart wheel;  // rolls to the north
  wheel.pivot = 1.0 * kUpwards;
  wheel.axis = -kEast;
  wheel.turns_per_m = 0.5;
  WorldPart bell;  // hangs on the wheel and swings to the east and the west
  bell.parent = 0;
  bell.pivot = 2.0 * kUpwards;
  bell.axis = kNorth;
  bell.turns_per_s = 2.0;
  bell.angles = {0.1, 0.6, 0.1, -0.4};
  model.parts = {wheel, bell};

  const Vector3d low = Vector3d::Zero(), high = 2.0 * kUpwards;
  auto places = GetPartPlaces(model, 0.0, 0.0);
  ASSERT_EQ(places.size(), 2u);
  EXPECT_LT((places[0] * low - low).norm(), 1e-9);
  EXPECT_LT((places[1] * high - high).norm(), 1e-9);
  // Under its pivot, 0.1 rad around north
  EXPECT_LT((places[1] * low -
             Vector3d(0.0, -2.0 * std::sin(0.1), 2.0 * std::cos(0.1) - 2.0))
                .norm(),
            1e-9);

  places = GetPartPlaces(model, 0.5, 0.0);  // a quarter of a turn
  EXPECT_LT((places[0] * low - Vector3d(-1, 0, -1)).norm(), 1e-9);
  EXPECT_LT((places[0] * high - Vector3d(1, 0, -1)).norm(), 1e-9);
  EXPECT_LT((places[1] * high - Vector3d(1, 0, -1)).norm(), 1e-9)
      << "The bell goes with the wheel";

  // At the end of its swing, after an eighth of a second
  places = GetPartPlaces(model, 2.0, 0.125);
  EXPECT_LT((places[1] * low -
             Vector3d(0.0, -2.0 * std::sin(0.6), 2.0 * std::cos(0.6) - 2.0))
                .norm(),
            1e-9);

  // In between, it moves smoothly
  Vector3d last = places[1] * low, last_way = Vector3d::Zero();
  for (int i = 1; i <= 1000; ++i) {
    places = GetPartPlaces(model, 2.0, 0.125 + 0.0005 * i);
    const Vector3d way = places[1] * low - last;
    EXPECT_LT(way.norm(), 0.0075);
    if (i > 1) EXPECT_LT((way - last_way).norm(), 1e-4);
    last += way;
    last_way = way;
  }
}

TEST(MovingModels, HavePeopleWhoWalk) {
  double smallest = 10.0, tallest = 0.0;
  for (uint64_t seed = 1; seed < 20; ++seed) {
    SCOPED_TRACE(seed);
    WorldRandom random(seed, "person");
    const WorldModel person = projectairsim::MakePerson(&random);
    EXPECT_EQ(person.name, "Person");
    for (const WorldMesh& mesh : person.looks[0]) ExpectGoodMesh(mesh);
    for (const WorldPart& part : person.parts)
      for (const WorldMesh& mesh : part.look) ExpectGoodMesh(mesh);

    const auto has = [&](const std::string& material) {
      return std::any_of(
          person.looks[0].begin(), person.looks[0].end(),
          [&](const WorldMesh& mesh) { return mesh.material == material; });
    };
    if (has("hair_blond")) EXPECT_TRUE(has("skin_light"));

    const double tall = -GetBox(person, 0.0).min().z();
    smallest = std::min(smallest, tall);
    tallest = std::max(tallest, tall);
    double way_of_legs = 0.0, last = 0.0;
    for (double way = 0.0; way < 2.0; way += 0.02) {
      const AlignedBox3d box = GetBox(person, way);
      EXPECT_NEAR(box.max().z(), 0.0, 0.05) << "A foot is on the ground";
      EXPECT_LT(box.sizes().y(), 0.65);
      EXPECT_LT(box.sizes().x(), 1.2);
      if (way > 0.0) way_of_legs += std::abs(box.sizes().x() - last);
      last = box.sizes().x();
    }
    EXPECT_GT(way_of_legs, 1.0) << "The legs move";

    ASSERT_FALSE(person.solids.empty());
    for (const WorldSolid& solid : person.solids) {
      for (const Vector3d& point : solid.points) {
        EXPECT_LE(point.head<2>().norm() + solid.radius, 0.3);
        EXPECT_LT(point.z() + solid.radius, 1e-9);
        EXPECT_NEAR(point.z() - solid.radius, -0.5 * tall, 0.55 * tall);
      }
    }
  }
  EXPECT_GT(smallest, 1.5);
  EXPECT_LT(tallest, 1.95);
  EXPECT_GT(tallest - smallest, 0.1);
}

TEST(MovingModels, HavePeopleWhoseArmsAndLegsTakeTurns) {
  WorldRandom random(1, "person");
  const WorldModel person = projectairsim::MakePerson(&random);
  enum { kArm, kThigh, kShank, kOtherSide };
  ASSERT_EQ(person.parts.size(), 2u * kOtherSide);
  double same_side = 0.0, across = 0.0, legs = 0.0, most_bent = 0.0;
  for (double way = 0.0; way < 3.0; way += 0.02) {
    const auto places = GetPartPlaces(person, way, 0.0);
    std::vector<double> angles;
    for (size_t i = 0; i < places.size(); ++i)
      angles.push_back(GetAngle(person.parts[i], places[i]));
    same_side += angles[kArm] * angles[kThigh];
    across += angles[kArm] * angles[kOtherSide + kThigh];
    legs += angles[kThigh] * angles[kOtherSide + kThigh];
    for (int side : {0, static_cast<int>(kOtherSide)}) {
      const double bent = angles[side + kThigh] - angles[side + kShank];
      EXPECT_GT(bent, -1e-6) << "A knee only bends to the back";
      most_bent = std::max(most_bent, bent);
    }
  }
  EXPECT_LT(same_side, -1.0);
  EXPECT_GT(across, 1.0);
  EXPECT_LT(legs, -1.0);
  EXPECT_GT(most_bent, 0.6);
}

TEST(MovingModels, HavePeopleWhoDoNotSlide) {
  constexpr double kStep = 0.01;  // m
  for (uint64_t seed = 1; seed < 20; ++seed) {
    WorldRandom random(seed, "person");
    const WorldModel person = projectairsim::MakePerson(&random);
    double slid = 0.0;
    Vector3d last;
    int last_foot = -1;
    for (double way = 0.0; way < 5.0; way += kStep) {
      const auto places = GetPartPlaces(person, way, 0.0);
      Vector3d lowest(0.0, 0.0, -1.0);
      int foot = -1;
      for (int part : {2, 5}) {
        // Its ankle is about there
        const Vector3d ankle = person.parts[part].pivot;
        const Vector3d place =
            places[part] * Vector3d(ankle.x(), ankle.y(), -0.08);
        if (place.z() < lowest.z()) continue;
        lowest = place;
        foot = part;
      }
      if (foot == last_foot) slid += std::abs(lowest.x() - last.x() + kStep);
      last = lowest;
      last_foot = foot;
    }
    EXPECT_LT(slid, 0.25 * 5.0) << "seed " << seed;
  }
}

TEST(MovingModels, HaveDronesWithRotors) {
  WorldRandom random(1, "drone");
  const WorldModel drone = projectairsim::MakeOtherDrone(&random);
  EXPECT_EQ(drone.name, "OtherDrone");
  EXPECT_EQ(drone.parts.size(), 4u);
  double turning = 0.0;
  for (const WorldPart& rotor : drone.parts) {
    turning += rotor.turns_per_s;
    EXPECT_GT(std::abs(rotor.turns_per_s), 5.0);
    for (const WorldMesh& mesh : rotor.look) ExpectGoodMesh(mesh);
  }
  EXPECT_EQ(turning, 0.0) << "Two go around to each side";
  for (const WorldMesh& mesh : drone.looks[0]) ExpectGoodMesh(mesh);
  const AlignedBox3d box = GetBox(drone, 0.0);
  EXPECT_LT(box.center().norm(), 0.1);
  EXPECT_NEAR(box.sizes().head<2>().maxCoeff(), 0.45, 0.1);
  ASSERT_FALSE(drone.solids.empty());
  for (const WorldSolid& solid : drone.solids)
    for (const Vector3d& point : solid.points)
      EXPECT_LE(point.head<2>().norm() + solid.radius, 0.35);
}

TEST(MovingModels, HaveForkliftsOnFourWheels) {
  for (int seed = 0; seed < 8; ++seed) {
    WorldRandom random(seed, "forklift");
    const WorldModel forklift = projectairsim::MakeForklift(&random);
    EXPECT_EQ(forklift.name, "Forklift");
    ExpectSize(forklift, projectairsim::kForkliftLength,
               projectairsim::kForkliftWidth, projectairsim::kForkliftHeight);
    ExpectFourWheels(forklift);
  }
}

TEST(MovingModels, HaveCarsAndVansOnFourWheels) {
  std::set<std::string> paints;
  std::set<double> lengths;
  for (int seed = 0; seed < 30; ++seed) {
    const bool is_van = seed % 3 == 2;
    WorldRandom random(seed, "car");
    const WorldModel car = is_van ? projectairsim::MakeVan(&random)
                                  : projectairsim::MakeCar(&random);
    SCOPED_TRACE(car.name + " " + std::to_string(seed));
    EXPECT_EQ(car.name, is_van ? "Van" : "Car");
    ExpectSize(car, projectairsim::kCarLength, projectairsim::kCarWidth,
               projectairsim::kCarHeight);
    ExpectFourWheels(car);
    // They lean on slopes as if their wheels were there
    AlignedBox3d wheels;
    for (const WorldPart& wheel : car.parts) wheels.extend(wheel.pivot);
    EXPECT_NEAR(wheels.sizes().x(), projectairsim::kCarWheelbase, 1e-9);
    EXPECT_NEAR(wheels.sizes().y(), projectairsim::kCarTrack, 0.1);
    lengths.insert(GetBox(car, 0.0).sizes().x());
    for (const WorldMesh& mesh : car.looks[0])
      if (mesh.material.rfind("paint_", 0) == 0) paints.insert(mesh.material);
  }
  EXPECT_GE(paints.size(), 4u) << "They do not all look the same";
  EXPECT_GE(lengths.size(), 4u);
}

TEST(MovingModels, KeepTheirWheelsWhenTheyAreParked) {
  WorldRandom random(1, "car");
  const WorldModel car = projectairsim::MakeCar(&random);
  const WorldModel parked = projectairsim::Park(car);
  EXPECT_TRUE(parked.parts.empty());
  EXPECT_EQ(parked.name, "Car");
  EXPECT_EQ(parked.solids.size(), car.solids.size());
  EXPECT_TRUE(GetBox(parked, 0.0).isApprox(GetBox(car, 0.0)));
  size_t corners = 0, all = 0;
  std::set<std::string> materials;
  for (const WorldMesh& mesh : parked.looks[0]) {
    corners += mesh.triangles.size();
    EXPECT_TRUE(materials.insert(mesh.material).second) << mesh.material;
    for (int point : mesh.triangles)
      ASSERT_LT(point, static_cast<int>(mesh.points.size()));
    ASSERT_EQ(mesh.points.size(), mesh.normals.size());
    ASSERT_EQ(mesh.points.size(), mesh.picture_places.size());
  }
  for (const WorldMesh& mesh : car.looks[0]) all += mesh.triangles.size();
  for (const WorldPart& wheel : car.parts)
    for (const WorldMesh& mesh : wheel.look) all += mesh.triangles.size();
  EXPECT_EQ(corners, all);
}

TEST(MovingModels, HaveTractorsWithLargeWheelsAtTheBack) {
  for (int seed = 0; seed < 4; ++seed) {
    WorldRandom random(seed, "tractor");
    const WorldModel tractor = projectairsim::MakeTractor(&random);
    EXPECT_EQ(tractor.name, "Tractor");
    ExpectSize(tractor, projectairsim::kTractorLength,
               projectairsim::kTractorWidth, 2.6);
    ExpectFourWheels(tractor);
    double back = 0.0, front = 0.0;
    for (const WorldPart& wheel : tractor.parts)
      (wheel.pivot.x() < 0.0 ? back : front) = -wheel.pivot.z();
    EXPECT_GT(back, 1.4 * front);
  }
}
