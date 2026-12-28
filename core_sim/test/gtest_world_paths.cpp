// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.
// Tests for the paths of those who move through a world

#include <algorithm>
#include <cmath>
#include <vector>

#include "core_sim/transforms/transform_utils.hpp"
#include "gtest/gtest.h"
#include "world/model_builder.hpp"
#include "world/world_map.hpp"
#include "world/world_paths.hpp"
#include "world/world_random.hpp"

namespace projectairsim = microsoft::projectairsim;

using Eigen::Vector2d;
using Eigen::Vector3d;
using projectairsim::GeneratedWorld;
using projectairsim::ModelBuilder;
using projectairsim::Traveler;
using projectairsim::WorldMap;
using projectairsim::WorldMover;
using projectairsim::WorldRandom;

namespace {

// A flat place of 40 x 20 m with a wall across, which has a door of 1.2 m in
// its middle. The route goes straight through it.
GeneratedWorld MakePlace() {
  GeneratedWorld world;
  world.seed = 1;
  world.area.min() << -5.0, -10.0, -5.0;
  world.area.max() << 35.0, 10.0, 0.0;
  ModelBuilder builder("Wall");
  builder.AddSolidBox(Vector3d(15.0, -5.3, -1.5), Vector3d(0.3, 9.4, 3.0));
  builder.AddSolidBox(Vector3d(15.0, 5.3, -1.5), Vector3d(0.3, 9.4, 3.0));
  world.models.push_back(builder.Take());
  world.things.emplace_back();
  world.goal = Vector3d(30.0, 0.0, -1.5);
  world.route = {Vector3d(0.0, 0.0, -1.5), world.goal};
  return world;
}

Traveler MakeWalker() {
  Traveler walker;
  walker.name = "Person";
  walker.radius = 0.35;
  walker.speed = 1.4;
  walker.turn_rate = 3.0;
  walker.acceleration = 1.5;
  walker.keeps_right = 0.4;
  return walker;
}

std::vector<WorldMover> Send(const Traveler& traveler, int count,
                             uint64_t seed = 1) {
  GeneratedWorld world = MakePlace();
  world.seed = seed;
  const WorldMap map(world, 0.1, 1.9, 0.1, 3.0);
  AddTravelers(traveler, count, {0}, map, {Vector3d::Zero()}, &world);
  return world.movers;
}

// Where it is after this time, in s
Vector3d GetPlace(const WorldMover& mover, double time) {
  time = std::fmod(time, mover.times.back());
  size_t next = 1;
  while (mover.times[next] < time) ++next;
  const double part = (time - mover.times[next - 1]) /
                      (mover.times[next] - mover.times[next - 1]);
  return mover.places[next - 1] +
         part * (mover.places[next] - mover.places[next - 1]);
}

}  // namespace

TEST(WorldPaths, AreClosedAndHaveOneSpeed) {
  const auto movers = Send(MakeWalker(), 5);
  ASSERT_EQ(movers.size(), 5u);
  for (size_t number = 0; number < movers.size(); ++number) {
    SCOPED_TRACE(number);
    const WorldMover& mover = movers[number];
    EXPECT_EQ(mover.name, "Person" + std::to_string(number + 1));
    ASSERT_GT(mover.times.size(), 10u);
    ASSERT_EQ(mover.places.size(), mover.times.size());
    ASSERT_EQ(mover.headings.size(), mover.times.size());
    EXPECT_EQ(mover.times.front(), 0.0);
    EXPECT_LT((mover.places.front() - mover.places.back()).norm(), 1e-6);
    const double turns =
        (mover.headings.back() - mover.headings.front()) / (2.0 * M_PI);
    EXPECT_NEAR(turns, std::round(turns), 1e-6);

    double fastest = 0.0, before = 0.0;
    for (size_t i = 1; i < mover.times.size(); ++i) {
      const double time = mover.times[i] - mover.times[i - 1];
      const Vector3d way = mover.places[i] - mover.places[i - 1];
      ASSERT_GT(time, 0.0);
      const double speed = way.norm() / time;
      const double turn = mover.headings[i] - mover.headings[i - 1];
      EXPECT_LT(speed, 1.41);
      EXPECT_LT(std::abs(turn), 3.3 * time) << "It does not turn faster";
      if (i > 1) EXPECT_LT(std::abs(speed - before), 1.8 * time + 0.05);
      fastest = std::max(fastest, speed);
      before = speed;
      if (speed < 0.5) continue;  // it can turn around where it stands
      const Vector3d ahead(std::cos(mover.headings[i]),
                           std::sin(mover.headings[i]), 0.0);
      EXPECT_GT(ahead.dot(way.normalized()), 0.8) << "It looks where it goes";
    }
    EXPECT_GT(fastest, 1.35);
  }
}

TEST(WorldPaths, KeepAwayFromWallsAndRobots) {
  int through_door = 0;
  for (uint64_t seed = 1; seed < 15; ++seed) {
    for (const WorldMover& mover : Send(MakeWalker(), 3, seed)) {
      bool was_in_front = false, was_behind = false;
      for (const Vector3d& place : mover.places) {
        EXPECT_EQ(place.z(), 0.0) << "On the ground";
        EXPECT_GT(place.head<2>().norm(), 2.5) << "Away from the robot";
        const Eigen::AlignedBox2d area(Vector2d(-5, -10), Vector2d(35, 10));
        EXPECT_TRUE(area.contains(place.head<2>()));
        const Eigen::AlignedBox2d left(Vector2d(14.85, -10),
                                       Vector2d(15.15, -0.6));
        const Eigen::AlignedBox2d right(Vector2d(14.85, 0.6),
                                        Vector2d(15.15, 10));
        EXPECT_GE(left.exteriorDistance(place.head<2>()), 0.35 - 1e-6);
        EXPECT_GE(right.exteriorDistance(place.head<2>()), 0.35 - 1e-6);
        (place.x() < 15 ? was_in_front : was_behind) = true;
      }
      through_door += was_in_front && was_behind;
    }
  }
  EXPECT_GT(through_door, 5);
}

TEST(WorldPaths, LeadAroundPosts) {
  // With many posts, there are places that are only just wide enough
  GeneratedWorld place = MakePlace();
  WorldRandom random(1, "posts");
  std::vector<Eigen::AlignedBox2d> posts;
  ModelBuilder builder("Posts");
  for (int i = 0; i < 250; ++i) {
    const double x = random.Get(4.0, 34.0);
    const double y = random.Get(-9.0, 9.0);
    if (std::abs(y) < 0.6) continue;
    const Vector2d center(x, y), half(0.1, 0.1);
    posts.emplace_back(center - half, center + half);
    builder.AddSolidBox(Vector3d(x, y, -1.5), Vector3d(0.2, 0.2, 3.0));
  }
  place.models[0] = builder.Take();
  const WorldMap map(place, 0.1, 1.9, 0.1, 3.0);
  int close = 0;
  for (place.seed = 1; place.seed < 30; ++place.seed) {
    place.movers.clear();
    AddTravelers(MakeWalker(), 3, {0}, map, {Vector3d::Zero()}, &place);
    EXPECT_EQ(place.movers.size(), 3u);
    for (const WorldMover& mover : place.movers) {
      for (size_t i = 1; i < mover.places.size(); ++i) {
        const Vector3d way = mover.places[i] - mover.places[i - 1];
        for (double part : {0.0, 0.25, 0.5, 0.75}) {
          const Vector3d at = mover.places[i - 1] + part * way;
          double room = 100.0;
          for (const auto& post : posts)
            room = std::min(room, post.exteriorDistance(at.head<2>()));
          EXPECT_GE(room, 0.35 - 1e-6) << "seed " << place.seed;
          close += room < 0.4;
        }
      }
    }
  }
  EXPECT_GT(close, 100) << "They squeeze through";
}

TEST(WorldPaths, CrossTheRoute) {
  for (uint64_t seed = 1; seed < 10; ++seed) {
    const auto movers = Send(MakeWalker(), 4, seed);
    EXPECT_EQ(movers.size(), 4u);
    for (const WorldMover& mover : movers) {
      double nearest = 100.0;
      for (const Vector3d& place : mover.places)
        nearest = std::min(nearest, std::abs(place.y()));
      EXPECT_LT(nearest, 0.6) << "It gets in the way of the drone";
    }
  }
}

TEST(WorldPaths, StartAnywhere) {
  int close = 0, all = 0;
  for (uint64_t seed = 1; seed < 10; ++seed) {
    for (const WorldMover& mover : Send(MakeWalker(), 4, seed)) {
      close += std::abs(mover.places[0].y()) < 0.6;
      ++all;
    }
  }
  EXPECT_GT(close, 0);
  EXPECT_LT(close, all / 2) << "Not all of them start on the route";
}

TEST(WorldPaths, DoNotChangeIfOthersJoin) {
  const auto few = Send(MakeWalker(), 2), many = Send(MakeWalker(), 6);
  ASSERT_EQ(few.size(), 2u);
  ASSERT_EQ(many.size(), 6u);
  for (size_t i = 0; i < few.size(); ++i) {
    EXPECT_EQ(few[i].places, many[i].places);
    EXPECT_EQ(few[i].times, many[i].times);
  }
  EXPECT_NE(many[0].places, many[1].places);
  EXPECT_NE(Send(MakeWalker(), 1, 2)[0].places, few[0].places);
}

TEST(WorldPaths, KeepRight) {
  // In a corridor of 2 m
  GeneratedWorld world = MakePlace();
  ModelBuilder builder("Wall");
  builder.AddSolidBox(Vector3d(15.0, -5.5, -1.5), Vector3d(40.0, 9.0, 3.0));
  builder.AddSolidBox(Vector3d(15.0, 5.5, -1.5), Vector3d(40.0, 9.0, 3.0));
  world.models[0] = builder.Take();
  const WorldMap map(world, 0.1, 1.9, 0.1, 3.0);
  AddTravelers(MakeWalker(), 3, {0}, map, {Vector3d::Zero()}, &world);
  ASSERT_EQ(world.movers.size(), 3u);
  int straight_on = 0, right = 0;
  for (const WorldMover& mover : world.movers) {
    for (size_t i = 0; i < mover.places.size(); ++i) {
      if (std::abs(std::sin(mover.headings[i])) > 0.05) continue;
      const bool to_north = std::cos(mover.headings[i]) > 0.0;
      right += (to_north ? 1.0 : -1.0) * mover.places[i].y() > 0.1;
      ++straight_on;
    }
  }
  EXPECT_GT(straight_on, 200);
  EXPECT_GT(right, 0.95 * straight_on) << "All but those who turn around";
}

TEST(WorldPaths, KeepEveryoneApartForTwoMinutes) {
  for (uint64_t seed = 1; seed < 6; ++seed) {
    const auto movers = Send(MakeWalker(), 5, seed);
    double least = 100.0;
    for (double time = 0.0; time < 120.0; time += 0.05)
      for (int i = 0; i < 5; ++i)
        for (int j = 0; j < i; ++j)
          least = std::min(
              least,
              (GetPlace(movers[i], time) - GetPlace(movers[j], time)).norm());
    EXPECT_GT(least, 0.65);
  }
}

TEST(WorldPaths, FollowTheGroundAtTheirHeight) {
  Traveler drone = MakeWalker();
  drone.name = "OtherDrone";
  drone.height = 1.5;
  drone.keeps_right = 0.0;
  GeneratedWorld world = MakePlace();
  world.ground.place << -20.0, -20.0;
  world.ground.step = 15.0;
  world.ground.count = 5;
  for (int row = 0; row < 5; ++row)
    for (int column = 0; column < 5; ++column)
      world.ground.depths.push_back(-0.5f * static_cast<float>(row));
  const WorldMap map(world, 1.2, 1.8, 0.1, 3.0);
  AddTravelers(drone, 2, {0}, map, {}, &world);
  ASSERT_EQ(world.movers.size(), 2u);
  for (const WorldMover& mover : world.movers) {
    for (const Vector3d& place : mover.places) {
      EXPECT_NEAR(place.z(), world.ground.GetDepth(place.x(), place.y()) - 1.5,
                  1e-6);
    }
  }
}

TEST(WorldPaths, AreFewerWhereThereIsNoRoom) {
  Traveler giant = MakeWalker();
  giant.radius = 12.0;
  EXPECT_TRUE(Send(giant, 3).empty());
}

namespace {

// A round road of 30 m radius on hills
GeneratedWorld MakeRoad(double hills, std::vector<Vector2d>* road) {
  GeneratedWorld world;
  world.seed = 1;
  world.area.min() << -50.0, -50.0, -20.0;
  world.area.max() << 50.0, 50.0, 10.0;
  world.ground.place << -64.0, -64.0;
  world.ground.step = 1.0;
  world.ground.count = 129;
  for (int row = 0; row < 129; ++row) {
    for (int column = 0; column < 129; ++column) {
      const double north = row - 64.0, east = column - 64.0;
      world.ground.depths.push_back(static_cast<float>(
          0.1 * north - 0.05 * east +
          hills * std::sin(0.12 * north) * std::cos(0.1 * east)));
    }
  }
  for (int i = 0; i < 100; ++i) {
    const double angle = 2.0 * M_PI * i / 100;
    road->emplace_back(30.0 * std::cos(angle), 30.0 * std::sin(angle));
  }
  world.models.push_back(ModelBuilder("Car").Take());
  world.models.push_back(ModelBuilder("Van").Take());
  return world;
}

Traveler MakeDriver() {
  Traveler driver;
  driver.radius = 0.9;
  driver.half_length = 2.2;
  driver.speed = 8.0;
  driver.acceleration = 2.0;
  driver.keeps_right = 1.5;
  driver.wheelbase = 2.6;
  driver.track = 1.6;
  return driver;
}

}  // namespace

TEST(WorldPaths, LeadVehiclesAroundOnARoad) {
  std::vector<Vector2d> road;
  GeneratedWorld world = MakeRoad(0.0, &road);
  AddTraffic(MakeDriver(), 5, {0, 1}, road, {Vector3d::Zero()}, &world);
  ASSERT_EQ(world.movers.size(), 5u);
  int to_the_right = 0;
  for (size_t number = 0; number < world.movers.size(); ++number) {
    const WorldMover& mover = world.movers[number];
    EXPECT_EQ(mover.name,
              (number % 2 == 0 ? "Car" : "Van") + std::to_string(number + 1));
    // The middle of the road is on their left
    const double turns =
        (mover.headings.back() - mover.headings.front()) / (2.0 * M_PI);
    EXPECT_NEAR(std::abs(turns), 1.0, 1e-6);
    to_the_right += turns > 0.0;
    double fastest = 0.0;
    for (size_t i = 0; i < mover.places.size(); ++i) {
      EXPECT_NEAR(mover.places[i].head<2>().norm(), 30.0 - 1.5 * turns, 0.05);
      if (i == 0) continue;
      fastest =
          std::max(fastest, (mover.places[i] - mover.places[i - 1]).norm() /
                                (mover.times[i] - mover.times[i - 1]));
    }
    EXPECT_NEAR(fastest, turns > 0.0 ? 7.55 : 7.94, 0.1)
        << "It is slower in turns: v^2 / r = 2 m/s^2";
  }
  EXPECT_GE(to_the_right, 2);
  EXPECT_LE(to_the_right, 3);

  // Those with the same direction are as far apart as they can be
  for (const WorldMover& a : world.movers) {
    for (const WorldMover& b : world.movers) {
      const bool is_right = a.headings.back() > a.headings.front();
      if (&a == &b || (b.headings.back() > b.headings.front()) != is_right)
        continue;
      EXPECT_NEAR(a.times.back(), b.times.back(), 0.01);
      const int count = is_right ? to_the_right : 5 - to_the_right;
      EXPECT_GT((a.places[0] - b.places[0]).norm(),
                2.0 * 28.0 * std::sin(M_PI / count));
    }
  }
}

// Those behind each other are closest where they are slow
TEST(WorldPaths, LeaveRoomBetweenVehicles) {
  int last = 50;
  for (const double width : {1.0, 0.4}) {
    std::vector<Vector2d> road;
    GeneratedWorld world = MakeRoad(0.0, &road);
    for (Vector2d& place : road) place.y() *= width;
    const Traveler driver = MakeDriver();
    const int count = AddTraffic(driver, 50, {0}, road, {}, &world);
    EXPECT_EQ(count, static_cast<int>(world.movers.size()));
    EXPECT_LT(count, last) << "They are slow in tight turns";
    EXPECT_GT(count, 12);
    last = count;
    double least = 100.0;
    const double round = world.movers[0].times.back();
    for (double time = 0.0; time < round; time += 0.1) {
      for (const WorldMover& a : world.movers) {
        for (const WorldMover& b : world.movers) {
          if (&a == &b || (a.headings.back() > a.headings.front()) !=
                              (b.headings.back() > b.headings.front()))
            continue;
          least = std::min(
              least, (GetPlace(a, time) - GetPlace(b, time)).head<2>().norm());
        }
      }
    }
    EXPECT_GT(least, 2.0 * driver.half_length) << "They are as long as that";
  }
}

// Half a circle could be one to the left or to the right
TEST(WorldPaths, TurnTheSameWayOnEveryProcessor) {
  std::vector<Vector2d> road;
  GeneratedWorld world = MakeRoad(0.0, &road);
  Traveler driver = MakeDriver();
  driver.wheelbase = driver.keeps_right = 0.0;
  road = {Vector2d(0.0, 0.0), Vector2d(10.0, 0.0), Vector2d(4.0, 0.0)};
  AddTraffic(driver, 2, {0}, road, {}, &world);
  ASSERT_EQ(world.movers.size(), 2u);
  for (const WorldMover& mover : world.movers)
    EXPECT_NEAR(mover.headings.back() - mover.headings.front(), 2.0 * M_PI,
                1e-9);
}

TEST(WorldPaths, LetVehiclesLeanLikeTheGround) {
  for (double hills : {0.0, 1.0}) {
    std::vector<Vector2d> road;
    GeneratedWorld world = MakeRoad(hills, &road);
    AddTraffic(MakeDriver(), 2, {0}, road, {}, &world);
    ASSERT_EQ(world.movers.size(), 2u);
    double farthest = 0.0, steepest = 0.0;
    for (const WorldMover& mover : world.movers) {
      ASSERT_EQ(mover.rolls.size(), mover.places.size());
      ASSERT_EQ(mover.pitches.size(), mover.places.size());
      for (size_t i = 0; i < mover.places.size(); ++i) {
        const Eigen::Quaterniond turn =
            projectairsim::TransformUtils::ToQuaternion(
                static_cast<float>(mover.rolls[i]),
                static_cast<float>(mover.pitches[i]),
                static_cast<float>(mover.headings[i]))
                .cast<double>();
        steepest = std::max(steepest, std::abs(mover.pitches[i]));
        for (double ahead : {-1.3, 1.3}) {
          for (double right : {-0.8, 0.8}) {
            const Vector3d wheel =
                mover.places[i] + turn * Vector3d(ahead, right, 0.0);
            farthest = std::max(
                farthest, std::abs(world.ground.GetDepth(wheel.x(), wheel.y()) -
                                   wheel.z()));
          }
        }
      }
    }
    EXPECT_GT(steepest, 0.09);
    EXPECT_LT(farthest, hills == 0.0 ? 0.002 : 0.03) << "m";
  }
}

TEST(WorldPaths, KeepVehiclesAwayFromRobots) {
  std::vector<Vector2d> road;
  GeneratedWorld world = MakeRoad(0.0, &road);
  // On the outer lane, 4 m away from the middle of the other one
  AddTraffic(MakeDriver(), 4, {0}, road, {Vector3d(32.5, 0.0, 0.0)}, &world);
  ASSERT_EQ(world.movers.size(), 2u);
  for (const WorldMover& mover : world.movers)
    EXPECT_LT(mover.places[0].head<2>().norm(), 30.0);
  AddTraffic(MakeDriver(), 4, {0}, road, {Vector3d(30.0, 0.0, 0.0)}, &world);
  EXPECT_EQ(world.movers.size(), 2u);
}
