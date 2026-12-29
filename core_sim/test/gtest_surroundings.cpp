// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <atomic>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "core_sim/rays/moving_place.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

using Eigen::AlignedBox3d;
using Eigen::Vector3d;
using projectairsim::HiddenThings;
using projectairsim::Ray;
using projectairsim::RayHit;
using projectairsim::Surroundings;
using projectairsim::VisibleThings;

namespace {

// An endless wall that stands across the way to the north
class Wall : public projectairsim::RayTarget {
 public:
  Wall(double north, int thing) : north_(north), thing_(thing) {}

  void Prepare(const AlignedBox3d& region) override {
    ++prepared;
    last_region = region;
  }

  void Find(const Ray& ray, const HiddenThings& hidden,
            RayHit* hit) const override {
    if (hidden.Has(thing_) || ray.direction.x() <= 0.0) return;
    const double distance = (north_ - ray.from.x()) / ray.direction.x();
    if (distance <= 0.0 || distance >= hit->distance) return;
    *hit = {distance, -Eigen::Vector3f::UnitX(), thing_, 0.5f};
  }

  int prepared = 0;
  AlignedBox3d last_region;

 private:
  double north_;
  int thing_;
};

Ray MakeRay(double heading, double farthest = 100.0) {
  Ray ray;
  ray.from = Vector3d(1.0, 2.0, -3.0);
  ray.direction = Vector3d(std::cos(heading), std::sin(heading), 0.0);
  ray.farthest = farthest;
  return ray;
}

}  // namespace

TEST(VisibleThings, HaveNumbersNamesAndLabels) {
  VisibleThings things;
  const int chair = things.Add("Chair_12");
  const int table = things.Add("Table");
  const int other_chair = things.Add("Chair_3");
  EXPECT_EQ((std::set<int>{chair, table, other_chair}).size(), 3u);
  EXPECT_EQ(things.GetName(chair), "Chair_12");
  EXPECT_EQ(things.GetName(other_chair), "Chair_3");

  // The same as in the label pictures of Unity: from the letters of the name
  const int sum = 5 + 'c' + 'h' + 'a' + 'i' + 'r';
  EXPECT_EQ(things.GetLabel(chair), sum % 256);
  EXPECT_EQ(things.GetLabel(other_chair), sum % 256);
  EXPECT_NE(things.GetLabel(table), sum % 256);

  EXPECT_EQ(things.GetName(-1), "");
  EXPECT_EQ(things.GetLabel(-1), -1);
  EXPECT_EQ(things.GetLabel(1000), -1);
}

TEST(VisibleThings, ForgetWhatIsGone) {
  VisibleThings things;
  const int chair = things.Add("Chair");
  const int table = things.Add("Table");
  const int version = things.GetVersion();
  things.Remove(chair);
  EXPECT_NE(things.GetVersion(), version);
  EXPECT_EQ(things.GetName(chair), "");
  EXPECT_EQ(things.GetLabel(chair), -1);
  things.Remove(chair);  // makes no difference

  // Its number can be given again, but only once
  const int bench = things.Add("Bench");
  const int shelf = things.Add("Shelf");
  EXPECT_EQ(bench, chair);
  EXPECT_EQ((std::set<int>{bench, shelf, table}).size(), 3u);
  EXPECT_EQ(things.GetName(bench), "Bench");
  EXPECT_LE(shelf, 2);
}

TEST(VisibleThings, HaveTheLabelsThatSomebodyGivesThem) {
  const auto ids = std::make_shared<projectairsim::SegmentationIds>(
      projectairsim::SegmentationIds::Kind::kNone);
  VisibleThings things(ids);
  ids->Add("Chair");
  const int chair = things.Add("Chair");
  const int table = things.Add("Table");
  EXPECT_EQ(things.GetLabel(chair), -1);
  ids->Set("Chair", 7, false);
  EXPECT_EQ(things.GetLabel(chair), 7);
  EXPECT_EQ(things.GetLabel(table), -1);
  ids->Set("Chair", 8, false);
  EXPECT_EQ(things.GetLabel(chair), 8);

  things.Remove(chair);
  EXPECT_EQ(things.GetLabel(chair), -1);
  EXPECT_EQ(things.GetLabel(things.Add("Chair")), 8);
}

// Whoever has the objects says which ones there are, not those who look at them
TEST(VisibleThings, DoNotChangeWhichObjectsThereAre) {
  const auto ids = std::make_shared<projectairsim::SegmentationIds>(
      projectairsim::SegmentationIds::Kind::kUnique);
  VisibleThings things(ids);
  ids->Add("Chair");
  const int chair = things.Add("Chair");
  const int table = things.Add("Table");
  EXPECT_EQ(ids->Find(".*"), std::vector<std::string>({"Chair"}));
  EXPECT_NE(things.GetLabel(chair), things.GetLabel(table));

  // They notice later that it is gone
  const int label = things.GetLabel(chair);
  ids->Remove("Chair");
  EXPECT_TRUE(ids->Find(".*").empty());
  EXPECT_EQ(things.GetLabel(chair), label);
  ids->Add("Chair");
  things.Remove(chair);
  EXPECT_EQ(ids->Find(".*"), std::vector<std::string>({"Chair"}));
}

TEST(HiddenThings, AreFoundByTheirNames) {
  VisibleThings things;
  const int chair = things.Add("Chair_1");
  const int armchair = things.Add("Armchair_1");
  const int table = things.Add("Table");
  const auto are_hidden = [&](std::vector<std::string> names) {
    HiddenThings hidden(std::move(names));
    hidden.Update(things);
    return std::vector<bool>{hidden.Has(chair), hidden.Has(armchair),
                             hidden.Has(table)};
  };
  using Answers = std::vector<bool>;
  EXPECT_EQ(are_hidden({}), (Answers{false, false, false}));
  EXPECT_EQ(are_hidden({"Table"}), (Answers{false, false, true}));
  EXPECT_EQ(are_hidden({"Chair"}), (Answers{false, false, false}));
  EXPECT_EQ(are_hidden({"Chair*"}), (Answers{true, false, false}));
  EXPECT_EQ(are_hidden({"*chair*"}), (Answers{false, true, false}));
  EXPECT_EQ(are_hidden({"*_1", "Tab*e"}), (Answers{true, true, true}));
  EXPECT_EQ(are_hidden({"*"}), (Answers{true, true, true}));
  EXPECT_EQ(are_hidden({"**Table**", "*a*a*"}), (Answers{false, false, true}));

  // Here the first _1 is not the one that is meant
  const int wall = things.Add("Wall_1_1_2");
  HiddenThings hidden({"*_1_2"});
  hidden.Update(things);
  EXPECT_TRUE(hidden.Has(wall));
}

TEST(HiddenThings, CanBeAskedForAName) {
  HiddenThings hidden;
  EXPECT_FALSE(hidden.Has("Chair_1"));
  hidden.Add("Table");
  hidden.Add("Ch*r_*");
  EXPECT_TRUE(hidden.Has("Chair_1"));
  EXPECT_TRUE(hidden.Has("Table"));
  EXPECT_FALSE(hidden.Has("Table_1"));
  EXPECT_FALSE(hidden.Has("chair_1"));
}

TEST(HiddenThings, CanGrow) {
  VisibleThings things;
  const int chair = things.Add("Chair");
  const int table = things.Add("Table");
  HiddenThings hidden({"Chair"});
  hidden.Update(things);
  EXPECT_FALSE(hidden.Has(table));
  hidden.Add("Table");
  hidden.Update(things);
  EXPECT_TRUE(hidden.Has(chair));
  EXPECT_TRUE(hidden.Has(table));
}

TEST(HiddenThings, NoticeWhatIsNew) {
  VisibleThings things;
  HiddenThings hidden({"Chair*"});
  EXPECT_FALSE(hidden.Has(0));
  EXPECT_FALSE(hidden.Has(-1));
  hidden.Update(things);
  const int chair = things.Add("Chair");
  hidden.Update(things);
  EXPECT_TRUE(hidden.Has(chair));
  things.Remove(chair);
  ASSERT_EQ(things.Add("Table"), chair);
  hidden.Update(things);
  EXPECT_FALSE(hidden.Has(chair));
}

// Along a straight line, while it turns the shorter way
TEST(MovingPlace, IsInBetweenDuringTheStep) {
  projectairsim::Pose start, end;
  start.position = {1.0f, 2.0f, -3.0f};
  end.position = {5.0f, 2.0f, -1.0f};
  start.orientation = Eigen::AngleAxisf(0.2f, Eigen::Vector3f::UnitZ());
  end.orientation = Eigen::AngleAxisf(-0.4f, Eigen::Vector3f::UnitZ());
  end.orientation.coeffs() *= -1.0f;  // means the same turn
  const projectairsim::MovingPlace place(start, end);
  const auto expect = [&](double still_to_come, double x, double z,
                          double angle) {
    const Eigen::Isometry3d at = place.Get(still_to_come);
    EXPECT_LT((at.translation() - Vector3d(x, 2.0, z)).norm(), 1e-6);
    const Vector3d ahead(std::cos(angle), std::sin(angle), 0.0);
    EXPECT_LT((at.linear() * Vector3d::UnitX() - ahead).norm(), 1e-6);
  };
  expect(1.0, 1.0, -3.0, 0.2);
  expect(0.0, 5.0, -1.0, -0.4);
  expect(0.5, 3.0, -2.0, -0.1);
}

TEST(Surroundings, TellWhatEachRayGetsToFirst) {
  Surroundings surroundings;
  EXPECT_TRUE(surroundings.IsEmpty());
  VisibleThings& things = surroundings.GetThings();
  const int close = things.Add("Close"), distant = things.Add("Far");
  surroundings.Add(std::make_shared<Wall>(21.0, distant));
  surroundings.Add(std::make_shared<Wall>(11.0, close));
  EXPECT_FALSE(surroundings.IsEmpty());

  // To the north, to the north-east, to the south and not far enough
  HiddenThings none;
  const double diagonal = M_PI / 4;
  auto hits = surroundings.Look(
      {MakeRay(0.0), MakeRay(diagonal), MakeRay(M_PI), MakeRay(0.0, 9.0)},
      &none);
  ASSERT_EQ(hits.size(), 4u);
  EXPECT_EQ(hits[0].thing, close);
  EXPECT_NEAR(hits[0].distance, 10.0, 1e-9);
  EXPECT_EQ(hits[1].thing, close);
  EXPECT_NEAR(hits[1].distance, 10.0 * std::sqrt(2.0), 1e-9);
  EXPECT_EQ(hits[2].thing, -1);
  EXPECT_EQ(hits[3].thing, -1);

  // Somebody who does not see the first one sees the one behind it
  HiddenThings hidden({"Clo*"});
  hits = surroundings.Look({MakeRay(0.0)}, &hidden);
  EXPECT_EQ(hits[0].thing, distant);
  EXPECT_NEAR(hits[0].distance, 20.0, 1e-9);
  EXPECT_TRUE(surroundings.Look({}, &none).empty());
}

TEST(Surroundings, PrepareTheRegionAroundTheRays) {
  Surroundings surroundings;
  const auto wall = std::make_shared<Wall>(11.0, 0);
  surroundings.Add(wall);
  HiddenThings none;
  Ray other = MakeRay(1.0, 5.0);
  other.from = Vector3d(-50.0, 2.0, -3.0);
  surroundings.Look({MakeRay(0.0, 20.0), MakeRay(2.0, 20.0), other}, &none);
  EXPECT_EQ(wall->prepared, 1);
  // It has all places that the rays can get to, and not much more
  const AlignedBox3d& region = wall->last_region;
  EXPECT_TRUE(region.contains(Vector3d(21.0, 2.0, -3.0)));
  EXPECT_TRUE(region.contains(Vector3d(-50.0, 2.0, -3.0)));
  EXPECT_LE(region.max().x(), 22.0);
  EXPECT_GE(region.min().x(), -71.0);
}

TEST(Surroundings, GiveTheSameAnswersForManyRays) {
  Surroundings surroundings;
  VisibleThings& things = surroundings.GetThings();
  for (int i = 0; i < 20; ++i) {
    surroundings.Add(std::make_shared<Wall>(
        30.0 - i, things.Add("Wall_" + std::to_string(i))));
  }
  HiddenThings none;
  std::vector<Ray> rays;
  for (int i = 0; i < 20000; ++i) rays.push_back(MakeRay(1e-4 * i));
  const auto hits = surroundings.Look(rays, &none);
  ASSERT_EQ(hits.size(), rays.size());
  for (size_t i = 0; i < rays.size(); ++i) {
    const double distance = 10.0 / std::cos(1e-4 * i);
    ASSERT_EQ(hits[i].thing, distance < 100.0 && distance > 0 ? 19 : -1) << i;
    if (hits[i].thing >= 0) {
      ASSERT_NEAR(hits[i].distance, distance, 1e-6) << i;
    }
  }
}

TEST(Surroundings, CanBeUsedByManyAtTheSameTime) {
  Surroundings surroundings;
  surroundings.Add(
      std::make_shared<Wall>(11.0, surroundings.GetThings().Add("Wall")));
  std::atomic<int> wrong{0};
  std::vector<std::thread> threads;
  for (int k = 0; k < 4; ++k) {
    threads.emplace_back([&, k]() {
      HiddenThings none;
      for (int i = 0; i < 50; ++i) {
        const int other = surroundings.GetThings().Add("Other");
        std::vector<Ray> rays(k % 2 == 0 ? 3 : 2000, MakeRay(0.0));
        for (const RayHit& hit : surroundings.Look(rays, &none))
          if (std::abs(hit.distance - 10.0) > 1e-9) ++wrong;
        surroundings.GetThings().Remove(other);
      }
    });
  }
  for (auto& thread : threads) thread.join();
  EXPECT_EQ(wrong, 0);
}
