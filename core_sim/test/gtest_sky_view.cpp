// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>

#include "gtest/gtest.h"
#include "ray_targets.hpp"
#include "sensors/sky_view.hpp"

namespace microsoft {
namespace projectairsim {
namespace {

using Eigen::Vector3d;
using Eigen::VectorXd;

constexpr double kDegrees = 3.14159265358979323846 / 180.0;

// An endless flat hillside
class Slope : public RayTarget {
 public:
  Slope(int thing, const Vector3d& point, const Vector3d& normal)
      : thing_(thing), point_(point), normal_(normal.normalized()) {}

  void Find(const Ray& ray, const HiddenThings& /*hidden*/,
            RayHit* hit) const override {
    const double distance =
        (point_ - ray.from).dot(normal_) / ray.direction.dot(normal_);
    if (!(distance > 0.0 && distance < hit->distance)) return;
    hit->distance = distance;
    hit->normal = normal_.cast<float>();
    hit->thing = thing_;
  }

 private:
  int thing_;
  Vector3d point_, normal_;
};

// Points to a satellite that is `east_of_north` and `up` over the horizon
// (degrees)
Vector3d Up(double up, double east_of_north) {
  return {std::cos(up * kDegrees) * std::cos(east_of_north * kDegrees),
          std::cos(up * kDegrees) * std::sin(east_of_north * kDegrees),
          -std::sin(up * kDegrees)};
}

class SkyViewTest : public testing::Test {
 protected:
  void AddBox(const Vector3d& low, const Vector3d& high, bool is_leaf = false,
              const std::string& name = "House") {
    const int thing = surroundings_.GetThings().Add(name);
    surroundings_.Add(std::make_shared<Box>(thing, low, high, is_leaf));
  }

  std::vector<SatelliteSignal> Hear(const std::vector<Vector3d>& satellites) {
    return sky_view_.GetSignals(satellites, place_, &surroundings_);
  }

  Surroundings surroundings_;
  SkyView sky_view_{"Drone"};
  const Vector3d place_{0.0, 0.0, -2.0};
};

const GeoPoint kHamburg(53.5, 10.0, 0.0f);

// The position that a GPS finds if it takes the satellites for as far away as
// `errors` say. This solves the real problem step by step.
Vector3d FindByHand(const std::vector<Vector3d>& satellites,
                    const VectorXd& errors) {
  constexpr double kFar = 2e7;
  Eigen::Vector4d found = Eigen::Vector4d::Zero();
  for (int round = 0; round < 5; ++round) {
    Eigen::MatrixXd slopes(satellites.size(), 4);
    VectorXd missing(satellites.size());
    for (size_t i = 0; i < satellites.size(); ++i) {
      const Vector3d way = kFar * satellites[i] - found.head<3>();
      slopes.row(i) << -way.normalized().transpose(), 1.0;
      missing[i] = kFar + errors[i] - way.norm() - found[3];
    }
    found += slopes.colPivHouseholderQr().solve(missing);
  }
  return found.head<3>();
}

TEST_F(SkyViewTest, KnowsWhereSatellitesFly) {
  for (const double latitude : {53.5, 0.0, -34.0, 80.0}) {
    // Seen from the ground, the sky turns around this point. No satellite ever
    // gets close to it. Those of GLONASS get closest, because their orbits lean
    // the most.
    const double ground = std::abs(latitude) * kDegrees, lean = 64.8 * kDegrees;
    const double limit =
        std::atan2(25510 * std::cos(lean) - 6371 * std::cos(ground),
                   25510 * std::sin(lean) - 6371 * std::sin(ground)) /
        kDegrees;
    const Vector3d pole = (latitude < 0.0 ? -1.0 : 1.0) *
                          Vector3d(std::cos(latitude * kDegrees), 0.0,
                                   -std::sin(latitude * kDegrees));
    double closest = 180.0, highest = 0.0, sum = 0.0;
    int most = 0, fewest = 1000;
    for (int minutes = 0; minutes < 2880; minutes += 10) {
      const auto satellites = SkyView::GetSatellites(
          GeoPoint(latitude, 10.0, 0.0f), 60.0 * minutes);
      most = std::max<int>(most, satellites.size());
      fewest = std::min<int>(fewest, satellites.size());
      sum += satellites.size();
      for (const Vector3d& satellite : satellites) {
        ASSERT_NEAR(satellite.norm(), 1.0, 1e-9);
        const double up = std::asin(-satellite.z()) / kDegrees;
        ASSERT_GE(up, 10.0);
        highest = std::max(highest, up);
        closest = std::min(closest, std::acos(satellite.dot(pole)) / kDegrees);
      }
    }
    EXPECT_GE(fewest, 20) << latitude;
    EXPECT_LE(most, 45) << latitude;
    EXPECT_GT(closest, limit - 1e-6) << latitude;
    EXPECT_LT(closest, limit + 1.0) << latitude;
    EXPECT_GT(highest, latitude > 70.0 ? 60.0 : 85.0) << latitude;
  }
}

TEST_F(SkyViewTest, LetsTheSatellitesMove) {
  const auto start = SkyView::GetSatellites(kHamburg, 0.0);
  // They need 11 to 14 hours for one round, and are lower at the sides
  const auto soon = SkyView::GetSatellites(kHamburg, 60.0);
  double fastest = 0.0;
  for (const Vector3d& satellite : start) {
    double closest = 180.0;
    for (const Vector3d& other : soon)
      closest =
          std::min(closest, std::acos(std::min(satellite.dot(other), 1.0)));
    if (-satellite.z() > std::sin(12.0 * kDegrees))
      fastest = std::max(fastest, closest / kDegrees);
  }
  EXPECT_GT(fastest, 0.4);
  EXPECT_LT(fastest, 0.8);
  // Elsewhere there are others
  const auto elsewhere =
      SkyView::GetSatellites(GeoPoint(53.5, 100.0, 0.0f), 0.0);
  EXPECT_FALSE(start[0].isApprox(elsewhere[0], 0.01));
}

TEST_F(SkyViewTest, HasNoErrorsUnderAnOpenSky) {
  const auto reception = sky_view_.Look(kHamburg, 0.0, place_, &surroundings_);
  EXPECT_TRUE(reception.has_fix);
  EXPECT_EQ(reception.satellites, SkyView::GetSatellites(kHamburg, 0.0).size());
  EXPECT_EQ(reception.stretch, Vector3d::Ones());
  EXPECT_EQ(reception.error, Vector3d::Zero());
}

TEST_F(SkyViewTest, FindsNoPositionInAHouse) {
  AddBox({-5, -5, -3.0}, {5, 5, -3.2});  // Roof
  AddBox({4.8, -5, 0}, {5, 5, -3.2});
  AddBox({-5, -5, 0}, {-4.8, 5, -3.2});
  AddBox({-5, 4.8, 0}, {5, 5, -3.2});
  AddBox({-5, -5, 0}, {5, -4.8, -3.2});
  const auto reception = sky_view_.Look(kHamburg, 0.0, place_, &surroundings_);
  EXPECT_FALSE(reception.has_fix);
  EXPECT_EQ(reception.satellites, 0);
}

TEST_F(SkyViewTest, HearsNoSatellitesBehindAWall) {
  AddBox({5, -100, 0}, {15, 100, -10});
  const auto satellites = SkyView::GetSatellites(kHamburg, 0.0);
  const auto signals = Hear(satellites);
  size_t number = 0;
  for (const Vector3d& satellite : satellites) {
    // How high the way to it is at the wall
    const double height =
        2.0 - satellite.z() / satellite.x() * (satellite.x() > 0 ? 5.0 : 1e9);
    if (satellite.x() > 0 && height < 10.0) continue;
    ASSERT_LT(number, signals.size());
    EXPECT_EQ(signals[number].direction, satellite);
    EXPECT_EQ(signals[number].loss, 0.0);
    ++number;
  }
  EXPECT_EQ(number, signals.size());
  EXPECT_LT(number, satellites.size());

  // It knows less about how far north it is than how far east
  const auto reception = SkyView::FindPosition(satellites, signals);
  EXPECT_TRUE(reception.has_fix);
  EXPECT_GT(reception.stretch.x(), 1.5);
  EXPECT_GT(reception.stretch.y(), 1.05);
  EXPECT_LT(reception.stretch.y(), reception.stretch.x());
}

TEST_F(SkyViewTest, HearsEchoesFromAWall) {
  const Vector3d satellite = Up(45, 180);  // in the south
  AddBox({-15, -10, 0}, {-5, 10, -10});
  EXPECT_TRUE(Hear({satellite}).empty());
  // The signal gets to a wall behind the drone, 8 m higher than the drone
  for (const double height : {9.0, 11.0}) {
    Surroundings surroundings;
    surroundings.Add(
        std::make_shared<Box>(surroundings.GetThings().Add("House"),
                              Vector3d(-15, -10, 0), Vector3d(-5, 10, -10)));
    surroundings.Add(
        std::make_shared<Box>(surroundings.GetThings().Add("Tower"),
                              Vector3d(8, -10, 0), Vector3d(18, 10, -height)));
    const auto signals =
        sky_view_.GetSignals({satellite}, place_, &surroundings);
    ASSERT_EQ(signals.size(), height > 10.0 ? 1 : 0) << height;
    if (signals.empty()) continue;
    EXPECT_EQ(signals[0].direction, satellite);
    EXPECT_EQ(signals[0].loss, 15.0);
    // 11.3 m to the wall, and that is also how much later it came by there
    EXPECT_NEAR(signals[0].error, 16.0 * std::cos(45 * kDegrees), 1e-3);
  }
}

TEST_F(SkyViewTest, HearsTheEchoThatComesFirst) {
  const Vector3d satellite = Up(45, 225);  // in the south-west
  for (const double north : {8.0, 20.0}) {
    // Between two houses, below something that blocks the direct way
    Surroundings surroundings;
    const int thing = surroundings.GetThings().Add("House");
    const double east = 28.0 - north;
    for (const auto& [low, high] :
         {std::make_pair(Vector3d(north, -60, 0), Vector3d(north + 5, 60, -60)),
          std::make_pair(Vector3d(-60, east, 0), Vector3d(60, east + 5, -60)),
          std::make_pair(Vector3d(-1.5, -1.5, -3), Vector3d(0, 0, -3.1))})
      surroundings.Add(std::make_shared<Box>(thing, low, high));
    const auto signals =
        sky_view_.GetSignals({satellite}, place_, &surroundings);
    ASSERT_EQ(signals.size(), 1) << north;
    EXPECT_NEAR(signals[0].error, 8.0, 1e-3) << north;
  }
}

TEST_F(SkyViewTest, HearsAHighHouseBehindALowOne) {
  AddBox({-1.5, -1, -3}, {-0.5, 1, -3.1});  // blocks the direct way
  AddBox({8, -30, 0}, {10, 30, -6});
  AddBox({20, -30, 0}, {30, 30, -40});
  const auto signals = Hear({Up(45, 180)});
  ASSERT_EQ(signals.size(), 1);
  EXPECT_NEAR(signals[0].error, 40.0 * std::cos(45 * kDegrees), 1e-3);
}

TEST_F(SkyViewTest, HearsNoEchoesFromTreesAndHills) {
  const Vector3d satellite = Up(60, 180);
  for (const std::string what : {"House", "Tree", "Hill"}) {
    Surroundings surroundings;
    const int thing = surroundings.GetThings().Add(what);
    surroundings.Add(std::make_shared<Box>(thing, Vector3d(-1, -1, -3),
                                           Vector3d(-0.2, 1, -3.1)));
    if (what == "Hill")
      surroundings.Add(std::make_shared<Slope>(thing, Vector3d(8, 0, -2),
                                               Vector3d(-1, 0, -1)));
    else
      surroundings.Add(std::make_shared<Box>(
          thing, Vector3d(8, -9, 0), Vector3d(18, 9, -30), what == "Tree"));
    EXPECT_EQ(sky_view_.GetSignals({satellite}, place_, &surroundings).size(),
              what == "House" ? 1 : 0)
        << what;
  }
}

TEST_F(SkyViewTest, HearsNoEchoesThatAreBlocked) {
  const Vector3d satellite = Up(45, 180);
  AddBox({8, -10, 0}, {18, 10, -30});
  AddBox({-15, -10, 0}, {-5, 10, -30});  // as high as the wall
  EXPECT_TRUE(Hear({satellite}).empty());
}

TEST_F(SkyViewTest, MixesEchoesWithWhatItHearsDirectly) {
  constexpr double kWaveLength = 0.1903;
  const double share = std::pow(10.0, -15.0 / 20.0);
  for (const double distance : {4.0, 4.05, 20.0}) {
    Surroundings surroundings;
    surroundings.Add(std::make_shared<Box>(
        surroundings.GetThings().Add("House"), Vector3d(distance, -30, 0),
        Vector3d(distance + 9, 30, -60)));
    const auto signals =
        sky_view_.GetSignals({Up(30, 160)}, place_, &surroundings);
    ASSERT_EQ(signals.size(), 1);
    EXPECT_EQ(signals[0].loss, 0.0);
    const double detour =
        2.0 * distance * std::cos(30 * kDegrees) * std::cos(20 * kDegrees);
    EXPECT_NEAR(signals[0].error,
                share * std::min(detour, 15.0) *
                    std::cos(2.0 * 180.0 * kDegrees * detour / kWaveLength),
                0.01)
        << distance;
  }
}

TEST_F(SkyViewTest, HearsLessThroughLeaves) {
  const std::vector<Vector3d> satellites = {Up(60, 0), Up(60, 180)};
  for (int leaves = 1; leaves <= 15; ++leaves) {
    AddBox({0.1, -9, -2.0 - leaves}, {9, 9, -2.01 - leaves}, true, "Tree");
    const auto signals = Hear(satellites);
    ASSERT_EQ(signals.size(), leaves <= 12 ? 2 : 1) << leaves;
    if (signals.size() == 2) {
      EXPECT_EQ(signals[0].loss, 2.0 * leaves);
    }
    EXPECT_EQ(signals.back().loss, 0.0);
  }
}

TEST_F(SkyViewTest, HearsNothingThroughAWallBehindLeaves) {
  AddBox({1, -9, 0}, {1.01, 9, -20}, true, "Tree");
  AddBox({2, -9, 0}, {3, 9, -20});
  EXPECT_TRUE(Hear({Up(30, 0)}).empty());
}

TEST_F(SkyViewTest, DoesNotSeeItsOwnRobot) {
  AddBox({-1, -1, -2.5}, {1, 1, -2.4}, false, "Drone");
  EXPECT_EQ(Hear({Up(80, 0)}).size(), 1);
}

TEST_F(SkyViewTest, KnowsWhatWrongDistancesDoToAPosition) {
  auto satellites = SkyView::GetSatellites(kHamburg, 0.0);
  std::mt19937 random(1);
  std::normal_distribution<double> error(0.0, 10.0);
  for (const size_t count : {satellites.size(), size_t{9}, size_t{5}}) {
    satellites.resize(count);
    std::vector<SatelliteSignal> signals(count);
    VectorXd errors(count);
    for (size_t i = 0; i < count; ++i) {
      signals[i].direction = satellites[i];
      signals[i].error = errors[i] = error(random);
    }
    const auto reception = SkyView::FindPosition(satellites, signals);
    ASSERT_TRUE(reception.has_fix);
    EXPECT_LT((reception.error - FindByHand(satellites, errors)).norm(),
              1e-3 * reception.error.norm())
        << count;
  }
}

TEST_F(SkyViewTest, KnowsHowMuchWorseFewSatellitesAre) {
  const auto satellites = SkyView::GetSatellites(kHamburg, 0.0);
  std::vector<Vector3d> few;
  std::vector<SatelliteSignal> signals;
  for (const Vector3d& satellite : satellites) {
    if (satellite.y() < 0.3) continue;
    few.push_back(satellite);
    signals.emplace_back();
    signals.back().direction = satellite;
  }
  std::mt19937 random(1);
  std::normal_distribution<double> error;
  const auto spread = [&](const std::vector<Vector3d>& heard) {
    Vector3d sum = Vector3d::Zero();
    for (int i = 0; i < 2000; ++i) {
      VectorXd errors(heard.size());
      for (auto& value : errors) value = error(random);
      sum += FindByHand(heard, errors).cwiseAbs2();
    }
    return Vector3d(sum.cwiseSqrt());
  };
  const Vector3d stretch = spread(few).cwiseQuotient(spread(satellites));
  const auto reception = SkyView::FindPosition(satellites, signals);
  for (int axis = 0; axis < 3; ++axis) {
    EXPECT_NEAR(reception.stretch[axis] / stretch[axis], 1.0, 0.08) << axis;
  }
}

TEST_F(SkyViewTest, TrustsWeakSignalsLess) {
  // Nine out of ten errors of a signal that is 10 dB weaker do not count
  std::vector<Vector3d> satellites;
  std::vector<SatelliteSignal> signals;
  for (const double east : {0, 90, 180, 270}) {
    for (int i = 0; i < 2; ++i) {
      satellites.push_back(Up(40, east));
      signals.emplace_back();
      signals.back().direction = satellites.back();
    }
  }
  satellites.push_back(Up(90, 0));
  signals.emplace_back();
  signals[0].loss = 10.0;
  signals[0].error = 11.0;
  const Vector3d weak = SkyView::FindPosition(satellites, signals).error;
  signals[0].error = signals[1].error = 1.0;
  const Vector3d both = SkyView::FindPosition(satellites, signals).error;
  EXPECT_GT(both.norm(), 0.3);
  EXPECT_LT((weak - both).norm(), 1e-9);
}

TEST_F(SkyViewTest, NeedsFourSatellitesInDifferentDirections) {
  const auto satellites = SkyView::GetSatellites(kHamburg, 0.0);
  const auto has_fix = [&satellites](const std::vector<Vector3d>& heard) {
    std::vector<SatelliteSignal> signals;
    for (const Vector3d& direction : heard) {
      signals.emplace_back();
      signals.back().direction = direction;
    }
    const auto reception = SkyView::FindPosition(satellites, signals);
    EXPECT_EQ(reception.satellites, heard.size());
    return reception.has_fix;
  };
  EXPECT_FALSE(has_fix({}));
  EXPECT_FALSE(has_fix({Up(80, 0), Up(30, 0), Up(30, 120)}));
  EXPECT_TRUE(has_fix({Up(80, 0), Up(30, 0), Up(30, 120), Up(30, 240)}));
  // Through a hole in the roof
  EXPECT_FALSE(has_fix({Up(90, 0), Up(85, 0), Up(85, 120), Up(85, 240)}));
}

}  // namespace
}  // namespace projectairsim
}  // namespace microsoft
