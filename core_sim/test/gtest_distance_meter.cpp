// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

// What a distance sensor measures, when, and with which errors

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "core_sim/message/distance_sensor_message.hpp"
#include "core_sim/rays/moving_place.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/sensors/distance_sensor.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "ray_targets.hpp"
#include "sensors/distance_meter.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr TimeNano kMillisecond = 1000000;

double Cos(double degrees) { return std::cos(degrees * kPi / 180.0); }

class DistanceMeterTest : public ::testing::Test {
 protected:
  DistanceMeterTest() {
    settings_.origin = Transform(Vector3::Zero(), Quaternion::Identity());
  }

  void AddWall(const std::string& name, double north, float reflectivity = 0.5f,
               double way = 0.0) {
    const int thing = surroundings_.GetThings().Add(name);
    surroundings_.Add(std::make_shared<Wall>(thing, north, reflectivity, way));
  }

  std::vector<DistanceSensorMessage> MeasureStep(TimeNano duration,
                                                 const Pose& start,
                                                 const Pose& end) {
    if (!meter_)
      meter_ = std::make_unique<DistanceMeter>(settings_, path_, "Drone1");
    const auto measured = meter_->Measure(
        time_, time_ + duration, MovingPlace(start, end), &surroundings_);
    time_ += duration;
    return measured;
  }

  float MeasureFrom(const Pose& pose) {
    const auto measured = MeasureStep(3 * kMillisecond, pose, pose);
    EXPECT_EQ(measured.size(), 1u);
    return measured.empty() ? -1.0f : measured[0].GetCurrentDistance();
  }

  // Many measurements from the same place
  std::vector<double> MeasureOften(int count, const Pose& pose = Pose()) {
    std::vector<double> distances;
    for (int i = 0; i < count; ++i) distances.push_back(MeasureFrom(pose));
    return distances;
  }

  DistanceSensorSettings settings_;
  std::string path_ = "/Sim/Scene/robots/Drone1/sensors/Altimeter";
  Surroundings surroundings_;
  std::unique_ptr<DistanceMeter> meter_;
  TimeNano time_ = 0;
};

double GetMean(const std::vector<double>& values) {
  double sum = 0.0;
  for (const double value : values) sum += value;
  return sum / values.size();
}

double GetSigma(const std::vector<double>& values) {
  const double mean = GetMean(values);
  double sum = 0.0;
  for (const double value : values) sum += (value - mean) * (value - mean);
  return std::sqrt(sum / values.size());
}

}  // namespace

TEST_F(DistanceMeterTest, MeasuresAlongItsXAxis) {
  AddWall("Wall", 10.0);
  // Half a metre ahead of the robot's middle, and turned to the right
  const Pose origin = MakePose(0.5, 0.0, -0.2, 60.0);
  settings_.origin = Transform(origin.position, origin.orientation);

  const auto measured =
      MeasureStep(3 * kMillisecond, MakePose(1, 0, 0), MakePose(1, 0, 0));

  ASSERT_EQ(measured.size(), 1u);
  EXPECT_NEAR(measured[0].GetCurrentDistance(), 8.5 / Cos(60.0), 1e-4);
  EXPECT_EQ(measured[0].GetTimeStamp(), 3 * kMillisecond);
  const Pose pose = measured[0].GetPose();
  EXPECT_LT((pose.position - Vector3(1.5f, 0.0f, -0.2f)).norm(), 1e-5f);
  EXPECT_LT(pose.orientation.angularDistance(origin.orientation), 1e-3f);
}

TEST_F(DistanceMeterTest, TellsWhatItCannotMeasure) {
  AddWall("Wall", 10.0);
  settings_.min_distance = 0.5f;
  settings_.max_distance = 8.0f;

  EXPECT_NEAR(MeasureFrom(MakePose(2.1, 0, 0)), 7.9, 1e-4);
  EXPECT_NEAR(MeasureFrom(MakePose(9.4, 0, 0)), 0.6, 1e-4);
  EXPECT_EQ(MeasureFrom(MakePose(1.9, 0, 0)), INFINITY);  // too far away
  EXPECT_EQ(MeasureFrom(MakePose(11, 0, 0)), INFINITY);   // nothing there
  EXPECT_EQ(MeasureFrom(MakePose(9.6, 0, 0)), 0.0f);      // too close
}

TEST_F(DistanceMeterTest, TellsWhatItCanMeasure) {
  settings_.min_distance = 0.5f;
  settings_.max_distance = 30.0f;
  settings_.beam_angle_deg = 90.0f;
  const auto measured = MeasureStep(3 * kMillisecond, Pose(), Pose());
  ASSERT_EQ(measured.size(), 1u);
  const auto told = nlohmann::json::from_msgpack(measured[0].Serialize());
  EXPECT_EQ(told["min_distance"], 0.5f);
  EXPECT_EQ(told["max_distance"], 30.0f);
  EXPECT_NEAR(told["beam_angle"].get<double>(), kPi / 2, 1e-6);
}

TEST_F(DistanceMeterTest, DoesNotSeeItsOwnRobot) {
  AddWall("Wall", 10.0);
  AddWall("Drone1", 1.0);
  EXPECT_NEAR(MeasureFrom(MakePose(0, 0, 0)), 10.0, 1e-4);
}

TEST_F(DistanceMeterTest, DoesNotSeeHiddenObjects) {
  AddWall("Wall", 10.0);
  AddWall("Smoke_1", 2.0);
  AddWall("Drone1", 1.0);
  settings_.hidden_objects = {"Fog*", "Smoke*"};
  EXPECT_NEAR(MeasureFrom(MakePose(0, 0, 0)), 10.0, 1e-4);
}

TEST_F(DistanceMeterTest, MeasuresAsOftenAsItIsTold) {
  AddWall("Wall", 10.0);
  settings_.report_frequency = 100.0f;

  std::vector<TimeNano> times;
  for (int step = 0; step < 14; ++step) {
    for (const auto& message :
         MeasureStep(3 * kMillisecond, MakePose(0, 0, 0), MakePose(0, 0, 0)))
      times.push_back(message.GetTimeStamp());
  }

  EXPECT_EQ(times,
            (std::vector<TimeNano>{10 * kMillisecond, 20 * kMillisecond,
                                   30 * kMillisecond, 40 * kMillisecond}));
}

TEST_F(DistanceMeterTest, MeasuresFromWhereTheRobotIsAtThatMoment) {
  AddWall("Wall", 10.0, 0.5f, 2.0);
  settings_.report_frequency = 200.0f;

  // It flies 4 m in 20 ms, and the wall goes 2 m ahead
  const auto measured =
      MeasureStep(20 * kMillisecond, MakePose(0, 0, 0), MakePose(4, 0, 0));

  ASSERT_EQ(measured.size(), 4u);
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(measured[i].GetTimeStamp(), (i + 1) * 5 * kMillisecond);
    const double part = (i + 1) * 0.25;
    EXPECT_NEAR(measured[i].GetPose().position.x(), 4.0 * part, 1e-5);
    EXPECT_NEAR(measured[i].GetCurrentDistance(),
                (10.0 - 2.0 * (1.0 - part)) - 4.0 * part, 1e-4);
  }
}

TEST_F(DistanceMeterTest, TakesTheNearestThingInItsBeam) {
  AddWall("Wall", 10.0);
  const Pose turned = MakePose(0, 0, 0, 30.0);
  EXPECT_NEAR(MeasureFrom(turned), 10.0 / Cos(30.0), 1e-4);

  // 10 degrees to each side
  meter_.reset();
  settings_.beam_angle_deg = 20.0f;
  EXPECT_NEAR(MeasureFrom(turned), 10.0 / Cos(20.0), 1e-4);
  EXPECT_NEAR(MeasureFrom(MakePose(0, 0, 0, -30.0)), 10.0 / Cos(20.0), 1e-4);
  // The rays between its middle and its edge
  EXPECT_NEAR(MeasureFrom(MakePose(0, 0, 0, 3.0)), 10.0, 0.01);
}

TEST_F(DistanceMeterTest, HasTheErrorsThatItIsGiven) {
  AddWall("Wall", 10.0);
  EXPECT_NEAR(GetSigma(MeasureOften(100)), 0.0, 1e-5);

  // The same everywhere
  meter_.reset();
  settings_.range_noise_sigma = settings_.range_noise_sigma_max = 0.05f;
  auto distances = MeasureOften(4000);
  EXPECT_NEAR(GetMean(distances), 10.0, 0.004);
  EXPECT_NEAR(GetSigma(distances), 0.05, 0.003);

  // A wide beam must not make it measure too little
  meter_.reset();
  settings_.beam_angle_deg = 1.0f;
  distances = MeasureOften(4000);
  EXPECT_NEAR(GetMean(distances), 10.0, 0.004);
  EXPECT_NEAR(GetSigma(distances), 0.05, 0.003);
}

TEST_F(DistanceMeterTest, MeasuresDarkThingsLessExactly) {
  AddWall("Dark wall", 10.0, 0.1f);
  AddWall("White wall", 30.0, 0.8f);
  settings_.range_noise_sigma = 0.01f;
  settings_.range_noise_sigma_max = 0.1f;
  const double dark = GetSigma(MeasureOften(1000, MakePose(0, 0, 0)));
  const double white = GetSigma(MeasureOften(1000, MakePose(20, 0, 0)));
  EXPECT_GT(white, 0.009);
  EXPECT_GT(dark, 2 * white);
}

TEST_F(DistanceMeterTest, StaysInItsRangeInSpiteOfErrors) {
  AddWall("Wall", 9.99);
  settings_.range_noise_sigma = settings_.range_noise_sigma_max = 0.05f;
  settings_.max_distance = 10.0f;
  int too_far = 0;
  for (const double distance : MeasureOften(100)) {
    if (distance > 10.0) {
      EXPECT_TRUE(std::isinf(distance)) << distance;
      ++too_far;
    }
  }
  EXPECT_NEAR(too_far, 50, 25);

  meter_.reset();
  settings_.min_distance = 10.0f;
  settings_.max_distance = 40.0f;
  int too_close = 0;
  for (const double distance : MeasureOften(100)) {
    if (distance < 10.0) {
      EXPECT_EQ(distance, 0.0);
      ++too_close;
    }
  }
  EXPECT_NEAR(too_close, 50, 25);
}

TEST_F(DistanceMeterTest, SeesDarkThingsLessFar) {
  AddWall("Dark wall", 10.0, 0.1f);
  settings_.max_distance = 40.0f;
  settings_.range_at_10_percent = 15.0f;

  const auto count_seen = [&](double north) {
    int seen = 0;
    for (const double distance : MeasureOften(1000, MakePose(north, 0, 0)))
      seen += std::isfinite(distance);
    return seen;
  };
  EXPECT_EQ(count_seen(5.0), 1000);
  EXPECT_NEAR(count_seen(-5.0), 900, 40);  // what data sheets mean by a range
  EXPECT_EQ(count_seen(-15.0), 0);
}

TEST_F(DistanceMeterTest, HasTheSameErrorsForTheSameSeed) {
  AddWall("Wall", 10.0);
  settings_.range_noise_sigma = settings_.range_noise_sigma_max = 0.05f;
  const auto measure = [&](const std::string& path, int seed) {
    meter_.reset();
    path_ = path;
    settings_.noise_seed = seed;
    return MeasureOften(10);
  };
  const auto first = measure("/Drone1/sensors/Down", 1);
  EXPECT_EQ(measure("/Drone1/sensors/Down", 1), first);
  EXPECT_NE(measure("/Drone1/sensors/Down", 2), first);
  EXPECT_NE(measure("/Drone1/sensors/Up", 1), first);
}

}  // namespace projectairsim
}  // namespace microsoft
