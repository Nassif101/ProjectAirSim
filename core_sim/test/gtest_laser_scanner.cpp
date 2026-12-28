// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

// When a laser scanner fires its lasers, where they point, and what it tells
// about what comes back

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "core_sim/message/lidar_message.hpp"
#include "core_sim/rays/moving_place.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/sensors/lidar.hpp"
#include "gtest/gtest.h"
#include "sensors/laser_scanner.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr TimeNano kMillisecond = 1000000;

double ToDegrees(double radians) { return radians * 180.0 / kPi; }

// Four lasers that turn ten times per second and fire 1,000 times per second
LidarSettings MakeSmallScanner() {
  LidarSettings settings;
  settings.lidar_kind = LidarKind::kGenericCylindrical;
  settings.origin = Transform(Vector3::Zero(), Quaternion::Identity());
  settings.number_of_channels = 4;
  settings.range = 100.0f;
  settings.points_per_second = 4000;
  settings.report_frequency = 10.0f;
  settings.horizontal_rotation_frequency = 10.0f;
  settings.vertical_fov_upper_deg = 15.0f;
  settings.vertical_fov_lower_deg = -15.0f;
  return settings;
}

// Endless and upright, seen from both sides. Moves north by `way` in each step.
class Wall : public RayTarget {
 public:
  Wall(int thing, double north, float reflectivity, double way = 0.0)
      : thing_(thing), north_(north), reflectivity_(reflectivity), way_(way) {}

  void Find(const Ray& ray, const HiddenThings& hidden,
            RayHit* hit) const override {
    if (hidden.Has(thing_)) return;
    const double north = north_ - way_ * ray.still_to_come;
    const double distance = (north - ray.from.x()) / ray.direction.x();
    if (!(distance > 0.0 && distance < hit->distance)) return;
    hit->distance = distance;
    hit->normal =
        Eigen::Vector3f::UnitX() * (ray.direction.x() > 0 ? -1.0f : 1.0f);
    hit->thing = thing_;
    hit->reflectivity = reflectivity_;
  }

 private:
  int thing_;
  double north_;
  float reflectivity_;
  double way_;
};

// Notes down the rays that it gets
class Witness : public RayTarget {
 public:
  void Find(const Ray& ray, const HiddenThings&, RayHit*) const override {
    std::lock_guard<std::mutex> lock(mutex_);
    rays_.push_back(ray);
  }

  std::vector<Ray> GetRays() const {
    auto rays = rays_;
    std::sort(rays.begin(), rays.end(), [](const Ray& a, const Ray& b) {
      return a.still_to_come > b.still_to_come;
    });
    return rays;
  }

 private:
  mutable std::mutex mutex_;
  mutable std::vector<Ray> rays_;
};

Pose MakePose(double x, double y, double z, double yaw_deg = 0.0) {
  const double half = yaw_deg * kPi / 360.0;
  return Pose(Vector3(x, y, z),
              Quaternion(std::cos(half), 0.0f, 0.0f, std::sin(half)));
}

// A scanner in a place where there is something to see
class LaserScannerTest : public ::testing::Test {
 protected:
  int AddWall(const std::string& name, double north, float reflectivity,
              double way = 0.0) {
    const int thing = surroundings_.GetThings().Add(name);
    surroundings_.Add(std::make_shared<Wall>(thing, north, reflectivity, way));
    return thing;
  }

  void Start() {
    scanner_ = std::make_unique<LaserScanner>(settings_, path_, "Drone1");
  }

  // Steps of 3 ms while the robot stays where it is
  void ScanUntil(TimeNano end) {
    while (time_ < end) ScanStep(3 * kMillisecond, pose_, pose_);
  }

  void ScanStep(TimeNano duration, const Pose& start, const Pose& end) {
    if (!scanner_) Start();
    const auto scans = scanner_->Scan(time_, time_ + duration,
                                      MovingPlace(start, end), &surroundings_);
    scans_.insert(scans_.end(), scans.begin(), scans.end());
    time_ += duration;
  }

  Vector3 GetPoint(const LidarMessage& scan, size_t index) const {
    const auto points = scan.GetPointCloud();
    return Vector3(points[3 * index], points[3 * index + 1],
                   points[3 * index + 2]);
  }

  LidarSettings settings_ = MakeSmallScanner();
  std::string path_ = "/Sim/SceneTest/robots/Drone1/sensors/lidar1";
  Pose pose_ = MakePose(0, 0, 0);
  Surroundings surroundings_;
  std::unique_ptr<LaserScanner> scanner_;
  TimeNano time_ = 0;
  std::vector<LidarMessage> scans_;
};

// The average of some numbers, and how much they differ from it
struct Spread {
  double average = 0.0;
  double deviation = 0.0;
};

Spread GetSpread(const std::vector<double>& values) {
  Spread spread;
  for (const double value : values) spread.average += value / values.size();
  for (const double value : values) {
    const double away = value - spread.average;
    spread.deviation += away * away / values.size();
  }
  spread.deviation = std::sqrt(spread.deviation);
  return spread;
}

// How it was before in Unreal, with the angles in degrees
struct Rosette {
  double horizontal;
  double vertical;
};

Rosette GetRosette(const LidarSettings& settings, double seconds) {
  const double major = std::fmod(
      2 * kPi * settings.horizontal_rotation_frequency * seconds, 2 * kPi);
  const double minor = std::fmod(
      2 * kPi * settings.vertical_rotation_frequency * seconds, 2 * kPi);
  const double x = 0.5 * std::cos(major) + 0.5 * std::cos(minor);
  const double y = 0.5 * std::sin(major) - 0.5 * std::sin(minor);
  double away = std::atan2(y, x) - major;
  if (away > kPi) away -= 2 * kPi;
  if (away <= -kPi) away += 2 * kPi;
  double horizontal = ToDegrees(major + away * settings.radial_scaling);
  if (horizontal < 0) horizontal += 360.0;
  if (horizontal >= 360.0) horizontal -= 360.0;
  const double vertical_range =
      settings.vertical_fov_upper_deg - settings.vertical_fov_lower_deg;
  return {horizontal,
          std::hypot(x, y) * vertical_range + settings.vertical_fov_lower_deg};
}

}  // namespace

TEST(ScanPattern, FiresAllLasersTogetherAndTurnsToTheRight) {
  const ScanPattern pattern(MakeSmallScanner());
  // Also ten days after the start
  for (const TimeNano start : {TimeNano(0), 864000000 * kMillisecond}) {
    const auto lasers = pattern.GetLasers(start, start + 100 * kMillisecond);
    ASSERT_EQ(lasers.size(), 400u);
    for (size_t i = 0; i < lasers.size(); ++i) {
      const int firing = static_cast<int>(i / 4);
      const int channel = static_cast<int>(i % 4);
      EXPECT_EQ(lasers[i].time, start + firing * kMillisecond);
      EXPECT_EQ(lasers[i].channel, channel);
      EXPECT_NEAR(ToDegrees(lasers[i].azimuth), firing * 3.6, 1e-5);
      // The first one points the highest
      EXPECT_NEAR(ToDegrees(lasers[i].elevation), 15.0 - 10.0 * channel, 1e-6);
      EXPECT_EQ(lasers[i].height, 0.0);
    }
  }
}

TEST(ScanPattern, FiresTheSameInOneStepAndInMany) {
  auto settings = MakeSmallScanner();
  settings.points_per_second = 100000;  // 25,000 times per second
  settings.number_of_channels = 3;      // which is not a whole number of ns
  settings.horizontal_rotation_frequency = 7.3f;
  const ScanPattern pattern(settings);

  // Also a day after the start
  for (const TimeNano start : {TimeNano(0), TimeNano(86400) * 1000000000}) {
    const auto at_once = pattern.GetLasers(start, start + 60 * kMillisecond);
    std::vector<Laser> in_steps;
    for (TimeNano time = start; time < start + 60 * kMillisecond;
         time += 3 * kMillisecond) {
      const auto lasers = pattern.GetLasers(time, time + 3 * kMillisecond);
      in_steps.insert(in_steps.end(), lasers.begin(), lasers.end());
    }

    ASSERT_EQ(at_once.size(), 6000u);
    ASSERT_EQ(in_steps.size(), at_once.size());
    for (size_t i = 0; i < at_once.size(); ++i) {
      ASSERT_EQ(in_steps[i].time, at_once[i].time);
      ASSERT_EQ(in_steps[i].channel, at_once[i].channel);
      ASSERT_EQ(in_steps[i].azimuth, at_once[i].azimuth);
      ASSERT_EQ(at_once[i].time - start,
                static_cast<TimeNano>(i / 3) * 3 * 1000000000 / 100000);
    }
  }
}

TEST(ScanPattern, FiresOnlyInItsFieldOfView) {
  auto settings = MakeSmallScanner();
  const auto count = [&settings](float start, float end) {
    settings.horizontal_fov_start_deg = start;
    settings.horizontal_fov_end_deg = end;
    const auto lasers = ScanPattern(settings).GetLasers(0, 100 * kMillisecond);
    for (const auto& laser : lasers) {
      const double azimuth = ToDegrees(laser.azimuth);
      EXPECT_GE(azimuth, 0.0);
      EXPECT_LT(azimuth, 360.0);
    }
    return lasers.size() / 4;
  };

  EXPECT_EQ(count(0.0f, 360.0f), 100u);
  EXPECT_EQ(count(-180.0f, 180.0f), 100u);
  EXPECT_EQ(count(1.0f, 90.0f), 25u);    // 3.6, 7.2 ... 90
  EXPECT_EQ(count(-45.0f, 45.0f), 25u);  // over the front
  EXPECT_EQ(count(315.0f, 45.0f), 25u);
  EXPECT_EQ(count(45.0f, 315.0f), 75u);
}

TEST(ScanPattern, PointsASingleLaserToTheUpperAngle) {
  auto settings = MakeSmallScanner();
  settings.number_of_channels = 1;
  const auto lasers = ScanPattern(settings).GetLasers(0, 1);
  ASSERT_EQ(lasers.size(), 1u);
  EXPECT_NEAR(ToDegrees(lasers[0].elevation), 15.0, 1e-6);
}

TEST(ScanPattern, FiresNothingWithoutPoints) {
  auto settings = MakeSmallScanner();
  settings.points_per_second = 0;
  EXPECT_TRUE(ScanPattern(settings).GetLasers(0, kMillisecond).empty());
  settings.points_per_second = -5;
  EXPECT_TRUE(ScanPattern(settings).GetLasers(0, kMillisecond).empty());
  settings = MakeSmallScanner();
  settings.number_of_channels = 0;
  EXPECT_TRUE(ScanPattern(settings).GetLasers(0, kMillisecond).empty());
  settings = MakeSmallScanner();
  EXPECT_TRUE(ScanPattern(settings).GetLasers(5, 5).empty());
  EXPECT_TRUE(ScanPattern(settings).GetLasers(5, 2).empty());
}

TEST(ScanPattern, TurnsToTheLeftWithANegativeFrequency) {
  auto settings = MakeSmallScanner();
  settings.horizontal_rotation_frequency = -10.0f;
  const auto lasers = ScanPattern(settings).GetLasers(0, 3 * kMillisecond);
  ASSERT_EQ(lasers.size(), 12u);
  EXPECT_NEAR(ToDegrees(lasers[0].azimuth), 0.0, 1e-9);
  EXPECT_NEAR(ToDegrees(lasers[4].azimuth), 356.4, 1e-9);
  EXPECT_NEAR(ToDegrees(lasers[8].azimuth), 352.8, 1e-9);
}

TEST(ScanPattern, DrawsARosette) {
  LidarSettings settings;
  settings.lidar_kind = LidarKind::kGenericRosette;
  settings.number_of_channels = 1;
  settings.points_per_second = 100000;
  settings.vertical_fov_lower_deg = -90.0f;
  settings.vertical_fov_upper_deg = -54.8f;

  struct Shape {
    float horizontal_frequency;
    float vertical_frequency;
    float radial_scaling;
  };
  for (const auto& shape :
       {Shape{11.0f, 100.0f, 1.0f}, Shape{11.664f, 170.0f, 0.375f},
        Shape{10.0f, -35.0f, 1.5f}}) {
    settings.horizontal_rotation_frequency = shape.horizontal_frequency;
    settings.vertical_rotation_frequency = shape.vertical_frequency;
    settings.radial_scaling = shape.radial_scaling;
    const auto lasers = ScanPattern(settings).GetLasers(0, 200 * kMillisecond);
    ASSERT_EQ(lasers.size(), 20000u);
    double highest = -90.0, lowest = 90.0;
    for (const auto& laser : lasers) {
      const double elevation = ToDegrees(laser.elevation);
      highest = std::max(highest, elevation);
      lowest = std::min(lowest, elevation);
      const auto expected = GetRosette(settings, laser.time * 1e-9);
      ASSERT_NEAR(elevation, expected.vertical, 1e-4);
      // The angle makes a jump where it goes through the middle
      if (expected.vertical < -89.9) continue;
      const double away =
          std::remainder(ToDegrees(laser.azimuth) - expected.horizontal, 360.0);
      ASSERT_NEAR(away, 0.0, 1e-3) << laser.time;
    }
    EXPECT_NEAR(highest, -54.8, 0.1);
    EXPECT_NEAR(lowest, -90.0, 0.1);
  }
}

TEST(ScanPattern, SpreadsTheLasersOfARosette) {
  LidarSettings settings;
  settings.lidar_kind = LidarKind::kGenericRosette;
  settings.number_of_channels = 6;
  settings.points_per_second = 6000;  // 1,000 times per second
  settings.horizontal_rotation_frequency = 11.0f;
  settings.vertical_rotation_frequency = 100.0f;
  settings.vertical_fov_lower_deg = 0.0f;
  settings.vertical_fov_upper_deg = 30.0f;
  settings.distance_between_lasers = 2.0f;  // cm
  settings.angle_between_lasers_pitch_max = 0.15f;
  settings.angle_between_lasers_pitch_min = 0.01f;
  settings.angle_between_lasers_yaw_max = 1.1f;
  settings.angle_between_lasers_yaw_min = 0.9f;
  const auto lasers = ScanPattern(settings).GetLasers(0, 20 * kMillisecond);
  ASSERT_EQ(lasers.size(), 120u);

  for (int firing = 0; firing < 20; ++firing) {
    const auto middle = GetRosette(settings, firing * 1e-3);
    // The spread changes over half a turn in 20 ms
    const double progress = kPi * firing / 20;
    const double pitch = 0.14 * std::cos(progress) + 0.01;
    const double yaw = 0.2 * std::sin(progress) + 0.9;
    for (int channel = 0; channel < 6; ++channel) {
      const auto& laser = lasers[firing * 6 + channel];
      EXPECT_EQ(laser.time, firing * kMillisecond);
      EXPECT_EQ(laser.channel, channel);
      EXPECT_NEAR(laser.height, (channel - 2.5) * 0.02, 1e-9);
      EXPECT_NEAR(ToDegrees(laser.elevation),
                  middle.vertical + (channel - 2.5) * pitch, 1e-4);
      EXPECT_NEAR(
          std::remainder(ToDegrees(laser.azimuth) -
                             (middle.horizontal + (channel - 2.5) * yaw),
                         360.0),
          0.0, 1e-4);
      EXPECT_GE(laser.azimuth, 0.0);
      EXPECT_LT(laser.azimuth, 2 * kPi);
    }
  }
}

TEST_F(LaserScannerTest, TellsWhatItsLasersGetTo) {
  const int wall = AddWall("Wall", 10.0, 0.4f);
  pose_ = MakePose(1, 2, -3);
  ScanUntil(102 * kMillisecond);

  ASSERT_EQ(scans_.size(), 1u);
  const auto& scan = scans_[0];
  const auto points = scan.GetPointCloud();
  const auto labels = scan.GetSegmentationCloud();
  const auto intensities = scan.GetIntensityCloud();
  const auto channels = scan.GetLaserIndexCloud();
  // It is 9 m away and gets to 100 m, which is up to 84.8 degrees to the sides
  ASSERT_EQ(labels.size(), 4u * 47);
  ASSERT_EQ(points.size(), 3 * labels.size());
  ASSERT_EQ(intensities.size(), labels.size());
  ASSERT_EQ(channels.size(), labels.size());
  EXPECT_TRUE(scan.GetAzimuthElevationRangeCloud().empty());
  EXPECT_TRUE(scan.GetTimeCloud().empty());

  const int label = surroundings_.GetThings().GetLabel(wall);
  for (size_t i = 0; i < labels.size(); ++i) {
    const auto point = GetPoint(scan, i);
    EXPECT_NEAR(point.x(), 9.0, 1e-5);
    const double elevation =
        ToDegrees(std::atan2(-point.z(), std::hypot(point.x(), point.y())));
    EXPECT_NEAR(elevation, 15.0 - 10.0 * channels[i], 1e-4);
    EXPECT_EQ(labels[i], label);
    EXPECT_NEAR(intensities[i], 0.4 * 9.0 / point.norm(), 1e-6);
  }
  // Turns to the right, so that y grows
  EXPECT_NEAR(GetPoint(scan, 0).y(), 0.0, 1e-6);
  EXPECT_NEAR(GetPoint(scan, 4).y(), 9.0 * std::tan(3.6 * kPi / 180), 1e-5);

  EXPECT_EQ(scan.GetTimeStamp(), 100 * kMillisecond);
  EXPECT_TRUE(scan.GetPose().position.isApprox(Vector3(1, 2, -3), 1e-6f));
}

TEST_F(LaserScannerTest, ReportsWholeScansFromTheNextOneOn) {
  settings_.report_no_return_points = true;
  time_ = 1023 * kMillisecond;  // somewhere in a scan
  ScanUntil(1430 * kMillisecond);

  ASSERT_EQ(scans_.size(), 3u);
  for (size_t i = 0; i < scans_.size(); ++i) {
    EXPECT_EQ(scans_[i].GetTimeStamp(), (1200 + 100 * i) * kMillisecond);
    EXPECT_EQ(scans_[i].GetSegmentationCloud().size(), 400u);
  }
}

TEST_F(LaserScannerTest, ReportsAtTheEndOfAStepIfTheScanEndsThere) {
  settings_.report_no_return_points = true;
  settings_.report_frequency = 100.0f;
  ScanStep(5 * kMillisecond, pose_, pose_);
  EXPECT_EQ(scans_.size(), 0u);
  ScanStep(5 * kMillisecond, pose_, pose_);
  ASSERT_EQ(scans_.size(), 1u);
  EXPECT_EQ(scans_[0].GetTimeStamp(), 10 * kMillisecond);
  EXPECT_EQ(scans_[0].GetSegmentationCloud().size(), 40u);
}

TEST_F(LaserScannerTest, ReportsEvery20MsIfItMayChoose) {
  settings_.report_no_return_points = true;
  settings_.report_frequency = 0.0f;
  ScanUntil(63 * kMillisecond);
  ASSERT_EQ(scans_.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(scans_[i].GetTimeStamp(), (20 + 20 * i) * kMillisecond);
    EXPECT_EQ(scans_[i].GetSegmentationCloud().size(), 80u);
  }

  // Also in steps that are longer
  scans_.clear();
  ScanStep(37 * kMillisecond, pose_, pose_);  // until 100
  ASSERT_EQ(scans_.size(), 2u);
  EXPECT_EQ(scans_[0].GetTimeStamp(), 80 * kMillisecond);
  EXPECT_EQ(scans_[1].GetTimeStamp(), 100 * kMillisecond);
  EXPECT_EQ(scans_[0].GetSegmentationCloud().size(), 80u);
  EXPECT_EQ(scans_[1].GetSegmentationCloud().size(), 80u);
}

TEST_F(LaserScannerTest, BeginsAnewAfterABreak) {
  settings_.report_no_return_points = true;
  ScanUntil(330 * kMillisecond);
  EXPECT_EQ(scans_.size(), 3u);
  time_ += 30 * kMillisecond;
  ScanUntil(480 * kMillisecond);
  EXPECT_EQ(scans_.size(), 3u);
  ScanUntil(500 * kMillisecond);
  ASSERT_EQ(scans_.size(), 4u);
  EXPECT_EQ(scans_[3].GetTimeStamp(), 500 * kMillisecond);
  EXPECT_EQ(scans_[3].GetSegmentationCloud().size(), 400u);
}

TEST_F(LaserScannerTest, FiresFromWhereTheRobotIsAtThatMoment) {
  AddWall("Wall", 50.0, 0.5f);
  settings_.number_of_channels = 1;
  settings_.vertical_fov_upper_deg = 0.0f;
  settings_.points_per_second = 1000;
  settings_.horizontal_rotation_frequency = 0.0f;  // always ahead
  settings_.report_point_times = true;
  // 20 m/s forward, in steps that are not the same as the scans
  for (int i = 0; i < 15; ++i) {
    ScanStep(7 * kMillisecond, MakePose(i * 0.14, 0, 0),
             MakePose((i + 1) * 0.14, 0, 0));
  }
  ASSERT_EQ(scans_.size(), 1u);
  const auto times = scans_[0].GetTimeCloud();
  ASSERT_EQ(times.size(), 100u);
  for (int i = 0; i < 100; ++i) {
    EXPECT_NEAR(times[i], (i - 100) * 1e-3, 1e-7);  // before the time stamp
    EXPECT_NEAR(GetPoint(scans_[0], i).x(), 50.0 - i * 0.02, 1e-5);
  }
  EXPECT_NEAR(scans_[0].GetPose().position.x(), 2.0, 1e-5);
}

TEST_F(LaserScannerTest, TurnsWithTheRobot) {
  auto witness = std::make_shared<Witness>();
  surroundings_.Add(witness);
  settings_.number_of_channels = 1;
  settings_.vertical_fov_upper_deg = 0.0f;
  settings_.points_per_second = 1000;
  settings_.horizontal_rotation_frequency = 0.0f;
  settings_.origin = Transform(Vector3(1, 0, 0.5f), Quaternion::Identity());
  // 300 degrees per second to the right
  ScanStep(10 * kMillisecond, MakePose(5, 5, -5, 90), MakePose(5, 5, -5, 93));

  const auto rays = witness->GetRays();
  ASSERT_EQ(rays.size(), 10u);
  for (int i = 0; i < 10; ++i) {
    const double turn = (90.0 + i * 0.3) * kPi / 180;
    const Eigen::Vector3d ahead(std::cos(turn), std::sin(turn), 0);
    EXPECT_NEAR(rays[i].still_to_come, 1.0 - 0.1 * i, 1e-9);
    EXPECT_NEAR((rays[i].direction - ahead).norm(), 0.0, 1e-6);
    // The scanner sits 1 m ahead of the middle and 0.5 m below it
    const Eigen::Vector3d place = Eigen::Vector3d(5, 5, -4.5) + ahead;
    EXPECT_NEAR((rays[i].from - place).norm(), 0.0, 1e-5);
    EXPECT_EQ(rays[i].farthest, 100.0);
  }
}

TEST_F(LaserScannerTest, SeesMovingThingsWhereTheyWere) {
  AddWall("Truck", 30.0, 0.5f, 0.3);  // 100 m/s away, at 30 m after each step
  settings_.number_of_channels = 1;
  settings_.vertical_fov_upper_deg = 0.0f;
  settings_.points_per_second = 1000;
  settings_.horizontal_rotation_frequency = 0.0f;
  settings_.report_frequency = 0.0f;
  ScanUntil(21 * kMillisecond);
  ASSERT_EQ(scans_.size(), 1u);
  for (int i = 0; i < 20; ++i) {
    EXPECT_NEAR(GetPoint(scans_[0], i).x(), 29.7 + (i % 3) * 0.1, 1e-5);
  }
}

TEST_F(LaserScannerTest, CanTellThePointsThatDidNotComeBack) {
  const int wall = AddWall("Wall", 10.0, 0.4f);
  settings_.report_no_return_points = true;
  settings_.no_return_point_value = Vector3(7, 8, 9);
  settings_.report_azimuth_elevation_range = true;
  settings_.report_point_times = true;
  ScanUntil(102 * kMillisecond);

  ASSERT_EQ(scans_.size(), 1u);
  const auto labels = scans_[0].GetSegmentationCloud();
  const auto intensities = scans_[0].GetIntensityCloud();
  const auto channels = scans_[0].GetLaserIndexCloud();
  const auto angles = scans_[0].GetAzimuthElevationRangeCloud();
  ASSERT_EQ(labels.size(), 400u);
  ASSERT_EQ(intensities.size(), 400u);
  ASSERT_EQ(channels.size(), 400u);
  ASSERT_EQ(angles.size(), 1200u);
  ASSERT_EQ(scans_[0].GetTimeCloud().size(), 400u);
  int missing = 0;
  for (size_t i = 0; i < 400; ++i) {
    EXPECT_EQ(channels[i], static_cast<int>(i % 4));
    EXPECT_NEAR(angles[3 * i], (i / 4) * 3.6 * kPi / 180, 1e-6);
    EXPECT_NEAR(angles[3 * i + 1], (15.0 - 10.0 * (i % 4)) * kPi / 180, 1e-6);
    const auto point = GetPoint(scans_[0], i);
    if (labels[i] == -1) {
      ++missing;
      EXPECT_EQ(point, Vector3(7, 8, 9));
      EXPECT_EQ(intensities[i], 0.0f);
      EXPECT_EQ(angles[3 * i + 2], -1.0f);
    } else {
      EXPECT_EQ(labels[i], surroundings_.GetThings().GetLabel(wall));
      EXPECT_NEAR(point.x(), 10.0, 1e-5);
      EXPECT_NEAR(angles[3 * i + 2], point.norm(), 1e-4);
    }
  }
  EXPECT_EQ(missing, 400 - 4 * 47);
}

TEST_F(LaserScannerTest, CanLeaveOutThePoints) {
  AddWall("Wall", 10.0, 0.4f);
  settings_.report_point_cloud = false;
  settings_.report_azimuth_elevation_range = true;
  ScanUntil(102 * kMillisecond);
  ASSERT_EQ(scans_.size(), 1u);
  EXPECT_TRUE(scans_[0].GetPointCloud().empty());
  EXPECT_EQ(scans_[0].GetAzimuthElevationRangeCloud().size(), 3u * 4 * 47);
  EXPECT_EQ(scans_[0].GetSegmentationCloud().size(), 4u * 47);
}

TEST_F(LaserScannerTest, CanPointTheMiddleOfItsPatternElsewhere) {
  AddWall("Wall", 20.0, 0.4f);
  // Straight down in the pattern is ahead of the scanner
  settings_ = LidarSettings();
  settings_.lidar_kind = LidarKind::kGenericRosette;
  settings_.origin = Transform(Vector3(0, 0, 0), Quaternion::Identity());
  settings_.scan_orientation =
      TransformUtils::ToQuaternion(0, static_cast<float>(kPi / 2), 0);
  settings_.number_of_channels = 1;
  settings_.points_per_second = 10000;
  settings_.report_frequency = 10.0f;
  settings_.vertical_rotation_frequency = 100.0f;
  settings_.vertical_fov_lower_deg = -90.0f;
  settings_.vertical_fov_upper_deg = -60.0f;
  pose_ = MakePose(0, 0, 0, 180.0);  // looks away from the wall
  ScanUntil(102 * kMillisecond);
  ASSERT_EQ(scans_.size(), 1u);
  EXPECT_TRUE(scans_[0].GetSegmentationCloud().empty());

  pose_ = MakePose(0, 0, 0, 0.0);
  scans_.clear();
  ScanUntil(306 * kMillisecond);
  ASSERT_FALSE(scans_.empty());
  const auto& scan = scans_.back();
  ASSERT_EQ(scan.GetSegmentationCloud().size(), 1000u);
  double widest = 0.0;
  for (size_t i = 0; i < 1000; ++i) {
    const auto point = GetPoint(scan, i);
    EXPECT_NEAR(point.x(), 20.0, 1e-4);
    widest = std::max<double>(widest, std::hypot(point.y(), point.z()));
  }
  EXPECT_NEAR(widest, 20.0 * std::tan(30.0 * kPi / 180), 0.02);
}

TEST_F(LaserScannerTest, FiresFromWhereEachLaserSits) {
  AddWall("Wall", 10.0, 0.4f);
  settings_.lidar_kind = LidarKind::kGenericRosette;
  settings_.horizontal_rotation_frequency = 0.0f;
  settings_.vertical_rotation_frequency = 0.0f;
  settings_.vertical_fov_lower_deg = 0.0f;
  settings_.vertical_fov_upper_deg = 0.0f;
  settings_.distance_between_lasers = 10.0f;  // cm
  settings_.report_azimuth_elevation_range = true;
  ScanUntil(102 * kMillisecond);
  ASSERT_EQ(scans_.size(), 1u);
  ASSERT_EQ(scans_[0].GetSegmentationCloud().size(), 400u);
  const auto angles = scans_[0].GetAzimuthElevationRangeCloud();
  for (size_t i = 0; i < 400; ++i) {
    const double up = (static_cast<double>(i % 4) - 1.5) * 0.1;
    const auto point = GetPoint(scans_[0], i);
    EXPECT_NEAR((point - Vector3(10, 0, -up)).norm(), 0.0, 1e-5);
    // From the middle of the scanner, as the point
    EXPECT_NEAR(angles[3 * i + 2], std::hypot(10.0, up), 1e-5);
  }
}

TEST_F(LaserScannerTest, SeesItsOwnRobotOnlyIfItMay) {
  const int own = AddWall("Drone1", 0.5, 0.3f);
  const int other = AddWall("Wall", 5.0, 0.3f);
  ScanUntil(102 * kMillisecond);
  settings_.disable_self_hits = true;
  Start();
  ScanUntil(300 * kMillisecond);

  ASSERT_EQ(scans_.size(), 2u);
  const auto first = scans_[0].GetSegmentationCloud();
  const auto second = scans_[1].GetSegmentationCloud();
  ASSERT_FALSE(first.empty());
  ASSERT_FALSE(second.empty());
  for (const int label : first) {
    EXPECT_EQ(label, surroundings_.GetThings().GetLabel(own));
  }
  for (const int label : second) {
    EXPECT_EQ(label, surroundings_.GetThings().GetLabel(other));
  }
}

TEST_F(LaserScannerTest, IsBlindRightInFrontOfIt) {
  AddWall("Wall", 0.3, 0.5f);
  AddWall("Behind", 5.0, 0.5f);
  settings_.min_range = 0.4f;
  ScanUntil(102 * kMillisecond);
  ASSERT_EQ(scans_.size(), 1u);
  const auto labels = scans_[0].GetSegmentationCloud();
  ASSERT_FALSE(labels.empty());
  // Only where the wall is farther away because it is to the side
  for (size_t i = 0; i < labels.size(); ++i) {
    EXPECT_GE(GetPoint(scans_[0], i).norm(), 0.4);
    EXPECT_NEAR(GetPoint(scans_[0], i).x(), 0.3, 1e-6);
  }
}

// Straight ahead at a wall, 100,000 times per second
class LaserErrorsTest : public LaserScannerTest {
 protected:
  void SetUp() override {
    settings_.number_of_channels = 1;
    settings_.vertical_fov_upper_deg = 0.0f;
    settings_.points_per_second = 100000;
    settings_.horizontal_rotation_frequency = 0.0f;
    settings_.report_no_return_points = true;
    settings_.report_azimuth_elevation_range = true;
  }

  // The ranges of the next 10,000 points, -1 if nothing came back
  std::vector<double> GetRanges() {
    scans_.clear();
    ScanUntil((time_ / (100 * kMillisecond) + 1) * 100 * kMillisecond +
              kMillisecond);
    std::vector<double> ranges;
    if (scans_.empty()) return ranges;
    const auto cloud = scans_.back().GetAzimuthElevationRangeCloud();
    for (size_t i = 2; i < cloud.size(); i += 3) ranges.push_back(cloud[i]);
    return ranges;
  }

  static double GetShareSeen(const std::vector<double>& ranges) {
    const auto seen = std::count_if(ranges.begin(), ranges.end(),
                                    [](double range) { return range >= 0; });
    return static_cast<double>(seen) / ranges.size();
  }

  // The same scanner in another place
  class Another;
  std::unique_ptr<Another> MakeAnother() const;
};

class LaserErrorsTest::Another : public LaserErrorsTest {
 public:
  using LaserErrorsTest::AddWall;
  using LaserErrorsTest::GetRanges;
  using LaserErrorsTest::path_;
  using LaserErrorsTest::settings_;

 private:
  void TestBody() override {}
};

std::unique_ptr<LaserErrorsTest::Another> LaserErrorsTest::MakeAnother() const {
  auto another = std::make_unique<Another>();
  another->settings_ = settings_;
  return another;
}

TEST_F(LaserErrorsTest, AreNoneByDefault) {
  AddWall("Wall", 99.9, 0.02f);
  const auto ranges = GetRanges();
  ASSERT_EQ(ranges.size(), 10000u);
  for (const double range : ranges) ASSERT_NEAR(range, 99.9, 1e-4);
}

TEST_F(LaserErrorsTest, MakeTheRangeUncertain) {
  AddWall("Wall", 10.0, 0.5f);
  settings_.range_noise_sigma = 0.02f;
  settings_.range_noise_sigma_max = 0.02f;
  const auto ranges = GetRanges();
  ASSERT_EQ(ranges.size(), 10000u);
  const auto spread = GetSpread(ranges);
  EXPECT_NEAR(spread.average, 10.0, 0.001);
  EXPECT_NEAR(spread.deviation, 0.02, 0.0006);
  // The point is moved along the laser
  const auto points = scans_.back().GetPointCloud();
  for (size_t i = 0; i < ranges.size(); ++i) {
    ASSERT_NEAR(points[3 * i], ranges[i], 1e-5);
    ASSERT_NEAR(points[3 * i + 1], 0.0, 1e-5);
    ASSERT_NEAR(points[3 * i + 2], 0.0, 1e-5);
  }
}

TEST_F(LaserErrorsTest, GrowWithTheDistanceAndOnDarkThings) {
  settings_.range = 100.0f;
  settings_.range_noise_sigma = 0.01f;
  settings_.range_noise_sigma_max = 0.05f;
  const auto get_deviation = [this](double distance, float reflectivity) {
    auto another = MakeAnother();
    another->AddWall("Wall", distance, reflectivity);
    return GetSpread(another->GetRanges()).deviation;
  };
  // The echo of a bright wall gets four times as weak at twice the distance
  EXPECT_NEAR(get_deviation(1.0, 0.8f), 0.010, 0.0004);
  EXPECT_NEAR(get_deviation(25.0, 0.8f), 0.0125, 0.0005);
  EXPECT_NEAR(get_deviation(50.0, 0.8f), 0.020, 0.0008);
  EXPECT_NEAR(get_deviation(99.0, 0.8f), 0.0492, 0.002);
  EXPECT_NEAR(get_deviation(25.0, 0.1f), 0.030, 0.0012);
  // Never more than that
  EXPECT_NEAR(get_deviation(90.0, 0.1f), 0.050, 0.002);
}

TEST_F(LaserErrorsTest, AreThoseOfARealScanner) {
  // From the curves in the data sheet of the Ouster OS1, revision 7
  settings_.range = 170.0f;
  settings_.range_at_10_percent = 90.0f;
  settings_.range_noise_sigma = 0.005f;
  settings_.range_noise_sigma_max = 0.03f;
  const auto get_deviation = [this](double distance, float reflectivity) {
    auto another = MakeAnother();
    another->AddWall("Wall", distance, reflectivity);
    auto ranges = another->GetRanges();
    ranges.erase(std::remove(ranges.begin(), ranges.end(), -1.0), ranges.end());
    return GetSpread(ranges).deviation;
  };
  EXPECT_NEAR(get_deviation(30.0, 0.1f), 0.0077, 0.0008);
  EXPECT_NEAR(get_deviation(50.0, 0.1f), 0.0122, 0.0008);
  EXPECT_NEAR(get_deviation(70.0, 0.1f), 0.0195, 0.0008);
  EXPECT_NEAR(get_deviation(90.0, 0.1f), 0.0295, 0.0008);
  EXPECT_NEAR(get_deviation(50.0, 0.9f), 0.0058, 0.0008);
  EXPECT_NEAR(get_deviation(90.0, 0.9f), 0.0083, 0.0008);
}

TEST_F(LaserErrorsTest, LoseWeakEchoes) {
  settings_.range = 120.0f;
  settings_.range_at_10_percent = 40.0f;
  const auto get_share = [this](double distance, float reflectivity) {
    auto another = MakeAnother();
    another->AddWall("Wall", distance, reflectivity);
    return GetShareSeen(another->GetRanges());
  };
  // As it stands in data sheets: seen nine times out of ten at this distance
  EXPECT_NEAR(get_share(40.0, 0.1f), 0.9, 0.012);
  EXPECT_NEAR(get_share(119.9, 0.8f), 0.9, 0.012);
  // Always if it is closer, and soon never if it is farther away
  EXPECT_EQ(get_share(20.0, 0.1f), 1.0);
  EXPECT_EQ(get_share(60.0, 0.8f), 1.0);
  EXPECT_LT(get_share(50.0, 0.1f), 0.5);
  EXPECT_LT(get_share(60.0, 0.1f), 0.01);
  EXPECT_EQ(get_share(100.0, 0.1f), 0.0);
  EXPECT_EQ(get_share(130.0, 1.0f), 0.0);
  // Something in between gets in between
  EXPECT_EQ(get_share(60.0, 0.4f), 1.0);
  EXPECT_LT(get_share(110.0, 0.4f), 0.2);
}

TEST_F(LaserErrorsTest, TellNothingAboutLostEchoes) {
  settings_.range = 120.0f;
  settings_.range_at_10_percent = 40.0f;
  const int wall = AddWall("Wall", 40.0, 0.1f);
  const auto ranges = GetRanges();
  ASSERT_EQ(ranges.size(), 10000u);
  const auto labels = scans_.back().GetSegmentationCloud();
  const auto intensities = scans_.back().GetIntensityCloud();
  const int label = surroundings_.GetThings().GetLabel(wall);
  for (size_t i = 0; i < ranges.size(); ++i) {
    const bool is_seen = ranges[i] >= 0.0;
    ASSERT_NEAR(ranges[i], is_seen ? 40.0 : -1.0, 1e-4);
    ASSERT_EQ(labels[i], is_seen ? label : -1);
    ASSERT_NEAR(intensities[i], is_seen ? 0.1 : 0.0, 1e-6);
  }
}

TEST_F(LaserErrorsTest, LoseEchoesOfFlatAngles) {
  // At 60 degrees only half as much comes back
  settings_.range = 120.0f;
  settings_.range_at_10_percent = 40.0f;
  settings_.vertical_fov_upper_deg = 60.0f;
  AddWall("Wall", 20.0, 0.2f);  // 40 m along the laser
  EXPECT_NEAR(GetShareSeen(GetRanges()), 0.9, 0.012);
}

TEST_F(LaserErrorsTest, MakeTheDirectionUncertain) {
  AddWall("Wall", 10.0, 0.5f);
  settings_.vertical_fov_upper_deg = 45.0f;
  settings_.angle_noise_sigma_deg = 0.1f;
  const auto ranges = GetRanges();
  ASSERT_EQ(ranges.size(), 10000u);
  // It tells the direction that it should have, so that the point is off. Up
  // and down changes the range to an upright wall at 45 degrees by as much as
  // it moves the laser, and right and left hardly at all.
  const auto spread = GetSpread(ranges);
  const double range = 10.0 * std::sqrt(2.0);
  EXPECT_NEAR(spread.average, range, 0.002);
  EXPECT_NEAR(spread.deviation, range * 0.1 * kPi / 180, 0.0008);
  const auto angles = scans_.back().GetAzimuthElevationRangeCloud();
  EXPECT_NEAR(angles[0], 0.0, 1e-6);
  EXPECT_NEAR(angles[1], kPi / 4, 1e-6);
  for (size_t i = 0; i < ranges.size(); ++i) {
    const Vector3 point = GetPoint(scans_.back(), i);
    ASSERT_NEAR(point.x(), ranges[i] / std::sqrt(2.0), 1e-5);
    ASSERT_NEAR(point.y(), 0.0, 1e-5);
    ASSERT_NEAR(point.z(), -ranges[i] / std::sqrt(2.0), 1e-5);
  }
}

TEST_F(LaserErrorsTest, MoveTheLasersInAllDirections) {
  const auto witness = std::make_shared<Witness>();
  surroundings_.Add(witness);
  settings_.angle_noise_sigma_deg = 0.1f;
  ScanUntil(100 * kMillisecond);
  std::vector<double> right, up, both;
  for (const Ray& ray : witness->GetRays()) {
    EXPECT_NEAR(ray.direction.norm(), 1.0, 1e-9);
    right.push_back(ToDegrees(ray.direction.y()));
    up.push_back(ToDegrees(-ray.direction.z()));
    both.push_back(right.back() * up.back());
  }
  ASSERT_GE(right.size(), 10000u);
  EXPECT_NEAR(GetSpread(right).average, 0.0, 0.004);
  EXPECT_NEAR(GetSpread(right).deviation, 0.1, 0.003);
  EXPECT_NEAR(GetSpread(up).average, 0.0, 0.004);
  EXPECT_NEAR(GetSpread(up).deviation, 0.1, 0.003);
  // Independent of each other
  EXPECT_NEAR(GetSpread(both).average, 0.0, 0.0004);
}

TEST_F(LaserErrorsTest, AreTheSameForTheSameSeed) {
  settings_.range_noise_sigma = 0.02f;
  settings_.range_noise_sigma_max = 0.02f;
  const auto get_ranges = [this](uint32_t seed, const std::string& path) {
    auto another = MakeAnother();
    another->settings_.noise_seed = seed;
    another->path_ = path;
    another->AddWall("Wall", 10.0, 0.5f);
    return another->GetRanges();
  };
  const auto ranges = get_ranges(1, path_);
  ASSERT_EQ(ranges.size(), 10000u);
  EXPECT_EQ(ranges, get_ranges(1, path_));
  EXPECT_NE(ranges, get_ranges(2, path_));
  EXPECT_NE(ranges,
            get_ranges(1, "/Sim/SceneTest/robots/Drone2/sensors/lidar1"));
}

TEST_F(LaserErrorsTest, DoNotDependOnWhatTheOtherLasersSee) {
  settings_.horizontal_rotation_frequency = 10.0f;
  settings_.range_noise_sigma = 0.02f;
  settings_.range_at_10_percent = 50.0f;
  settings_.angle_noise_sigma_deg = 0.1f;
  const auto one = MakeAnother(), two = MakeAnother();
  one->AddWall("Ahead", 10.0, 0.5f);
  two->AddWall("Ahead", 10.0, 0.5f);
  two->AddWall("Behind", -10.0, 0.5f);
  const auto ranges = one->GetRanges(), more_ranges = two->GetRanges();
  ASSERT_EQ(ranges.size(), 10000u);
  ASSERT_EQ(more_ranges.size(), ranges.size());
  size_t count = 0, more_count = 0;
  for (size_t i = 0; i < ranges.size(); ++i) {
    if (more_ranges[i] >= 0.0) ++more_count;
    if (ranges[i] < 0.0) continue;
    ++count;
    ASSERT_EQ(more_ranges[i], ranges[i]);
  }
  EXPECT_GT(count, 4000u);
  EXPECT_NEAR(more_count, 2.0 * count, 0.02 * count);
}

}  // namespace projectairsim
}  // namespace microsoft
