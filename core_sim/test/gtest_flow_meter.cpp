// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// What an optical flow sensor measures, when, and with which errors

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "core_sim/message/optical_flow_message.hpp"
#include "core_sim/rays/moving_place.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/sensors/optical_flow_sensor.hpp"
#include "gtest/gtest.h"
#include "sensors/flow_meter.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AngleAxisd;
using Eigen::Vector2d;
using Eigen::Vector3d;

constexpr TimeNano kMillisecond = 1000000;
constexpr double kStep = 0.003;  // s
const Vector3d kNorth = Vector3d::UnitX(), kEast = Vector3d::UnitY(),
               kDown = Vector3d::UnitZ();

// A flat floor of endless size. It can move, and there can be a table of
// another height on its northern half.
class Floor : public RayTarget {
 public:
  void Find(const Ray& ray, const HiddenThings& hidden,
            RayHit* hit) const override {
    if (hidden.Has(0) || !is_there) return;
    for (const bool is_table : {true, false}) {
      const double height = is_table ? table : 0.0;
      const double distance =
          (-height - ray.from.z() - ray.still_to_come * movement.z()) /
          ray.direction.z();
      if (!(distance > 0.0 && distance < hit->distance)) continue;
      if (is_table && ray.from.x() + distance * ray.direction.x() < edge)
        continue;
      *hit = {distance, -kDown.cast<float>(), 0, 0.5f, movement.cast<float>()};
    }
  }

  bool is_there = true;
  double table = 0.0;                    // m, how high it is
  double edge = 0.0;                     // m, to the north
  Vector3d movement = Vector3d::Zero();  // m, in each step
};

// How something flies that starts at `place` and is turned by `turn`
struct Flight {
  Vector3d place = {0, 0, -2};
  AngleAxisd turn = AngleAxisd(0.0, kDown);
  Vector3d speed = Vector3d::Zero();      // m/s
  Vector3d turn_rate = Vector3d::Zero();  // rad/s, along its own axes
};

class FlowMeterTest : public ::testing::Test {
 protected:
  FlowMeterTest() {
    // It looks down, and what is ahead is at the top of its picture
    settings_.origin =
        Transform(Vector3::Zero(),
                  Quaternion(AngleAxisd(-M_PI / 2, kEast).cast<float>()));
    surroundings_.GetThings().Add("Floor");
    surroundings_.Add(floor_);
  }

  std::vector<OpticalFlowMessage> Fly(const Flight& flight, int steps,
                                      TimeNano step = 3 * kMillisecond) {
    if (!meter_)
      meter_ = std::make_unique<FlowMeter>(settings_, path_, "Drone1");
    std::vector<OpticalFlowMessage> all;
    const double dt = step * 1e-9;
    const double angle = flight.turn_rate.norm();
    const Vector3d axis =
        angle > 0 ? Vector3d(flight.turn_rate / angle) : kDown;
    for (int i = 0; i < steps; ++i) {
      MovingPlace way;
      way.start = flight.place + i * dt * flight.speed;
      way.end = flight.place + (i + 1) * dt * flight.speed;
      way.start_turn = flight.turn * AngleAxisd(i * dt * angle, axis);
      way.end_turn = flight.turn * AngleAxisd((i + 1) * dt * angle, axis);
      for (const auto& message :
           meter_->Measure(time_, time_ + step, way, &surroundings_)) {
        all.push_back(message);
      }
      time_ += step;
    }
    return all;
  }

  // The flow of this flight in rad/s, to the right and down
  Vector2d GetFlow(const Flight& flight) {
    const auto all = Fly(flight, 10);  // 30 ms
    EXPECT_EQ(all.size(), 3u);
    Vector2d sum = Vector2d::Zero();
    double time = 0.0;
    for (const auto& message : all) {
      sum += Vector2d(message.GetFlowX(), message.GetFlowY());
      time += message.GetIntegrationTime();
      quality_ = message.GetQuality();
    }
    EXPECT_NEAR(time, 0.03, 1e-6);
    return sum / time;
  }

  void Expect(const Flight& flight, const Vector2d& expected, int quality = 255,
              double error = 1e-4) {
    const Vector2d flow = GetFlow(flight);
    EXPECT_LT((flow - expected).norm(), error)
        << flow.transpose() << " instead of " << expected.transpose();
    EXPECT_EQ(quality_, quality);
  }

  OpticalFlowSettings settings_;
  std::string path_ = "/Sim/Scene/robots/Drone1/sensors/Flow";
  std::shared_ptr<Floor> floor_ = std::make_shared<Floor>();
  Surroundings surroundings_;
  std::unique_ptr<FlowMeter> meter_;
  TimeNano time_ = 0;
  int quality_ = -1;
};

}  // namespace

// Twice as high, everything looks half as fast
TEST_F(FlowMeterTest, SeesTheGroundGoBy) {
  Flight flight;
  Expect(flight, {0, 0});
  flight.speed = {1, 0, 0};
  Expect(flight, {0, 0.5});  // The ground goes down in the picture
  flight.speed = {0, 1, 0};
  Expect(flight, {-0.5, 0});
  flight.speed = {-3, 2, 0};
  flight.place.z() = -4;
  Expect(flight, {-0.5, -0.75});

  // It only knows its own directions
  flight.turn = AngleAxisd(M_PI / 2, kDown);
  Expect(flight, {-0.75, 0.5});
  // Straight up or down, its picture only grows or shrinks
  flight.speed = {0, 0, 1};
  Expect(flight, {0, 0});
}

// Like PX4 has it: turning to the right about an axis of the drone gives a
// positive flow, x about the one ahead and y about the one to the right
TEST_F(FlowMeterTest, SeesItsOwnTurns) {
  Flight flight;
  flight.turn_rate = {0.6, 0, 0};
  Expect(flight, {0.6, 0});
  flight.turn_rate = {0, 0.6, 0};
  Expect(flight, {0, 0.6});
  flight.turn_rate = {0, 0, 0.6};
  Expect(flight, {0, 0});
  flight.turn_rate = {-0.3, 0.2, 0};
  flight.speed = {1, 2, 0};
  Expect(flight, {-0.3 - 1.0, 0.2 + 0.5}, 255, 2e-3);
}

TEST_F(FlowMeterTest, CanSitAnywhereOnItsRobot) {
  // It looks ahead, at a wall. Its place moves when the robot turns.
  settings_.origin =
      Transform(Vector3(0, 0, -1),
                Quaternion(AngleAxisd(-M_PI / 2, kEast).cast<float>()));
  Flight flight;
  flight.place.z() = -1;
  flight.turn_rate = {0.5, 0, 0};
  Expect(flight, {0.5 - 0.25, 0}, 255, 1e-3);
}

// The flow only depends on how far away the ground is along its own axis
TEST_F(FlowMeterTest, SeesTheSameIfItLeans) {
  Flight flight;
  flight.turn = AngleAxisd(0.3, kEast);  // nose up
  flight.speed = {0, 2, 0};
  Expect(flight, {-2.0 / (2.0 / std::cos(0.3)), 0});
  // It climbs, and is 2 m high in the middle of the flight
  flight.speed = flight.turn * Vector3d(2, 0, 0);
  flight.place -= 0.015 * flight.speed;
  Expect(flight, {0, 2.0 / (2.0 / std::cos(0.3))}, 255, 5e-4);
}

TEST_F(FlowMeterTest, SeesWhatElseMoves) {
  Flight flight;
  floor_->movement = kStep * Vector3d(1, 0, 0);
  Expect(flight, {0, -0.5});
  floor_->movement = kStep * Vector3d(0, 1, 0);
  Expect(flight, {0.5, 0});
  flight.speed = {0, 1, 0};
  Expect(flight, {0, 0});

  // The ground sinks during a step with two measurements
  meter_.reset();
  time_ = 0;
  floor_->movement = {0, 0, 0.1};
  const auto all = Fly(flight, 1, 20 * kMillisecond);
  ASSERT_EQ(all.size(), 2u);
  EXPECT_NEAR(all[0].GetFlowX(), -0.01 / 1.9, 1e-6);
  EXPECT_NEAR(all[1].GetFlowX(), -0.01 / 1.95, 1e-6);
}

// Half of its picture shows a table that is twice as close
TEST_F(FlowMeterTest, TellsTheMeanOfItsPicture) {
  Flight flight;
  flight.speed = {0, 1, 0};
  floor_->table = 1.0;
  // Its rays are in rows, and the one in the middle still sees the table
  Expect(flight, {-(3 * 1.0 + 2 * 0.5) / 5, 0});
  floor_->edge = 2.0;
  Expect(flight, {-0.5, 0});
}

// What it adds up belongs exactly to the time that it tells
TEST_F(FlowMeterTest, MeasuresAsOftenAsItIsTold) {
  time_ = 4 * kMillisecond;
  Flight flight;
  flight.speed = {2, 0, 0};
  auto all = Fly(flight, 9);  // until 31 ms
  ASSERT_EQ(all.size(), 3u);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(all[i].GetTimeStamp(), (i + 1) * 10 * kMillisecond);
    const float time = i == 0 ? 0.006f : 0.01f;
    EXPECT_FLOAT_EQ(all[i].GetIntegrationTime(), time);
    EXPECT_NEAR(all[i].GetFlowY(), time * 1.0f, 1e-6f);
    EXPECT_EQ(all[i].GetQuality(), 255);
  }

  // Long steps
  meter_.reset();
  time_ = 0;
  all = Fly(flight, 2, 20 * kMillisecond);
  ASSERT_EQ(all.size(), 4u);
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(all[i].GetTimeStamp(), (i + 1) * 10 * kMillisecond);
    EXPECT_FLOAT_EQ(all[i].GetIntegrationTime(), 0.01f);
    EXPECT_NEAR(all[i].GetFlowY(), 0.01f, 1e-6f);
  }

  // In every step
  settings_.report_frequency = 0;
  meter_.reset();
  time_ = 7 * kMillisecond;
  all = Fly(flight, 3);
  ASSERT_EQ(all.size(), 3u);
  EXPECT_EQ(all[0].GetTimeStamp(), 10 * kMillisecond);
  EXPECT_EQ(all[1].GetTimeStamp(), 13 * kMillisecond);
  EXPECT_FLOAT_EQ(all[1].GetIntegrationTime(), 0.003f);

  // Nothing happens in a pause
  EXPECT_TRUE(Fly(flight, 1, 0).empty());
}

TEST_F(FlowMeterTest, TellsHowMuchItCouldFollow) {
  Flight flight;
  flight.speed = {0, 1, 0};
  floor_->is_there = false;
  Expect(flight, {0, 0}, 0);
  floor_->is_there = true;
  Expect(flight, {-0.5, 0});

  // Something is so close to a part of its picture that it is a blur
  floor_->table = 1.95;
  Expect(flight, {-0.5, 0}, 255 * 2 / 5);
  floor_->edge = -5;
  Expect(flight, {0, 0}, 0);
  floor_->edge = 5;
  flight.place.z() = -0.07;
  Expect(flight, {0, 0}, 0);
  flight.place.z() = -0.09;
  flight.speed = {0, 0.1, 0};
  Expect(flight, {-0.1 / 0.09, 0});
  flight.speed = {0, 10, 0};
  flight.place.z() = -400;
  Expect(flight, {-10.0 / 400, 0});
  flight.place.z() = -600;
  Expect(flight, {0, 0}, 0);

  // The picture goes by too fast
  flight.place.z() = -2;
  flight.speed = {14.6, 0, 0};
  Expect(flight, {0, 7.3});
  flight.speed = {15, 0, 0};
  Expect(flight, {0, 0}, 0);
  flight.turn_rate = {0, -3, 0};
  Expect(flight, {0, 4.5}, 255, 0.4);
  flight.speed.setZero();
  flight.turn_rate = {7.5, 0, 0};
  Expect(flight, {0, 0}, 0);

  // It has lost it for a part of the time
  meter_.reset();
  time_ = 0;
  flight.turn_rate.setZero();
  flight.speed = {2, 0, 0};
  Fly(flight, 1, 4 * kMillisecond);
  floor_->is_there = false;
  const auto all = Fly(flight, 1, 6 * kMillisecond);
  ASSERT_EQ(all.size(), 1u);
  EXPECT_EQ(all[0].GetQuality(), 102);
  EXPECT_NEAR(all[0].GetFlowY(), 0.004, 1e-6);
  EXPECT_FLOAT_EQ(all[0].GetIntegrationTime(), 0.01f);
}

TEST_F(FlowMeterTest, DoesNotSeeItsOwnRobot) {
  meter_ = std::make_unique<FlowMeter>(settings_, path_, "Floor");
  Flight flight;
  flight.speed = {1, 0, 0};
  Expect(flight, {0, 0}, 0);
}

TEST_F(FlowMeterTest, DoesNotSeeHiddenObjects) {
  settings_.hidden_objects = {"Fl*r"};
  Flight flight;
  flight.speed = {1, 0, 0};
  Expect(flight, {0, 0}, 0);
}

TEST_F(FlowMeterTest, HasTheErrorsOfARealOne) {
  settings_.scale_factor = 1.1f;
  Flight flight;
  flight.speed = {1, 0, 0};
  Expect(flight, {0, 0.55});

  settings_.flow_noise_sigma = 0.2f;
  const auto measure = [&]() {
    meter_.reset();
    time_ = 0;
    std::vector<Vector2d> errors;
    for (const auto& message : Fly(flight, 5000)) {
      const double time = message.GetIntegrationTime();
      errors.emplace_back(message.GetFlowX() / time,
                          message.GetFlowY() / time - 0.55);
    }
    return errors;
  };
  const auto errors = measure();
  ASSERT_EQ(errors.size(), 1500u);
  Vector2d mean = Vector2d::Zero(), square = Vector2d::Zero();
  double both = 0.0;
  for (const auto& error : errors) {
    mean += error / 1500;
    square += error.cwiseAbs2() / 1500;
    both += error.x() * error.y() / 1500;
  }
  EXPECT_LT(mean.norm(), 0.02);
  EXPECT_NEAR(std::sqrt(square.x()), 0.2, 0.01);
  EXPECT_NEAR(std::sqrt(square.y()), 0.2, 0.01);
  EXPECT_NEAR(both, 0.0, 0.004);

  // The same again, but not for another sensor or number
  EXPECT_EQ(measure(), errors);
  settings_.noise_seed = 1;
  EXPECT_NE(measure(), errors);
  settings_.noise_seed = 0;
  path_ = "/Sim/Scene/robots/Drone2/sensors/Flow";
  EXPECT_NE(measure(), errors);

  // Where it sees nothing, there are no errors, but later ones stay the same
  path_ = "/Sim/Scene/robots/Drone1/sensors/Flow";
  meter_.reset();
  time_ = 0;
  floor_->is_there = false;
  for (const auto& message : Fly(flight, 1000)) {
    EXPECT_EQ(message.GetFlowX(), 0.0f);
    EXPECT_EQ(message.GetFlowY(), 0.0f);
    EXPECT_EQ(message.GetQuality(), 0);
  }
  floor_->is_there = true;
  const auto later = Fly(flight, 10);
  ASSERT_EQ(later.size(), 3u);
  EXPECT_FLOAT_EQ(later[2].GetFlowX() / 0.01f, errors[302].x());
}

TEST_F(FlowMeterTest, CanBeSentAndReadAgain) {
  const OpticalFlowMessage message(5, 0.01f, 0.1f, -0.2f, 99);
  OpticalFlowMessage copy;
  EXPECT_EQ(copy.GetTimeStamp(), 0);
  EXPECT_EQ(copy.GetQuality(), 0);
  copy.Deserialize(message.Serialize());
  EXPECT_EQ(copy.GetTimeStamp(), 5);
  EXPECT_EQ(copy.GetIntegrationTime(), 0.01f);
  EXPECT_EQ(copy.GetFlowX(), 0.1f);
  EXPECT_EQ(copy.GetFlowY(), -0.2f);
  EXPECT_EQ(copy.GetQuality(), 99);
  EXPECT_EQ(copy.GetType(), MessageType::kOpticalFlow);
}

}  // namespace projectairsim
}  // namespace microsoft
