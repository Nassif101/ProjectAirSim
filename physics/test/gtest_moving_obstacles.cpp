// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "collision_stepper_test.hpp"

namespace microsoft {
namespace projectairsim {
namespace {

using Eigen::Affine3d;
using Eigen::AngleAxisd;
using Eigen::Translation3d;

const Vector3d kFloat(0, 0, -kGravity);  // the push that carries a vehicle

Affine3d At(double x, double y, double z, double yaw = 0.0) {
  return Translation3d(x, y, z) * AngleAxisd(yaw, Vector3d::UnitZ());
}

class MovingObstaclesTest : public CollisionStepperTest {
 protected:
  // What the vehicle and an accelerometer in it feel
  Vector3d Acceleration() const {
    return now_.GetTotalAccels().linear.cast<double>();
  }
};

}  // namespace

TEST_F(MovingObstaclesTest, PushTheVehicleAlong) {
  const auto wall = BoxCorners({-1, -5, -5}, {0, 5, 5});
  const int number =
      AddMover(wall, [](double t) { return At(-1 + 1.5 * t, 0, 0); });
  for (float bounce : {0.0f, 0.5f}) {
    SCOPED_TRACE(bounce);
    body_.SetRestitution(bounce);
    stepper_.Forget();
    Start({0, 0, 0});
    double hit_at = 0.0;
    Vector3d push(0, 0, 0);
    for (int i = 0; i < 600; ++i) {
      Fly(step_sec_, kFloat);
      if (hit_at == 0.0 && is_hit_) {
        hit_at = time_;
        ASSERT_EQ(stepper_.GetTouches().size(), 1u);
        const auto& touch = stepper_.GetTouches()[0];
        EXPECT_EQ(touch.obstacle, number);
        EXPECT_NEAR(touch.place.x(), -1 + 1.5 * time_, 1e-6);
        EXPECT_LT((touch.normal - Vector3d::UnitX()).norm(), 1e-6);
      }
      for (const auto& touch : stepper_.GetTouches()) push += touch.push;
    }
    EXPECT_NEAR(hit_at, 0.75 / 1.5, 0.004);
    EXPECT_NEAR(Speed().x(), 1.5 * (1 + bounce), 1e-3);
    EXPECT_LT((push - body_.GetMass() * Speed()).norm(), 1e-3);
    ExpectNothingWasEntered();
  }
}

TEST_F(MovingObstaclesTest, CountWithTheirSpeedWhenAVehicleHitsThem) {
  body_.SetRestitution(0.1f);
  body_.SetFriction(0.0f);
  const auto wall = BoxCorners({0, -50, -50}, {1, 50, 50});
  double speed = 0.0;
  AddMover(wall, [&](double t) { return At(3 + speed * t, 0, 0); });
  for (double wall_speed : {-2.0, 0.0, 2.0}) {
    SCOPED_TRACE(wall_speed);
    speed = wall_speed;
    stepper_.Forget();
    Start({0, 0, 0}, {6, 1, 0});
    Fly(1.5, kFloat);
    EXPECT_NEAR(Speed().x(), wall_speed - 0.1 * (6 - wall_speed), 1e-3);
    EXPECT_NEAR(Speed().y(), 1.0, 1e-4);
    ExpectNothingWasEntered();
  }
}

TEST_F(MovingObstaclesTest, NeverJumpOverAVehicle) {
  body_.SetRestitution(0.0f);
  for (double speed : {3.0, 20.0, 100.0}) {
    for (double thick : {0.002, 0.2}) {
      SCOPED_TRACE(testing::Message() << speed << " m/s, " << thick << " m");
      movers_.clear();
      obstacles_.Clear();
      stepper_.Forget();
      AddMover(BoxCorners({-thick, -1, -1}, {0, 1, 1}),
               [&](double t) { return At(-1 + speed * t, 0, 0); });
      Start({0, 0, 0}, Vector3d::Zero(), 0.3, 0.2, 0.1);
      Fly(3 / speed, kFloat);
      EXPECT_NEAR(Speed().x(), speed, 0.35 * speed);
      EXPECT_GT(Place().x(), -1 + speed * time_);
      ExpectNothingWasEntered();
    }
  }
}

// A truck that starts, drives a curve and stops
TEST_F(MovingObstaclesTest, CarryWhoStandsOnThem) {
  const auto speed = [](double t) {
    return 2.0 * std::clamp(std::min(t - 1.0, 7.0 - t), 0.0, 1.0);
  };
  std::vector<Affine3d> places = {At(0, 0, 0)};
  double yaw = 0.0;
  for (double t = 0.0; t < 10.0; t += step_sec_) {
    yaw += 0.2 * speed(t) * step_sec_;
    const Vector3d way = speed(t) * step_sec_ * Vector3d(cos(yaw), sin(yaw), 0);
    places.push_back(Translation3d(places.back().translation() + way) *
                     AngleAxisd(yaw, Vector3d::UnitZ()));
  }
  const auto get_place = [&](double t) {
    return places.at(std::lround(t / step_sec_));
  };
  AddMover(BoxCorners({-3, -1, 0}, {3, 1, 1}), get_place);
  Start({0.5, 0.2, -0.102});
  Fly(0.9);
  const Vector3d before = Place();
  EXPECT_NEAR(before.z(), -0.101, 2e-3);

  Fly(4);
  const Vector3d here = get_place(time_).inverse() * Place();
  const Vector3d way =
      get_place(time_) * here - get_place(time_ - 0.003) * here;
  EXPECT_LT((Speed() - way / 0.003).norm(), 0.01);
  EXPECT_NEAR(now_.twist.angular.z(), 0.4, 0.02);
  Fly(4);
  EXPECT_LT(Speed().norm(), 1e-3);
  // It stands where it stood, seen from the truck
  EXPECT_LT((get_place(time_).inverse() * Place() - before).norm(), 0.01);
  ExpectNothingWasEntered();
}

TEST_F(MovingObstaclesTest, LiftWhoStandsOnThem) {
  // Up and down again within 4 s, with at most 2.5 m/s^2
  AddMover(BoxCorners({-1, -1, 0}, {1, 1, 1}),
           [](double t) { return At(0, 0, std::cos(M_PI / 2 * t) - 1); });
  Start({0, 0, -0.102});
  Fly(1);
  for (int i = 0; i < 2000; ++i) {
    Fly(step_sec_);
    const double up = std::cos(M_PI / 2 * time_) - 1 - Place().z();
    ASSERT_NEAR(up, 0.101, 3e-3) << time_;
  }
  ExpectNothingWasEntered();
}

TEST_F(MovingObstaclesTest, GiveNoAccelerationAtAConstantSpeed) {
  AddMover(BoxCorners({-9, -9, 0}, {9, 9, 1}),
           [](double t) { return At(t, 0, -0.5 * t); });
  Start({0, 0, -0.102});
  Fly(1);
  for (int i = 0; i < 100; ++i) {
    Fly(step_sec_);
    EXPECT_LT(Acceleration().norm(), 0.05);
    EXPECT_LT((Speed() - Vector3d(1, 0, -0.5)).norm(), 1e-3);
  }
}

TEST_F(MovingObstaclesTest, HitHarderAtTheEndOfABarThatTurns) {
  body_.SetRestitution(0.0f);
  body_.SetFriction(0.0f);
  std::vector<double> speeds;
  for (double away : {0.8, 1.8}) {
    movers_.clear();
    obstacles_.Clear();
    stepper_.Forget();
    AddMover(BoxCorners({0, -0.05, -0.05}, {2, 0.05, 0.05}),
             [](double t) { return At(0, 0, 0, 3 * t); });
    Start({0, away, 0});
    Fly(0.55, kFloat);
    ExpectNothingWasEntered();
    speeds.push_back(Speed().norm());
    EXPECT_LT(Speed().x(), -1.0) << "to the side to which the bar turns";
  }
  EXPECT_GT(speeds[1], 1.5 * speeds[0]);
}

// Nobody can get out of there. But it must not explode, and is free again when
// the obstacle has gone.
TEST_F(MovingObstaclesTest, LetNobodyExplodeWhomTheySqueeze) {
  AddGround();
  AddBox({1, -5, -5}, {2, 5, 0});
  AddMover(BoxCorners({-1, -1, -2}, {0, 1, 0}),
           [](double t) { return At(std::min(-1 + t, 3 - t), 0, 0); });
  Start({0.5, 0, -0.102}, Vector3d::Zero(), 0, 0, 0.3);
  Fly(6);
  EXPECT_LT(most_speed_, 3.0);
  EXPECT_LT(Speed().norm(), 1e-3);
  EXPECT_GT(Room(), 1e-6);
}

TEST_F(MovingObstaclesTest, ChangeNothingForThoseTheyDoNotReach) {
  AddGround();
  std::vector<Kinematics> ends;
  for (bool has_mover : {false, true}) {
    stepper_.Forget();
    if (has_mover) {
      AddMover(BoxCorners({-1, -1, -2}, {0, 1, 0}),
               [](double t) { return At(4, 5 * t - 5, 0, t); });
    }
    Start({0, 0, -1}, {1, 0, 0}, 0.2, 0.3, 0.1, {1, 2, 3});
    Fly(3);
    ends.push_back(now_);
  }
  EXPECT_EQ(ends[0].pose.position, ends[1].pose.position);
  EXPECT_EQ(ends[0].pose.orientation.coeffs(),
            ends[1].pose.orientation.coeffs());
  EXPECT_EQ(ends[0].twist.linear, ends[1].twist.linear);
}

TEST_F(MovingObstaclesTest, WakeUpAVehicleThatStands) {
  AddGround();
  AddMover(BoxCorners({-1, -1, -1}, {0, 1, 0}),
           [](double t) { return At(-3 + t, 0, -0.01); });
  Start({0, 0, -0.102});
  Fly(2);
  EXPECT_TRUE(StandsStill());
  Fly(2);
  EXPECT_NEAR(Place().x(), -3 + 4 + 0.25, 0.03);
  ExpectNothingWasEntered();
}

// Many at once, at any speed and with any turn, around a vehicle that always
// wants to be in the middle
TEST_F(MovingObstaclesTest, NeverGetIntoAVehicleThatCanGiveWay) {
  int hits = 0, squeezed = 0;
  for (int seed : Seeds(60)) {
    SCOPED_TRACE(seed);
    std::mt19937 random(seed);
    const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
    movers_.clear();
    obstacles_.Clear();
    stepper_.Forget();
    body_.SetRestitution(static_cast<float>(0.25 + 0.25 * any()));
    body_.SetFriction(static_cast<float>(0.5 + 0.5 * any()));
    double most_speed = 0.0;
    for (int i = 0; i < 5; ++i) {
      const Vector3d half(0.3 + 0.2 * any(), 0.3 + 0.2 * any(),
                          0.3 + 0.2 * any());
      const Vector3d middle(any(), any(), any()), way(any(), any(), any());
      const double often = 3 + 2 * any(), first = 3 * any(), turns = 2 * any();
      const Vector3d axis = Vector3d(any(), any(), any()).normalized();
      AddMover(BoxCorners(-half, half), [=](double t) -> Affine3d {
        const Vector3d place = Vector3d(3 * (i - 2), 0, 0) + 0.5 * middle +
                               2 * std::sin(often * t + first) * way;
        return Translation3d(place) * AngleAxisd(turns * t, axis);
      });
      most_speed =
          std::max(most_speed, 2 * often * way.norm() + 2.0 * half.norm());
    }
    Start({0, 0, 5});
    int inside = 0;
    bool is_squeezed = false;
    double most_missing = 0.0, most_missing_turn = 0.0;
    for (int i = 0; i < 3000; ++i) {
      Step(kFloat - 4 * Place() - 2 * Speed());
      ASSERT_LT(Speed().norm(), 2 * most_speed);
      // Whoever is between two of them can't, and comes out of them later
      const std::vector<double> rooms = Rooms();
      is_squeezed = rooms[1] < 0.01 || (is_squeezed && rooms[0] <= 0.0);
      squeezed += is_squeezed ? 1 : 0;
      if (is_squeezed) continue;
      inside += rooms[0] <= 0.0 ? 1 : 0;
      hits += is_hit_ ? 1 : 0;

      // It is told all that they did to it. Only what other forces do after a
      // hit may be missing.
      Vector3d push(0, 0, 0), turn(0, 0, 0);
      for (const auto& touch : stepper_.GetTouches()) {
        push += touch.push;
        turn += touch.turn;
      }
      const Vector3 change = now_.twist.linear - free_.twist.linear;
      const Vector3 change_of_spin = now_.twist.angular - free_.twist.angular;
      push -= (body_.GetMass() * change).cast<double>();
      turn -= (now_.pose.orientation * (body_.GetInertia() * change_of_spin))
                  .cast<double>();
      const double other_push = body_.GetMass() * free_.accels.linear.norm();
      most_missing =
          std::max(most_missing, push.norm() - other_push * step_sec_);
      most_missing_turn = std::max(
          most_missing_turn,
          turn.norm() / (0.005 + (body_.GetInertia() * change_of_spin).norm()));
    }
    EXPECT_EQ(inside, 0);
    EXPECT_LT(most_missing, 1e-3);
    EXPECT_LT(most_missing_turn, 0.2);
  }
  EXPECT_GT(hits, 1000);
  EXPECT_LT(squeezed, hits / 10);
}

TEST_F(MovingObstaclesTest, HaveNumbersAndNamesLikeTheOthers) {
  const int ground = AddGround();
  const auto shape = MakeConvexShape(BoxCorners({0, 0, 0}, {1, 1, 1}));
  const int car = obstacles_.AddMoving("Car", {shape});
  EXPECT_NE(car, ground);
  EXPECT_EQ(obstacles_.GetName(car), "Car");
  EXPECT_EQ(obstacles_.AddMoving("Nothing", {}), -1);

  const Eigen::AlignedBox3d around(Vector3d(-5, -5, -5), Vector3d(5, 5, 5));
  EXPECT_TRUE(obstacles_.FindMoving(around).empty()) << "It is nowhere yet";
  const int version = obstacles_.GetVersion();
  EXPECT_TRUE(obstacles_.SetMotion(car, At(50, 0, 0), At(3, 0, 0)));
  ASSERT_EQ(obstacles_.FindMoving(around).size(), 1u);
  EXPECT_EQ(obstacles_.FindMoving(around)[0].number, car);
  EXPECT_EQ(obstacles_.GetVersion(), version) << "The others have not changed";
  EXPECT_TRUE(obstacles_.SetMotion(car, At(50, 0, 0), At(49, 0, 0)));
  EXPECT_TRUE(obstacles_.FindMoving(around).empty());

  EXPECT_FALSE(obstacles_.SetMotion(ground, At(0, 0, 0), At(0, 0, 0)));
  EXPECT_FALSE(obstacles_.SetMotion(car, At(NAN, 0, 0), At(0, 0, 0)));
  obstacles_.Remove(car);
  EXPECT_FALSE(obstacles_.SetMotion(car, At(0, 0, 0), At(0, 0, 0)));
}

}  // namespace projectairsim
}  // namespace microsoft
