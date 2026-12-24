// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "collision_stepper.hpp"
#include "contact_finder.hpp"
#include "gtest/gtest.h"

namespace microsoft {
namespace projectairsim {
namespace {

using Eigen::Vector3d;

constexpr double kGravity = 9.81;

std::vector<Vector3d> BoxCorners(const Vector3d& low, const Vector3d& high) {
  std::vector<Vector3d> corners;
  for (double x : {low.x(), high.x()})
    for (double y : {low.y(), high.y()})
      for (double z : {low.z(), high.z()}) corners.emplace_back(x, y, z);
  return corners;
}

class FreeBody : public BasePhysicsBody {
 public:
  void CalculateExternalWrench() override {}
};

// A vehicle that flies among obstacles. Down is +z.
class CollisionStepperTest : public ::testing::Test {
 protected:
  void SetUp() override {
    body_.SetRestitution(0.1f);
    body_.SetFriction(0.5f);
    SetVehicle({0.25, 0.25, 0.1}, 1.5);
  }

  // Its inertia is the same about all axes, so a free spin is simple
  void SetVehicle(const Vector3d& half, double mass) {
    shape_ = MakeConvexShape(BoxCorners(-half, half));
    stepper_.SetShape(shape_);
    body_.SetMass(static_cast<float>(mass));
    body_.SetInertia(Matrix3x3::Identity() *
                     static_cast<float>(mass * half.squaredNorm() / 4.5));
  }

  int AddBox(const Vector3d& low, const Vector3d& high) {
    return Add(BoxCorners(low, high), 0.0);
  }

  int Add(const std::vector<Vector3d>& points, double radius) {
    AddSolid(MakeConvexShape(points, radius));
    return obstacles_.Add("Solid " + std::to_string(solids_.size()), points,
                          radius);
  }

  void AddSolid(const ConvexShape& shape) {
    Solid solid;
    solid.whole = solid.shape = shape;
    for (const auto& point : shape.points) solid.box.extend(point);
    solid.box.min().array() -= shape.radius;
    solid.box.max().array() += shape.radius;
    solids_.push_back(solid);
  }

  int AddGround() { return AddBox({-2e4, -2e4, 0}, {2e4, 2e4, 10}); }

  // Square cells around the origin, as heights or as a mesh of the same
  // triangles. `depth` gives how deep they are at a place.
  int AddHeights(int count, double step,
                 const std::function<double(double, double)>& depth,
                 bool is_mesh = false) {
    HeightField field;
    field.place = Eigen::Vector2d::Constant(-0.5 * step * (count - 1));
    field.step = Eigen::Vector2d::Constant(step);
    field.count_x = field.count_y = count;
    std::vector<Vector3d> points;
    for (int i = 0; i < count * count; ++i) {
      const double x = field.place.x() + step * (i / count);
      const double y = field.place.y() + step * (i % count);
      field.depths.push_back(static_cast<float>(depth(x, y)));
      points.emplace_back(x, y, field.depths.back());
    }
    std::vector<int> triangles;
    for (int i = 0; i < count * (count - 1); ++i) {
      if (i % count == count - 1) continue;
      for (int corner : {i, i + 1, i + count + 1, i, i + count + 1, i + count})
        triangles.push_back(corner);
    }
    for (size_t i = 0; i < triangles.size(); i += 3) {
      const Vector3d &a = points[triangles[i]], &b = points[triangles[i + 1]],
                     &c = points[triangles[i + 2]];
      if (!(a + b + c).allFinite()) continue;
      AddSolid(MakeTriangle(a, b, c));
    }
    if (!is_mesh) return obstacles_.AddHeightField("Heights", field);
    return obstacles_.Place("Mesh", obstacles_.AddMesh(points, triangles),
                            Eigen::Affine3d::Identity());
  }

  void Start(const Vector3d& position,
             const Vector3d& velocity = Vector3d::Zero(), double roll = 0.0,
             double pitch = 0.0, double yaw = 0.0,
             const Vector3d& spin = Vector3d::Zero()) {
    now_ = Kinematics();
    now_.pose.position = position.cast<float>();
    now_.pose.orientation = (Eigen::AngleAxisd(yaw, Vector3d::UnitZ()) *
                             Eigen::AngleAxisd(pitch, Vector3d::UnitY()) *
                             Eigen::AngleAxisd(roll, Vector3d::UnitX()))
                                .cast<float>();
    now_.twist.linear = velocity.cast<float>();
    now_.twist.angular = spin.cast<float>();
    now_.accels = Accelerations::Zero();
    now_.contact_accel = Vector3::Zero();
    start_energy_ = Energy();
    work_ = most_gain_ = most_speed_ = 0.0;
    least_room_ = 1e9;
  }

  // Flies with a push from the motors, given in accelerations
  void Fly(double seconds, const Vector3d& push = Vector3d::Zero()) {
    for (int i = 0; i < std::lround(seconds / step_sec_); ++i) {
      const Vector3d before = Place();
      const Vector3d force =
          body_.GetMass() * (push + Vector3d(0, 0, kGravity));
      const double energy_before = Energy(), speed_before = Speed().norm();
      Step(push);
      work_ += force.dot(Place() - before);
      least_room_ = std::min(least_room_, Room());
      // It is only known to a step when it hits something
      const double most_work =
          force.norm() * std::max(speed_before, Speed().norm()) * step_sec_;
      most_gain_ = std::max({most_gain_, Energy() - work_ - start_energy_,
                             Energy() - energy_before - most_work});
      most_speed_ = std::max(most_speed_, Speed().norm());
    }
  }

  // The free step is the same as in Fast Physics
  void Step(const Vector3d& push) {
    const float dt = static_cast<float>(step_sec_);
    Kinematics next = now_;
    next.accels.linear = (push + Vector3d(0, 0, kGravity)).cast<float>();
    // The mean of both spins keeps the energy
    const Vector3d spin = now_.twist.angular.cast<double>();
    Vector3d next_spin = spin;
    for (int i = 0; i < 40; ++i)
      next_spin = spin + step_sec_ * TurnsItself(0.5 * (spin + next_spin));
    next.twist.angular = next_spin.cast<float>();
    next.accels.angular = TurnsItself(next_spin).cast<float>();
    next.contact_accel = Vector3::Zero();
    next.pose.position +=
        (now_.twist.linear + 0.5f * now_.accels.linear * dt) * dt;
    const float angle = now_.twist.angular.norm() * dt;
    if (angle > 0.0f) {
      next.pose.orientation =
          (now_.pose.orientation *
           Quaternion(AngleAxis(angle, now_.twist.angular.normalized())))
              .normalized();
    }
    next.twist.linear += 0.5f * (now_.accels.linear + next.accels.linear) * dt;
    free_ = next;
    is_hit_ = stepper_.Step(obstacles_, body_, now_, step_sec_, &next);
    now_ = next;
  }

  // How a spin turns its own axis, as an acceleration
  Vector3d TurnsItself(const Vector3d& spin) const {
    const Eigen::Matrix3d inertia = body_.GetInertia().cast<double>();
    return -inertia.inverse() * spin.cross(inertia * spin);
  }
  // Between the vehicle and the nearest obstacle, 0 if it is in one. Very large
  // if nothing is near.
  double Room() {
    ConvexShape placed;
    MoveShape(
        shape_,
        now_.pose.orientation.cast<double>().normalized().toRotationMatrix(),
        Place(), &placed);
    double reach = 0.5;
    for (const auto& point : shape_.points)
      reach = std::max(reach, 0.5 + point.norm());
    const Eigen::AlignedBox3d around(Place() - Vector3d::Constant(reach),
                                     Place() + Vector3d::Constant(reach));
    double least = 1e9;
    for (auto& solid : solids_) {
      if (!solid.box.intersects(around)) continue;
      // A much larger one would cost digits, so only its near part counts
      if (solid.box.sizes().maxCoeff() > 1e3 && !solid.part.contains(around)) {
        solid.part = Eigen::AlignedBox3d(Place() - Vector3d::Constant(50),
                                         Place() + Vector3d::Constant(50));
        solid.shape = CutShape(solid.whole, solid.part);
      }
      Separation separation;
      const bool is_apart =
          FindSeparation(placed, solid.shape, Vector3d::UnitZ(), &separation);
      least = std::min(
          least,
          is_apart ? separation.gap - solid.shape.radius - shape_.radius : 0);
    }
    return least;
  }

  Vector3d Place() const { return now_.pose.position.cast<double>(); }
  Vector3d Speed() const { return now_.twist.linear.cast<double>(); }
  double Energy() const {
    return 0.5 * body_.GetMass() * Speed().squaredNorm() +
           0.5 *
               now_.twist.angular.dot(body_.GetInertia() * now_.twist.angular);
  }
  bool StandsStill() const {
    return now_.twist.linear.isZero(0.0f) && now_.twist.angular.isZero(0.0f) &&
           now_.accels.linear.isZero(0.0f) && now_.accels.angular.isZero(0.0f);
  }
  // How far its lowest direction is away from one of its own axes
  double Tilt() const {
    const Vector3 down = now_.pose.orientation.conjugate() * Vector3(0, 0, 1);
    return 1.0 - down.cwiseAbs().maxCoeff();
  }

  void ExpectNothingWasEntered() const {
    EXPECT_GT(least_room_, 1e-5) << "Should stay outside of all obstacles";
  }
  void ExpectNoEnergyWasAdded() const {
    EXPECT_LE(most_gain_, 1e-3 * (start_energy_ + std::abs(work_) + 1.0))
        << "Obstacles should not add energy";
  }

  double step_sec_ = 0.003;
  FreeBody body_;
  ConvexShape shape_;
  CollisionStepper stepper_;
  Obstacles obstacles_;
  struct Solid {
    ConvexShape whole;
    Eigen::AlignedBox3d box;
    ConvexShape shape;
    Eigen::AlignedBox3d part;
  };
  std::vector<Solid> solids_;  // the same obstacles again, for Room
  Kinematics now_;
  Kinematics free_;  // the last step without obstacles
  bool is_hit_ = false;
  double start_energy_ = 0.0;
  double work_ = 0.0;       // of the motors and gravity
  double most_gain_ = 0.0;  // of other energy, in a step or since the start
  double most_speed_ = 0.0;
  double least_room_ = 0.0;
};

}  // namespace

TEST_F(CollisionStepperTest, LeavesAFreeFlightAsItIs) {
  AddGround();
  AddBox({1, -5, -9}, {2, 5, 0});
  // Close to the ground and to a wall, but it does not touch them
  Start({0.745, 0, -0.103}, {0, 1, 0});
  for (int i = 0; i < 500; ++i) {
    Step({0, 0, -kGravity});
    EXPECT_FALSE(is_hit_);
    EXPECT_EQ(now_.pose.position, free_.pose.position);
    EXPECT_EQ(now_.twist.linear, free_.twist.linear);
    EXPECT_EQ(now_.contact_accel, Vector3::Zero());
    EXPECT_TRUE(stepper_.GetTouches().empty());
  }
}

// A body that spins turns its own axis, even without a torque
TEST_F(CollisionStepperTest, TellsHowTheNewSpinTurns) {
  AddGround();
  const Vector3 inertia(0.012f, 0.021f, 0.034f);
  body_.SetInertia(inertia.asDiagonal());
  const auto accel = [&](const Vector3& spin) -> Vector3 {
    return -spin.cross(inertia.cwiseProduct(spin)).cwiseQuotient(inertia);
  };
  Start({0, 0, -0.25}, {0, 0, 5}, 0.4, 0.3, 0.2, {2, -1, 4});
  Kinematics next = now_;
  next.pose.position += now_.twist.linear * 0.003f;
  next.accels.angular = accel(now_.twist.angular);
  ASSERT_TRUE(stepper_.Step(obstacles_, body_, now_, 0.003, &next));
  ASSERT_GT((next.twist.angular - now_.twist.angular).norm(), 5.0f);
  EXPECT_LT((next.accels.angular - accel(next.twist.angular)).norm(), 0.01f);
}

TEST_F(CollisionStepperTest, StopsAtAWallAndFliesAway) {
  AddBox({2, -50, -50}, {3, 50, 50});
  for (double speed : {0.5, 1.0, 3.0, 10.0, 30.0}) {
    for (double yaw : {0.0, 0.4, 0.785}) {
      SCOPED_TRACE(testing::Message() << speed << " m/s, yaw " << yaw);
      Start({0, 0, 0}, {speed, 0.2 * speed, 0}, 0.0, -0.1, yaw);
      Fly(5.0, {0.5, 0, -kGravity});
      ExpectNothingWasEntered();
      EXPECT_LT(Place().x(), 2.0);
      const Vector3d before = Place();
      Fly(1.0, {-5, 0, -kGravity});
      EXPECT_LT(Place().x(), before.x() - 1.0) << "Should fly away";
    }
  }
}

TEST_F(CollisionStepperTest, ComesToRestOnTheGround) {
  const int ground = AddGround();
  for (double roll : {0.0, 0.1, 0.5, 1.2, 1.57, 3.1}) {
    SCOPED_TRACE(roll);
    Start({0, 0, -1}, {0.3, 0, 1}, roll, 0.05, 0.4);
    Fly(5.0);
    ExpectNothingWasEntered();
    ExpectNoEnergyWasAdded();
    EXPECT_TRUE(StandsStill());
    EXPECT_LT(Tilt(), 1e-5) << "Should lie on a side";
    EXPECT_NEAR(Room(), kSkin, 4e-4);
    ASSERT_EQ(stepper_.GetTouches().size(), 1u);
    EXPECT_EQ(stepper_.GetTouches()[0].obstacle, ground);
    EXPECT_NEAR(stepper_.GetTouches()[0].normal.z(), -1.0, 1e-9);

    const Pose pose = now_.pose;
    Fly(3.0);
    EXPECT_EQ(pose.position, now_.pose.position) << "Should stay there";
    EXPECT_EQ(pose.orientation.coeffs(), now_.pose.orientation.coeffs());
  }
}

TEST_F(CollisionStepperTest, BouncesAsHighAsItShould) {
  AddGround();
  for (double step_sec : {0.001, 0.003, 0.01, 0.02}) {
    for (double restitution : {0.1, 0.5, 0.8}) {
      SCOPED_TRACE(testing::Message() << step_sec << " s, " << restitution);
      step_sec_ = step_sec;
      body_.SetRestitution(static_cast<float>(restitution));
      Start({0, 0, -1.1});
      while (Speed().z() >= 0.0) Fly(step_sec);
      EXPECT_NEAR(Room(), kSkin, 1e-4) << "Should turn round at the ground";
      const double fast = std::sqrt(2.0 * kGravity);  // after a fall of 1 m
      EXPECT_NEAR(-Speed().z(), restitution * fast, 0.01 * fast);
      ExpectNoEnergyWasAdded();
    }
  }
}

TEST_F(CollisionStepperTest, StopsToHopAtAnyStep) {
  AddGround();
  for (double step_sec : {0.001, 0.003, 0.01, 0.02}) {
    SCOPED_TRACE(step_sec);
    step_sec_ = step_sec;
    body_.SetRestitution(0.9f);
    Start({0, 0, -0.6}, Vector3d::Zero(), 0.02, 0.01);
    Fly(8.0);
    EXPECT_TRUE(StandsStill());
    ExpectNoEnergyWasAdded();

    body_.SetRestitution(1.0f);
    Start({0, 0, -0.6}, Vector3d::Zero(), 0.02, 0.01);
    Fly(8.0);
    ExpectNoEnergyWasAdded();
  }
}

TEST_F(CollisionStepperTest, SlidesAndTakesOffLikeInTheBook) {
  AddGround();
  Start({0, 0, -0.101});
  Fly(1.0);
  ASSERT_TRUE(StandsStill());
  const Vector3d start = Place();
  Fly(1.0, {0.4 * kGravity, 0, 0});
  EXPECT_EQ(Place(), start) << "Friction should hold it";
  Fly(1.0, {0.6 * kGravity, 0, 0});
  EXPECT_NEAR(Place().x() - start.x(), 0.5 * 0.1 * kGravity, 0.003);
  Fly(1.0);
  ASSERT_TRUE(StandsStill());
  const double height = Place().z();
  Fly(1.0, {0, 0, -0.999 * kGravity});
  EXPECT_NEAR(Place().z(), height, 1e-6) << "Too little to take off";
  Fly(1.0, {0, 0, -1.2 * kGravity});
  EXPECT_NEAR(height - Place().z(), 0.5 * 0.2 * kGravity, 0.005);
  ExpectNothingWasEntered();
}

TEST_F(CollisionStepperTest, RestsOnASlopeUntilItIsTooSteep) {
  for (double slope : {0.0, 0.3, 0.495, 0.505}) {
    SCOPED_TRACE(slope);
    obstacles_.Clear();
    solids_.clear();
    const double down = 30 * slope;
    Add({{-30, -9, -down},
         {-30, 9, -down},
         {30, -9, down},
         {30, 9, down},
         {-30, -9, down + 1},
         {-30, 9, down + 1},
         {30, -9, down + 1},
         {30, 9, down + 1}},
        0.0);
    Start({0, 0, -0.115}, Vector3d::Zero(), 0.0, -std::atan(slope));
    Fly(3.0);
    ExpectNothingWasEntered();
    if (slope < 0.5) {
      EXPECT_TRUE(StandsStill());
    } else {
      const double steepness = std::atan(slope);
      EXPECT_NEAR(
          Speed().norm(),
          3 * kGravity * (std::sin(steepness) - 0.5 * std::cos(steepness)),
          0.01);
    }
  }
}

TEST_F(CollisionStepperTest, StandsOnASlopeOfHeights) {
  for (double step : {0.25, 1.0}) {
    for (double heading : {0.0, 0.6, 2.4}) {
      for (double slope : {0.0, 0.3, 0.49, 0.51}) {
        SCOPED_TRACE(testing::Message() << "cells of " << step << " m, "
                                        << slope << " down to " << heading);
        obstacles_.Clear();
        solids_.clear();
        const Vector3d down(std::cos(heading), std::sin(heading), 0);
        const int ground = AddHeights(41, step, [&](double x, double y) {
          return slope * down.dot(Vector3d(x, y, 0));
        });
        const double steepness = std::atan(slope);
        Start({0.0, 0.0, -0.101 / std::cos(steepness)}, Vector3d::Zero(), 0.0,
              -steepness, heading);
        Fly(2.0);
        ExpectNothingWasEntered();
        if (slope < 0.5) {
          EXPECT_TRUE(StandsStill());
          EXPECT_LT(Place().norm(), 0.2);
          ASSERT_EQ(stepper_.GetTouches().size(), 1u);
          EXPECT_EQ(stepper_.GetTouches()[0].obstacle, ground);
        } else {
          EXPECT_NEAR(
              Speed().norm(),
              2 * kGravity * (std::sin(steepness) - 0.5 * std::cos(steepness)),
              0.01);
        }
      }
    }
  }
}

// It may stand slightly higher than usual, for example because it leans on
// something. That must not make it fall and stop all the time.
TEST_F(CollisionStepperTest, StandsStillAtAnyHeightOfTheSkin) {
  AddGround();
  for (double height = -2e-4; height < 1.2e-4; height += 1e-5) {
    SCOPED_TRACE(height);
    Start({0, 0, -0.1 - kSkin - height});
    for (int i = 0; i < 20; ++i) Step(Vector3d::Zero());
    const Vector3d place = Place();
    for (int i = 0; i < 5; ++i) {
      Step(Vector3d::Zero());
      EXPECT_TRUE(is_hit_);
      EXPECT_TRUE(StandsStill());
      EXPECT_EQ(Place(), place);
    }
  }
}

// Many obstacles that form one flat floor have to feel like a single one
TEST_F(CollisionStepperTest, SlidesOverTilesWithoutAStumble) {
  body_.SetFriction(0.0f);
  std::mt19937 random{1};
  std::uniform_real_distribution<double> number(0.0, 1.0);
  for (int kind = 0; kind < 6; ++kind) {
    obstacles_.Clear();
    solids_.clear();
    if (kind == 4) AddHeights(21, 1.0, [](double, double) { return 0.0; });
    if (kind == 5) AddHeights(81, 0.25, [](double, double) { return 0.0; });
    for (int x = -3; x < 9 && kind < 4; ++x)
      for (int y = -3; y < 9; ++y) {
        // equal ones, ones of different thickness, overlapping ones, triangles
        const double more = kind == 2 ? 0.1 * number(random) : 0.0;
        const Vector3d low(x - more, y - more, 0);
        const Vector3d high(x + 1 + more, y + 1 + more,
                            kind == 1 ? 0.1 + number(random) : 1.0);
        if (kind < 3) {
          AddBox(low, high);
          continue;
        }
        const Vector3d a = low, b(high.x(), low.y(), 0),
                       c(high.x(), high.y(), 0), d(low.x(), high.y(), 0);
        AddSolid(MakeTriangle(a, b, c));
        AddSolid(MakeTriangle(a, c, d));
        obstacles_.Place("Tile",
                         obstacles_.AddMesh({a, b, c, d}, {0, 1, 2, 0, 2, 3}),
                         Eigen::Affine3d::Identity());
      }
    for (double speed : {0.1, 1.0, 5.0, 20.0}) {
      for (double heading : {0.0, 0.3, 0.785, 1.2}) {
        SCOPED_TRACE(testing::Message() << "kind " << kind << ", " << speed
                                        << " m/s to " << heading);
        const Vector3d velocity =
            speed * Vector3d(std::cos(heading), std::sin(heading), 0);
        Start({0.05, 0.03, -0.101}, velocity, 0, 0, 0.2);
        Fly(std::min(2.0, 5.0 / speed), {0, 0, 2.0 * kGravity});
        EXPECT_LT((Speed() - velocity).norm(), 1e-4 * speed)
            << "Should not lose any speed";
        EXPECT_LT(now_.twist.angular.norm(), 1e-3);
        ExpectNothingWasEntered();
      }
    }
  }
}

TEST_F(CollisionStepperTest, NeverGetsThroughThinThings) {
  std::mt19937 random{1};
  std::uniform_real_distribution<double> number(-1.0, 1.0);
  const auto add_kind = [&](int kind) {
    if (kind == 0) AddBox({0, -3, -3}, {0.002, 3, 3});    // sheet
    if (kind == 1) Add({{0, 0, -3}, {0, 0, 3}}, 0.0025);  // wire
    if (kind == 2) Add({{0, 0, -3}, {0, 0, 3}}, 0.05);    // pole
    if (kind == 3) Add({{0, 0, 0}}, 0.1);                 // ball
    if (kind == 4) AddBox({0, 0, -3}, {3, 3, 3});         // corner
    if (kind == 5) {                                      // sheet
      const Vector3d a(0, -5, -5), b(0, 5, -5), c(0, 0, 5);
      AddSolid(MakeTriangle(a, b, c));
      obstacles_.Place("Triangle", obstacles_.AddMesh({a, b, c}, {0, 1, 2}),
                       Eigen::Affine3d::Identity());
    }
  };
  int hits = 0;
  for (int kind = 0; kind < 6; ++kind) {
    obstacles_.Clear();
    solids_.clear();
    add_kind(kind);
    for (int i = 0; i < 60; ++i) {
      SCOPED_TRACE(testing::Message() << "kind " << kind << ", run " << i);
      const double speed = i % 3 == 0 ? 2.0 : i % 3 == 1 ? 10.0 : 30.0;
      const double spin = i % 2 == 0 ? 0.0 : 30.0;
      Start({-1, 0.2 * number(random), 0.2 * number(random)},
            {speed, 0.1 * speed * number(random), 0.1 * speed * number(random)},
            3 * number(random), 1.5 * number(random), 3 * number(random),
            spin * Vector3d(number(random), number(random), number(random)));
      const Vector3d velocity = Speed();
      Fly(std::min(1.0, 4.0 / speed), {0, 0, -kGravity});
      ExpectNothingWasEntered();
      ExpectNoEnergyWasAdded();
      hits += (Speed() - velocity).norm() > 0.05 * speed;
      if (kind == 0 || kind == 5) EXPECT_LT(Place().x(), 0.0);
    }
  }
  EXPECT_GT(hits, 250);
}

// Into a corner of a room, and into a groove that is too narrow
TEST_F(CollisionStepperTest, CanBePushedIntoACorner) {
  AddGround();
  AddBox({1, -9, -9}, {2, 9, 0});
  AddBox({-9, 1, -9}, {9, 2, 0});
  for (double yaw : {0.0, 0.3, 0.785}) {
    SCOPED_TRACE(yaw);
    Start({0, 0, -0.5}, {3, 3, 0}, 0.2, 0.1, yaw);
    Fly(5.0, {15, 15, 0});
    ExpectNothingWasEntered();
    EXPECT_LT(Speed().norm(), 1e-3);
    const Vector3d before = Place();
    Fly(1.0, {-5, -5, -1.1 * kGravity});
    EXPECT_LT(Place().x(), before.x() - 1.0);
    EXPECT_LT(Place().y(), before.y() - 1.0);
  }

  obstacles_.Clear();
  solids_.clear();
  AddBox({0.24, -9, -9}, {2, 9, 9});
  AddBox({-2, -9, -9}, {-0.24, 9, 9});
  Start({0, 0, -9.2}, {0, 0, 5});
  Fly(3.0);
  ExpectNothingWasEntered();
  EXPECT_LT(Place().z(), -9.0);
}

// Friction can hold it at any height there
TEST_F(CollisionStepperTest, ComesToRestInANarrowGroove) {
  for (double side : {-1.0, 1.0}) {
    const Vector3d up(0, 0.13 * side, -1), out(0, side, 0.13);
    std::vector<Vector3d> wall;
    for (double x : {-9.0, 9.0})
      for (double u : {-1.0, 9.0})
        for (double o : {0.0, 1.0})
          wall.push_back(x * Vector3d::UnitX() + u * up + o * out);
    Add(wall, 0.0);
  }
  std::mt19937 random(2);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  for (int i = 0; i < 40; ++i) {
    SCOPED_TRACE(i);
    const double roll = 3 * any(), pitch = any(), yaw = 3 * any();
    const Vector3d spin(5 * any(), 0, 5 * any());
    Start({0, 0, -5}, {any(), 0, 3}, roll, pitch, yaw, spin);
    Fly(5.0);
    ExpectNothingWasEntered();
    ExpectNoEnergyWasAdded();
    if (StandsStill()) continue;
    // Held at two corners it can turn on, like a wheel on its axle
    ASSERT_EQ(stepper_.GetTouches().size(), 2u);
    const Vector3d axle =
        (stepper_.GetTouches()[1].place - stepper_.GetTouches()[0].place)
            .normalized();
    const Vector3d turning =
        (now_.pose.orientation * now_.twist.angular).cast<double>();
    EXPECT_LT(turning.cross(axle).norm(), 0.02 * turning.norm());
  }
}

// It turns so fast that some steps are taken in several parts
TEST_F(CollisionStepperTest, DoesNotSpeedUpAPoleThatSpins) {
  AddGround();
  SetVehicle({1.5, 0.025, 0.025}, 2.0);
  body_.SetInertia(Vector3(0.00083f, 1.5f, 1.5f).asDiagonal());
  std::mt19937 random(4);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  for (int i = 0; i < 100; ++i) {
    SCOPED_TRACE(i);
    const double roll = 3 * any(), pitch = any();
    const Vector3d spin(200 * any(), 8 * any(), 8 * any());
    Start({0, 0, -1.6}, {0, 0, 4}, roll, pitch, 0.0, spin);
    Fly(1.5);
    ExpectNothingWasEntered();
    ExpectNoEnergyWasAdded();
  }
}

TEST_F(CollisionStepperTest, CanStartInsideSomething) {
  // Deep in a house: it flies out as if nothing was there, but not in again
  AddBox({-5, -5, -10}, {5, 5, 0});
  Start({4, 0, -5}, {2, 0, 0});
  Fly(2.0, {0, 0, -kGravity});
  EXPECT_NEAR(Place().x(), 8.0, 0.1);
  Fly(2.0, {-4, 0, -kGravity});
  Fly(4.0, {-4, 0, -kGravity});
  EXPECT_GT(Place().x(), 5.25);

  // A little in the roof: it is lifted and stands there
  Start({0, 0, -9.95});
  Fly(3.0);
  EXPECT_TRUE(StandsStill());
  EXPECT_NEAR(Place().z(), -10.101, 1e-3);

  // Under the ground: it is lifted, slowly
  obstacles_.Clear();
  solids_.clear();
  AddGround();
  for (double depth : {0.0, 0.19, 1.0, 4.0}) {
    SCOPED_TRACE(depth);
    Start({0, 0, depth}, Vector3d::Zero(), 0.3, 0.2);
    Fly(8.0);
    EXPECT_TRUE(StandsStill());
    EXPECT_NEAR(Place().z(), -0.101, 1e-3);
    EXPECT_LT(most_speed_, 1.0) << "Should not be shot out";
  }
}

// In a field of random blocks, balls and poles with random pushes. This is
// where simpler rules failed.
TEST_F(CollisionStepperTest, NeverEntersAnythingInACrowd) {
  std::mt19937 random{1};
  std::uniform_real_distribution<double> number(-1.0, 1.0);
  const auto vector = [&]() -> Vector3d {
    const double x = number(random), y = number(random);
    return Vector3d(x, y, number(random));
  };
  AddGround();
  for (int i = 0; i < 150; ++i) {
    const Vector3d center =
        Vector3d(6, 6, 3).cwiseProduct(vector()) - Vector3d(0, 0, 3);
    if (i % 5 == 0) {
      Add({center}, 0.1 + 0.3 * std::abs(number(random)));
    } else if (i % 5 == 1) {
      Add({center, center + 2 * vector()}, 0.05);
    } else {
      std::vector<Vector3d> corners;
      for (int k = 0; k < 8; ++k) corners.push_back(center + 0.5 * vector());
      Add(corners, 0.0);
    }
  }
  int flights = 0;
  std::vector<Vector3> ends[2];
  for (int again = 0; again < 2; ++again) {
    random.seed(5);
    for (int i = 0; i < 60; ++i) {
      SCOPED_TRACE(i);
      Start(Vector3d(6, 6, 3).cwiseProduct(vector()) - Vector3d(0, 0, 3.2),
            10 * vector(), 3 * number(random), number(random),
            3 * number(random), 10 * vector());
      if (Room() < 0.01) continue;
      flights += 1;
      for (int part = 0; part < 6; ++part)
        Fly(0.25, 15 * vector() - Vector3d(0, 0, kGravity));
      ExpectNothingWasEntered();
      ends[again].push_back(now_.pose.position);
    }
  }
  EXPECT_GT(flights, 40);
  EXPECT_EQ(ends[0], ends[1]) << "Should be the same every time";
}

// The vehicle gets thrown at steep hills and pushed around on them
TEST_F(CollisionStepperTest, StaysOnTheHillsOfHeights) {
  const auto hills = [](double x, double y) {
    return 0.8 * std::sin(1.3 * x) * std::cos(1.7 * y) + 0.3 * std::sin(5 * y);
  };
  std::vector<Vector3> ends[2];
  for (int is_mesh : {0, 1}) {
    obstacles_.Clear();
    solids_.clear();
    AddHeights(81, 0.25, hills, is_mesh);
    std::mt19937 random{1};
    std::uniform_real_distribution<double> number(-1.0, 1.0);
    const auto vector = [&]() -> Vector3d {
      const double x = number(random), y = number(random);
      return Vector3d(x, y, number(random));
    };
    for (int i = 0; i < 20; ++i) {
      SCOPED_TRACE(testing::Message() << is_mesh << ", run " << i);
      Start(3 * vector() - Vector3d(0, 0, 4.5), 5 * vector(),
            3 * number(random), number(random), 3 * number(random),
            10 * vector());
      Fly(0.5, {0, 0, -kGravity});
      ExpectNoEnergyWasAdded();
      Fly(1.0, 10 * vector());
      ExpectNothingWasEntered();
      EXPECT_LT(Place().z(), hills(Place().x(), Place().y()));
      ends[is_mesh].push_back(now_.pose.position);
    }
  }
  EXPECT_EQ(ends[0], ends[1]) << "Should be the same as with a mesh";
}

TEST_F(CollisionStepperTest, FallsOnlyThroughAHoleOfHeights) {
  // The four cells around the height that is missing
  AddHeights(21, 0.5, [](double x, double y) {
    return x == 1.0 && y == 1.0 ? NAN : 0.0;
  });
  Start({1, 1, -1});
  Fly(2.0);
  EXPECT_GT(Place().z(), 5.0);
  for (double x : {0.2, 0.4, 1.6, 1.8}) {
    Start({x, 1, -1});
    Fly(2.0);
    EXPECT_TRUE(StandsStill());
    EXPECT_NEAR(Place().z(), -0.1 - kSkin, 1e-3);
  }
  ExpectNothingWasEntered();
}

// For example because a scene says that it starts at a height of 0
TEST_F(CollisionStepperTest, IsLiftedOutOfHeights) {
  for (double slope : {0.0, 0.3, 1.0}) {
    obstacles_.Clear();
    solids_.clear();
    body_.SetFriction(1.5f);
    AddHeights(11, 1.0, [&](double x, double) { return slope * x; });
    for (double depth : {-0.05, 0.0, 0.05, 0.09}) {
      for (double x : {0.1, 0.5, 3.1}) {
        SCOPED_TRACE(testing::Message()
                     << slope << " steep, " << depth << " m deep at " << x);
        Start({x, 0.2, slope * x + depth});
        Fly(3.0);
        EXPECT_TRUE(StandsStill());
        EXPECT_GT(Room(), 1e-5);
        EXPECT_LT(Place().z(), slope * Place().x()) << "Should be on top";
        EXPECT_LT(std::abs(Place().x() - x), 0.5);
      }
    }
  }
}

TEST_F(CollisionStepperTest, WorksForAllSizesAndSteps) {
  AddGround();
  AddBox({40, -90, -90}, {41, 90, 0});
  struct Vehicle {
    Vector3d half;
    double mass;
  };
  for (const Vehicle& vehicle :
       {Vehicle{{0.04, 0.04, 0.01}, 0.03}, Vehicle{{0.25, 0.25, 0.1}, 1.5},
        Vehicle{{4, 6, 1}, 1200.0}, Vehicle{{6, 8, 1.5}, 8000.0}}) {
    SetVehicle(vehicle.half, vehicle.mass);
    for (double step : {0.001, 0.003, 0.01, 0.02}) {
      SCOPED_TRACE(testing::Message()
                   << vehicle.mass << " kg, " << step << " s");
      step_sec_ = step;
      Start({30, 0, -20}, {10, 0, 0}, 0.3, 0.2, 0.1);
      Fly(5.0, {2, 0, -kGravity});
      Fly(12.0);
      ExpectNothingWasEntered();
      EXPECT_TRUE(StandsStill());
      EXPECT_LT(Tilt(), 1e-4);
    }
  }
}

// Far from the origin a position is only known to a millimetre
TEST_F(CollisionStepperTest, WorksFarFromTheOrigin) {
  AddGround();
  for (double distance : {100.0, 1000.0, 10000.0}) {
    SCOPED_TRACE(distance);
    const double x = distance;
    AddBox({x + 2, -9, -9}, {x + 3, 9, 0});
    Start({x, 0, -1}, {5, 0, 0}, 0.1, 0.1, 0.3);
    Fly(3.0, {2, 0, -kGravity});
    EXPECT_LT(Place().x(), x + 2);
    Fly(5.0);
    EXPECT_GT(least_room_, -1e-9);
    EXPECT_LT(Speed().norm(), 1e-3);
    EXPECT_NEAR(Place().z(), -0.101, 0.002);
    const Vector3d before = Place();
    Fly(1.0, {-5, 0, -1.1 * kGravity});
    EXPECT_LT(Place().x(), before.x() - 1.0);
  }
}

}  // namespace projectairsim
}  // namespace microsoft
