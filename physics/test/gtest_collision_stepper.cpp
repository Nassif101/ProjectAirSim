// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <ctime>
#include <functional>
#include <limits>
#include <numeric>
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

// The first ones, and those for which simpler rules have failed
std::vector<int> Seeds(int count, const std::vector<int>& difficult = {}) {
  std::vector<int> seeds(count);
  std::iota(seeds.begin(), seeds.end(), 0);
  seeds.insert(seeds.end(), difficult.begin(), difficult.end());
  return seeds;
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

  // Solid cubes side by side, each of them an obstacle of its own
  void AddCubes(double size, const Eigen::Vector3i& low,
                const Eigen::Vector3i& high) {
    for (int x = low.x(); x < high.x(); ++x) {
      for (int y = low.y(); y < high.y(); ++y) {
        for (int z = low.z(); z < high.z(); ++z)
          AddBox(size * Vector3d(x, y, z),
                 size * Vector3d(x + 1, y + 1, z + 1));
      }
    }
  }

  // Two walls that meet at a height of 0 and lean to the outside
  void AddGroove(double lean) {
    obstacles_.Clear();
    solids_.clear();
    for (double side : {-1.0, 1.0}) {
      const Vector3d up(side * std::sin(lean), 0, -std::cos(lean));
      const Vector3d out(side * std::cos(lean), 0, std::sin(lean));
      std::vector<Vector3d> points;
      for (double height : {-1.0, 4.0}) {
        for (double depth : {0.0, 1.0}) {
          for (double along : {-4.0, 4.0})
            points.push_back(height * up + depth * out + Vector3d(0, along, 0));
        }
      }
      Add(points, 0.0);
    }
  }

  // A field of triangles, as wide as it is long
  template <typename GetPlace>
  int AddField(int cells, const GetPlace& get_place) {
    std::vector<Vector3d> points;
    std::vector<int> corners;
    for (int i = 0; i <= cells; ++i)
      for (int k = 0; k <= cells; ++k) points.push_back(get_place(i, k));
    for (int i = 0; i < cells; ++i) {
      for (int k = 0; k < cells; ++k) {
        const int a = i * (cells + 1) + k, b = a + cells + 1;
        for (int corner : {a, b, b + 1, a, b + 1, a + 1})
          corners.push_back(corner);
      }
    }
    return obstacles_.Place("Field", obstacles_.AddMesh(points, corners),
                            Eigen::Affine3d::Identity());
  }

  // Square cells around the origin. `depth` tells how deep they are at a place.
  int AddHeights(int count, double step,
                 const std::function<double(double, double)>& depth) {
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
    for (int i = 0; i < count * (count - 1) - 1; ++i) {
      if (i % count == count - 1) continue;
      const Vector3d &first = points[i], &last = points[i + count + 1];
      for (const Vector3d& other : {points[i + 1], points[i + count]}) {
        if ((first + last + other).allFinite())
          AddSolid(MakeTriangle(first, last, other));
      }
    }
    return obstacles_.AddHeightField("Heights", field);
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
    now_.contact_accels = Accelerations::Zero();
    now_.contact_spin = Vector3::Zero();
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

  // The same without a look at how close everything is, so it is fast. Returns
  // how long the computer has worked for it, in seconds.
  double Hurry(double seconds, const Vector3d& push = Vector3d::Zero()) {
    const std::clock_t start = std::clock();
    for (int i = 0; i < std::lround(seconds / step_sec_); ++i) Step(push);
    return static_cast<double>(std::clock() - start) / CLOCKS_PER_SEC;
  }

  // The free step is the same as in Fast Physics
  void Step(const Vector3d& push) {
    const float dt = static_cast<float>(step_sec_);
    Kinematics next = now_;
    next.accels.linear = (push + Vector3d(0, 0, kGravity)).cast<float>();
    // The mean of both spins keeps the energy, in parts that turn only a little
    Vector3d next_spin = now_.twist.angular.cast<double>();
    const int parts = 1 + static_cast<int>(4.0 * next_spin.norm() * step_sec_);
    for (int part = 0; part < parts; ++part) {
      const Vector3d spin = next_spin;
      for (int i = 0; i < 40; ++i) {
        next_spin =
            spin + step_sec_ / parts * TurnsItself(0.5 * (spin + next_spin));
      }
    }
    // Whoever stood still had no acceleration, so there the mean is a half
    const bool stood = now_.accels.linear.isZero(0.0f);
    next_spin += (stood ? 0.5 : 1.0) * step_sec_ * turn_;
    next.twist.angular = next_spin.cast<float>();
    next.accels.angular = (TurnsItself(next_spin) + turn_).cast<float>();
    next.contact_accels = Accelerations::Zero();
    next.contact_spin = Vector3::Zero();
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
    return -body_.GetInertiaInv().cast<double>() * spin.cross(inertia * spin);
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

  Eigen::AlignedBox3d BoxAroundIt() const {
    Eigen::AlignedBox3d box;
    for (const auto& point : shape_.points)
      box.extend(now_.pose.orientation.cast<double>() * point + Place());
    return box;
  }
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
    EXPECT_GT(least_room_, 9e-7) << "Should stay outside of all obstacles";
  }
  void ExpectNoEnergyWasAdded(double share = 1e-3) const {
    EXPECT_LE(most_gain_, share * (start_energy_ + std::abs(work_) + 1.0))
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
  Vector3d turn_ = Vector3d::Zero();  // by the motors, as an acceleration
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
    EXPECT_EQ(now_.contact_accels.linear, Vector3::Zero());
    EXPECT_TRUE(stepper_.GetTouches().empty());
  }
}

TEST_F(CollisionStepperTest, LetsAVehicleThroughThatHasNoShape) {
  AddGround();
  stepper_.SetShape(ConvexShape());
  Start({0, 0, -0.001}, {0, 0, 1});
  Step(Vector3d::Zero());
  EXPECT_FALSE(is_hit_);
  EXPECT_EQ(now_.pose.position, free_.pose.position);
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

// The push of the ground goes through the middle of a ball. So it turns as it
// does in the air, even if its steps are taken in several parts.
TEST_F(CollisionStepperTest, SpinsOnSmoothGroundAsInTheAir) {
  AddGround();
  body_.SetFriction(0.0f);
  stepper_.SetShape(MakeConvexShape({{0, 0, 0}}, 0.2));
  body_.SetInertia(Vector3(0.012f, 0.021f, 0.034f).asDiagonal());
  const Vector3d spin(200, 100, 300);
  for (double motors : {0.0, 900.0}) {
    SCOPED_TRACE(motors);
    turn_ = {0, 0, motors};
    std::vector<Vector3> spins;
    for (double height : {0.201, 50.0}) {
      Start({0, 0, -height}, Vector3d::Zero(), 0, 0, 0, spin);
      now_.accels.linear.z() = kGravity;
      now_.accels.angular = (TurnsItself(spin) + turn_).cast<float>();
      Hurry(0.03);
      EXPECT_EQ(is_hit_, height < 1.0);
      spins.push_back(now_.twist.angular);
    }
    EXPECT_LT((spins[0] - spins[1]).norm(), 20.0f);
  }
}

// The place is on the obstacle, and the vehicle is there after the step and not
// before it. At this speed that makes a large difference.
TEST_F(CollisionStepperTest, TellsWhereItTouches) {
  const int wall = AddBox({3, -50, -50}, {4, 50, 0});
  std::mt19937 random(4);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  for (int i = 0; i < 100; ++i) {
    SCOPED_TRACE(i);
    const double roll = 3 * any(), pitch = any(), yaw = 3 * any();
    const double side = 15 * any(), up = 15 * any();
    const Vector3d spin(9 * any(), 9 * any(), 9 * any());
    Start({2, 0, -25}, {15, side, up}, roll, pitch, yaw, spin);
    is_hit_ = false;
    for (int step = 0; step < 100 && !is_hit_; ++step) Step({0, 0, 0});
    ASSERT_EQ(stepper_.GetTouches().size(), 1u);
    const auto& touch = stepper_.GetTouches()[0];
    EXPECT_EQ(touch.obstacle, wall);
    EXPECT_NEAR(touch.place.x(), 3.0, 1e-9);
    ConvexShape placed;
    MoveShape(shape_, now_.pose.orientation.cast<double>().toRotationMatrix(),
              Place(), &placed);
    Separation separation;
    ASSERT_TRUE(FindSeparation(placed, MakeConvexShape({touch.place}, 0.0),
                               Vector3d::UnitX(), &separation));
    EXPECT_LT(separation.gap, 0.007) << "It turns a little out of the way";
  }
}

TEST_F(CollisionStepperTest, TellsWhereItIsInSomething) {
  const int wall = AddBox({0.24, -50, -50}, {4, 50, 0});
  for (double tilt : {-0.02, 0.02}) {
    SCOPED_TRACE(tilt);
    Start({0, 0, -25}, Vector3d::Zero(), 0, tilt);
    Step({0, 0, -kGravity});
    ASSERT_EQ(stepper_.GetTouches().size(), 1u);
    const auto& touch = stepper_.GetTouches()[0];
    EXPECT_EQ(touch.obstacle, wall);
    EXPECT_LT((touch.normal - Vector3d(-1, 0, 0)).norm(), 1e-6);
    EXPECT_NEAR(touch.place.x(), 0.24, 1e-9);
    EXPECT_NEAR(std::abs(touch.place.y()), 0.25, 1e-3);
    EXPECT_NEAR(touch.place.z(), -25 + (tilt > 0 ? 0.1 : -0.1), 0.006)
        << "Should be where it is the deepest";
    EXPECT_EQ(touch.impulse, 0.0);
  }

  // From somewhere deep inside there is no way out
  Start({2, 0, -25});
  Step({0, 0, -kGravity});
  ASSERT_EQ(stepper_.GetTouches().size(), 1u);
  EXPECT_LT((stepper_.GetTouches()[0].place - Vector3d(2, 0, -25)).norm(),
            1e-6);
}

// It is so deep in a block that this does not push it, but the ground does
TEST_F(CollisionStepperTest, TellsWhatItIsInWhileItStands) {
  const int ground = AddGround();
  const int block = AddBox({-1, -1, -3}, {1, 1, 0});
  Start({0, 0, -0.101});
  Hurry(0.5);
  for (double lift : {0.0, 0.9}) {
    SCOPED_TRACE(lift);
    const double needed = (1 - lift) * body_.GetMass() * kGravity * step_sec_;
    for (int i = 0; i < 5; ++i) {
      Step({0, 0, -lift * kGravity});
      ASSERT_TRUE(StandsStill());
      ASSERT_EQ(stepper_.GetTouches().size(), 2u);
      for (const auto& touch : stepper_.GetTouches()) {
        if (touch.obstacle == block) {
          EXPECT_EQ(touch.impulse, 0.0);
        } else {
          EXPECT_EQ(touch.obstacle, ground);
          EXPECT_GT(touch.impulse, 0.1 * needed);
          EXPECT_LT(touch.impulse, 1.001 * needed);
        }
      }
    }
  }
}

// It has leaned on a wall, and then it only stands beside it
TEST_F(CollisionStepperTest, TellsNothingAboutAWallThatDoesNotPush) {
  const int ground = AddGround();
  AddBox({0.26, -1, -1}, {1, 1, 0});
  Start({0, 0, -0.101});
  Hurry(1.0, {0.8 * kGravity, 0, 0});
  ASSERT_TRUE(StandsStill());
  EXPECT_EQ(stepper_.GetTouches().size(), 2u);
  for (int i = 0; i < 5; ++i) {
    Step(Vector3d::Zero());
    EXPECT_TRUE(StandsStill());
    ASSERT_EQ(stepper_.GetTouches().size(), 1u);
    EXPECT_EQ(stepper_.GetTouches()[0].obstacle, ground);
  }
}

// Whatever it hits, an accelerometer and a gyroscope feel all that changes its
// speed and its attitude
TEST_F(CollisionStepperTest, TellsWhatSensorsFeel) {
  AddGround();
  AddBox({3, -50, -50}, {4, 50, 0});
  std::mt19937 random(8);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  int hits = 0;
  double most = 0.0;  // that the last spin of a step is away from the turn
  for (double step : {0.001, 0.003, 0.01}) {
    step_sec_ = step;
    for (int i = 0; i < 20; ++i) {
      SCOPED_TRACE(testing::Message() << step << " s, " << i);
      const Vector3d spin(9 * any(), 9 * any(), 9 * any());
      Start({1, 0, -2}, {9 * any(), 9 * any(), 5 * any()}, 3 * any(), any(),
            3 * any(), spin);
      for (int k = 0; k < std::lround(2.0 / step); ++k) {
        const Kinematics before = now_;
        Step(Vector3d(3 * any(), 3 * any(), 3 * any()));
        if (!is_hit_) {
          EXPECT_EQ(now_.contact_accels.linear, Vector3::Zero());
          EXPECT_EQ(now_.contact_accels.angular, Vector3::Zero());
          EXPECT_EQ(now_.contact_spin, Vector3::Zero());
          continue;
        }
        ++hits;
        const float dt = static_cast<float>(step);
        const Vector3 change = now_.twist.linear - before.twist.linear;
        const auto told = now_.GetTotalAccels();
        EXPECT_LT((told.linear * dt - change).norm(), 1e-5f);
        const Vector3 more_spin = now_.twist.angular - before.twist.angular;
        EXPECT_LT((told.angular * dt - more_spin).norm(), 1e-5f);
        const Vector3 turn = (now_.twist.angular + now_.contact_spin) * dt;
        const Quaternion there =
            before.pose.orientation *
            Quaternion(AngleAxis(turn.norm(), turn.stableNormalized()));
        EXPECT_LT(there.angularDistance(now_.pose.orientation), 2e-6f);
        most = std::max<double>(most, now_.contact_spin.norm());
      }
    }
  }
  EXPECT_GT(hits, 1000);
  EXPECT_GT(most, 5.0);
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

// It only looks for new obstacles when it leaves the region that it knows. This
// wall is just outside of that.
TEST_F(CollisionStepperTest, KeepsItsDistanceToAWallThatWasFarAway) {
  shape_ = MakeConvexShape({{0, 0, 0}}, 0.2);
  step_sec_ = 0.001;
  for (double place = 0.45; place < 0.456; place += 1e-4) {
    SCOPED_TRACE(place);
    obstacles_.Clear();
    solids_.clear();
    stepper_.SetShape(shape_);
    AddBox({place, -1, -1}, {place + 1, 1, 1});
    Start({0, 0, 0}, {0.5, 0, 0});
    Hurry(0.48, {0, 0, -kGravity});
    Fly(0.04, {0, 0, -kGravity});
    EXPECT_GT(least_room_, 0.95 * kSkin);
  }
}

// Much of its mass is outside of its shape. So it turns with more energy than
// its shape tells, and one end moves twice as fast as its middle.
TEST_F(CollisionStepperTest, HitsAWallWithItsFasterEnd) {
  SetVehicle({0.01, 0.01, 0.3}, 0.1);
  body_.SetInertia(Matrix3x3::Identity() * 0.1f);
  for (double place = 0.02; place < 0.1; place += 0.002) {
    SCOPED_TRACE(place);
    obstacles_.Clear();
    solids_.clear();
    AddBox({place, -3, -3}, {place + 0.002, 3, 3});
    Start({0, 0, 0}, {10, 0, 0}, 0, 0, 0, {0, 33, 0});
    Fly(0.03, {0, 0, -kGravity});
    ExpectNothingWasEntered();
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

// Somebody has put it exactly on the ground
TEST_F(CollisionStepperTest, IsLiftedToTheUsualHeight) {
  AddGround();
  for (double gap : {0.0, 1e-5, 5e-5, 9e-5}) {
    SCOPED_TRACE(gap);
    Start({0, 0, -0.1 - gap});
    stepper_.Forget();
    Hurry(0.5);
    EXPECT_TRUE(StandsStill());
    EXPECT_NEAR(Room(), kSkin, 4e-4);
  }
}

// Whoever stands on tips and ridges has to feel them in every step
TEST_F(CollisionStepperTest, StandsStillOnTipsAndRidges) {
  const auto add_ridge = [this](double x, double y, double depth, double half) {
    std::vector<Vector3d> points{{x, y - half, depth}, {x, y + half, depth}};
    for (double side : {-0.05, 0.05}) {
      points.emplace_back(x + side, y - half - 0.05, 0.1);
      points.emplace_back(x + side, y + half + 0.05, 0.1);
    }
    Add(points, 0.0);
  };
  for (const std::string kind : {"tips", "ridges", "tips at three heights",
                                 "two tips and a post", "tips and a ridge"}) {
    obstacles_.Clear();
    solids_.clear();
    if (kind == "ridges") {
      for (double x : {-0.15, 0.15}) add_ridge(x, 0, 0, 0.2);
    } else {
      const double lower = kind == "tips at three heights" ? 3e-4 : 0.0;
      add_ridge(-0.1, 0.12, 0, 0);
      add_ridge(-0.1, -0.12, lower, 0);
      if (kind == "two tips and a post") {
        AddBox({0.14, -0.01, 0}, {0.16, 0.01, 0.1});
      } else {
        add_ridge(0.15, 0, 2 * lower, kind == "tips and a ridge" ? 0.1 : 0.0);
      }
    }
    for (double height = 1e-4; height < 1.2e-3; height += 2e-5) {
      SCOPED_TRACE(kind + ", " + std::to_string(1e3 * height) + " mm");
      Start({0, 0, -0.1 - height});
      for (int i = 0; i < 100; ++i) Step(Vector3d::Zero());
      const Vector3d place = Place();
      for (int i = 0; i < 5; ++i) {
        Step(Vector3d::Zero());
        EXPECT_TRUE(is_hit_);
        EXPECT_TRUE(StandsStill());
        EXPECT_EQ(Place(), place);
      }
    }
  }
}

// On one large box, and on a floor of small triangles, where it has hundreds of
// contacts
TEST_F(CollisionStepperTest, StandsUntilSomethingChanges) {
  int floor = 0;
  const auto stand = [&](bool is_fine) {
    obstacles_.Clear();
    solids_.clear();
    body_.SetFriction(0.5f);
    turn_.setZero();
    floor = is_fine ? AddField(40,
                               [](int i, int k) {
                                 return Vector3d(0.05 * i - 1, 0.05 * k - 1, 0);
                               })
                    : AddGround();
    Start({0.013, 0.027, -0.102}, {0, 0, 0}, 0, 0, 0.3);
    Hurry(0.5);
    EXPECT_TRUE(StandsStill());
    return Place();
  };
  for (bool is_fine : {false, true}) {
    SCOPED_TRACE(is_fine);

    // Friction holds it up to half of its weight
    Vector3d place = stand(is_fine);
    Hurry(0.3, {0.49 * kGravity, 0, 0});
    EXPECT_EQ(Place(), place);
    Hurry(0.3, {0.52 * kGravity, 0, 0});
    EXPECT_NEAR(Speed().x(), 0.02 * kGravity * 0.3, 1e-3);
    Hurry(0.5);
    EXPECT_TRUE(StandsStill());
    place = Place();
    body_.SetFriction(0.3f);
    Hurry(0.3, {0, 0.32 * kGravity, 0});
    EXPECT_NEAR(Speed().y(), 0.02 * kGravity * 0.3, 1e-3);

    place = stand(is_fine);
    Hurry(0.3, {0, 0, -0.99 * kGravity});
    EXPECT_EQ(Place(), place);
    Hurry(0.3, {0, 0, -1.1 * kGravity});
    EXPECT_NEAR(Speed().z(), -0.1 * kGravity * 0.3, 2e-3);

    // It tips over when the push of the ground would have to be beside it
    const double inertia = body_.GetInertia()(0, 0);
    for (int i = 0; i < 16; ++i) {
      const double angle = i * M_PI / 8;
      const Vector3d aside(std::cos(angle), std::sin(angle), 0);
      const double room = 0.25 / aside.cwiseAbs().maxCoeff();
      const Vector3d most = body_.GetMass() * kGravity * room / inertia *
                            aside.cross(Vector3d::UnitZ());
      place = stand(is_fine);
      turn_ = 0.98 * most;
      Hurry(0.15);
      EXPECT_EQ(Place(), place) << angle;
      turn_ = 1.05 * most;
      Hurry(0.15);
      EXPECT_GT(now_.twist.angular.norm(), 0.1f) << angle;
    }

    // The world changes
    place = stand(is_fine);
    const int box = obstacles_.Add(
        "Box", BoxCorners({-0.1, -0.1, -0.1}, {0.1, 0.1, 0.1}), 0.0,
        Eigen::Affine3d(Eigen::Translation3d(place + Vector3d(0.4, 0.4, 0))));
    Hurry(0.1);
    EXPECT_EQ(Place(), place);
    obstacles_.Move(
        box,
        Eigen::Affine3d(Eigen::Translation3d(place + Vector3d(0.36, 0, 0))));
    Hurry(0.5);
    EXPECT_LT(Place().x(), place.x() - 0.01) << "Should be pushed aside";
    obstacles_.Remove(floor);
    obstacles_.Remove(box);
    Start(Place());
    Hurry(0.3);
    EXPECT_NEAR(Speed().z(), 0.3 * kGravity, 0.05);

    // Somebody puts it somewhere else, or turns it so that it is in the floor
    place = stand(is_fine);
    now_.pose.position.z() -= 0.5f;
    Hurry(0.1);
    EXPECT_NEAR(Speed().z(), 0.1 * kGravity, 0.05);
    place = stand(is_fine);
    const Quaternion turned(AngleAxis(0.15f, Vector3::UnitX()));
    now_.pose.orientation = turned;
    Hurry(0.1);
    EXPECT_GT(now_.pose.orientation.angularDistance(turned), 0.1f);
  }
}

TEST_F(CollisionStepperTest, StandsWhileSomethingMovesBesideIt) {
  AddGround();
  const int car = AddBox({-1, -1, -1}, {0, 1, -0.02});
  Start({0, 0, -0.101});
  for (int i = 0; i < 100; ++i) {
    const Eigen::Translation3d place(-0.2515 - 1e-5 * i, 0, 0);
    ASSERT_TRUE(obstacles_.Move(car, Eigen::Affine3d(place)));
    Step(Vector3d::Zero());
    if (i > 50) EXPECT_TRUE(StandsStill()) << i;
  }
}

// The motors push a bit differently in each step. A search for all contacts of
// so many small triangles each time would take longer than the step. So it must
// remember what holds it, also if it leans on a wall.
TEST_F(CollisionStepperTest, StandsOnSmallTrianglesWhileItsMotorsRun) {
  for (bool is_wall : {false, true}) {
    SCOPED_TRACE(is_wall);
    obstacles_.Clear();
    turn_.setZero();
    AddField(is_wall ? 40 : 100, [&](int i, int k) {
      const double first = is_wall ? -0.4 : -1.0;
      return Vector3d(0.02 * i + first, 0.02 * k + first, 0);
    });
    if (is_wall) {
      AddField(40, [](int i, int k) {
        return Vector3d(0.27, 0.02 * i - 0.4, 0.02 - 0.02 * k);
      });
    }
    const Vector3d wind((is_wall ? 0.8 : 0.0) * kGravity, 0, 0);
    if (is_wall) {
      Start({0.0185, 0.007, -0.1015});
    } else {
      Start({0.013, 0.027, -0.102}, Vector3d::Zero(), 0.0, 0.0, 0.3);
    }
    Hurry(is_wall ? 0.1 : 0.5, wind);
    ASSERT_TRUE(StandsStill());
    const double most = is_wall ? 45.0 : 25.0;
    double used = 0.0;
    for (int i = 0; i < 1000; ++i) {
      turn_ = most * Vector3d(std::sin(1.3 * i), std::cos(1.9 * i), 0);
      const Vector3d push(std::sin(1.7 * i), std::cos(2.3 * i),
                          -2.0 + 2.0 * std::sin(3.1 * i));
      used += Hurry(step_sec_, wind + push);
    }
    EXPECT_LT(used, 0.15) << "1000 steps";
  }
}

// A robot tells everybody when it begins to touch something and when it leaves
TEST_F(CollisionStepperTest, KnowsAllThingsOnWhichItStands) {
  AddCubes(0.05, {-8, -8, 0}, {8, 8, 1});
  Start({0.01, 0.02, -0.102});
  Hurry(0.5);
  ASSERT_TRUE(StandsStill());
  const auto count = [&] {
    const std::vector<int>& owners = stepper_.GetContactOwners();
    return std::set<int>(owners.begin(), owners.end()).size();
  };
  EXPECT_GE(count(), 100u);
}

TEST_F(CollisionStepperTest, FeelsWhenTheFloorIsMovedOrReplaced) {
  const auto get_place = [](int i, int k) {
    return Vector3d(0.05 * i - 1, 0.05 * k - 1, 0);
  };
  const int floor = AddField(40, get_place);
  Start({0.013, 0.027, -0.102});
  Hurry(0.5);
  ASSERT_TRUE(StandsStill());
  const Vector3d place = Place();
  ASSERT_EQ(stepper_.GetTouches().size(), 1u);
  EXPECT_EQ(stepper_.GetTouches()[0].obstacle, floor);

  const int other = AddField(40, get_place);
  obstacles_.Remove(floor);
  Hurry(0.01);
  EXPECT_EQ(Place(), place);
  ASSERT_EQ(stepper_.GetTouches().size(), 1u);
  EXPECT_EQ(stepper_.GetTouches()[0].obstacle, other);

  // By so little that the same triangles are around it
  obstacles_.Move(other, Eigen::Affine3d(Eigen::Translation3d(0, 0, 0.002)));
  Hurry(0.5);
  EXPECT_TRUE(StandsStill());
  EXPECT_NEAR(Place().z(), place.z() + 0.002, 5e-4);
}

// It stands with one half on small triangles and with the other one on a box
TEST_F(CollisionStepperTest, TellsWhatItStandsOnAllTheTime) {
  const int floor = AddField(
      40, [](int i, int k) { return Vector3d(0.05 * i - 2, 0.05 * k - 1, 0); });
  const int box = AddBox({0.0, -1, 0}, {1, 1, 1});
  Start({0.0, 0.027, -0.102});
  Hurry(0.5);
  for (int i = 0; i < 10; ++i) {
    Hurry(step_sec_);
    ASSERT_TRUE(StandsStill());
    double sum = 0.0;
    ASSERT_EQ(stepper_.GetTouches().size(), 2u);
    for (const auto& touch : stepper_.GetTouches()) {
      EXPECT_TRUE(touch.obstacle == floor || touch.obstacle == box);
      EXPECT_GE(touch.place.x() * (touch.obstacle == box ? 1 : -1), -1e-9);
      sum += touch.impulse;
    }
    EXPECT_NE(stepper_.GetTouches()[0].obstacle,
              stepper_.GetTouches()[1].obstacle);
    EXPECT_GT(sum, 0.2 * 0.5 * body_.GetMass() * kGravity * step_sec_);
  }
}

// A push so strong that it gets to the wall in the same step
TEST_F(CollisionStepperTest, HitsWhatIsBesideItFromAStand) {
  AddGround();
  AddBox({0.255, -1, -1}, {0.265, 1, 0});
  Start({0, 0, -0.102});
  Hurry(0.5);
  ASSERT_TRUE(StandsStill());
  Hurry(step_sec_, {5000, 0, 0});
  EXPECT_LT(Place().x(), 0.0045);
  Hurry(0.1, {1000, 0, 0});
  EXPECT_LT(Place().x(), 0.0045);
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

// Inside a floor of boxes or triangles there are many edges and sides. Nobody
// who lands there may trip over them.
TEST_F(CollisionStepperTest, LandsOnManyPiecesAsOnOne) {
  std::vector<Vector3d> on_one;
  for (int kind = 0; kind < 5; ++kind) {
    const double cell = kind % 2 ? 1.0 : 0.25;
    const int cells = static_cast<int>(14 / cell);
    const auto get_place = [&](int i, int k) -> Vector3d {
      return Vector3d(i * cell - 3.0, k * cell - 7.0, 0.0);
    };
    obstacles_.Clear();
    solids_.clear();
    if (kind == 0) {
      AddGround();
    } else if (kind < 3) {
      for (int i = 0; i < cells; ++i)
        for (int k = 0; k < cells; ++k)
          AddBox(get_place(i, k), get_place(i + 1, k + 1) + Vector3d(0, 0, 1));
    } else {
      AddField(cells, get_place);
    }

    size_t number = 0;
    for (int seed = 0; seed < 8; ++seed) {
      for (double speed : {1.0, 3.0, 10.0}) {
        for (double tilt : {0.0, 0.1}) {
          for (double step_sec : {0.003, 0.01}) {
            std::mt19937 random(seed);
            const auto any = [&] {
              return 2.0 * random() / random.max() - 1.0;
            };
            const double heading = 0.3 * any(), yaw = 3.0 * any();
            const double x = any(), y = any(), z = -0.18 + 0.02 * any();
            const double roll = tilt * any(), pitch = tilt * any();
            step_sec_ = step_sec;
            Start({x, y, z},
                  {speed * std::cos(heading), speed * std::sin(heading), 0.5},
                  roll, pitch, yaw);
            Hurry(0.3);
            if (kind == 0) {
              on_one.push_back(Speed());
              continue;
            }
            EXPECT_LT((Speed() - on_one[number++]).norm(), 0.1 * speed)
                << "kind " << kind << ", seed " << seed << ", " << speed
                << " m/s, tilt " << tilt << ", step " << step_sec;
          }
        }
      }
    }
  }
}

// Without friction a hill of triangles only takes what is lost in its bends
TEST_F(CollisionStepperTest, SlidesOverAHillWithoutAStumble) {
  body_.SetFriction(0.0f);
  body_.SetRestitution(0.0f);
  const auto get_height = [](double x, double y) {
    return 0.15 * std::sin(0.8 * x) + 0.1 * std::sin(0.6 * y);
  };
  AddField(100, [&](int i, int k) -> Vector3d {
    const double x = 0.4 * i - 5.0, y = 0.4 * k - 20.0;
    return Vector3d(x, y, get_height(x, y));
  });
  for (int seed = 0; seed < 20; ++seed) {
    for (double step_sec : {0.003, 0.01}) {
      SCOPED_TRACE(testing::Message() << "seed " << seed << ", " << step_sec);
      std::mt19937 random(seed);
      const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
      step_sec_ = step_sec;
      const double y = any(), heading = 0.5 * any(), yaw = 3.0 * any();
      Start({0, y, get_height(0, y) - 0.2},
            {6.0 * std::cos(heading), 6.0 * std::sin(heading), 0}, 0, 0, yaw);
      Hurry(0.5);
      const auto get_all_energy = [&] {
        return Energy() - body_.GetMass() * kGravity * Place().z();
      };
      const double before = get_all_energy();
      Hurry(2.5);
      EXPECT_GT(Place().x(), 10.0);
      EXPECT_GT(get_all_energy(), 0.9 * before);
      EXPECT_LT(get_all_energy(), before + 0.01);
      EXPECT_LT(now_.twist.angular.norm(), 5.0f) << "It should not tumble";
    }
  }
}

TEST_F(CollisionStepperTest, HitsAWallOfPiecesAsASolidOne) {
  std::vector<Vector3d> at_one;
  for (int kind = 0; kind < 3; ++kind) {
    obstacles_.Clear();
    solids_.clear();
    const auto get_place = [&](int i, int k) -> Vector3d {
      return Vector3d(0, 0.25 * i - 5.0, 0.25 * k - 5.0);
    };
    if (kind == 0) {
      AddBox({0, -9, -9}, {1, 9, 9});
    } else if (kind == 1) {
      for (int i = 0; i < 40; ++i)
        for (int k = 0; k < 40; ++k)
          AddBox(get_place(i, k), get_place(i + 1, k + 1) + Vector3d(1, 0, 0));
    } else {
      AddField(40, get_place);
    }
    size_t number = 0;
    int others = 0;
    for (int seed = 0; seed < 20; ++seed) {
      for (double speed : {2.0, 6.0}) {
        std::mt19937 random(seed);
        const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
        const double y = any(), z = any(), along = any(), up = any();
        const double roll = 0.3 * any(), pitch = 0.3 * any(), yaw = 3 * any();
        Start({-0.5, y, z}, speed * Vector3d(1.0, along, 0.3 * up), roll, pitch,
              yaw);
        Hurry(0.6, {2.0, 0, -kGravity});
        if (kind == 0) {
          at_one.push_back(Speed());
          continue;
        }
        others += (Speed() - at_one[number++]).norm() > 0.1 * speed;
      }
    }
    // Where two corners come almost at once, the smallest difference decides
    // which of them stops it
    EXPECT_LE(others, 2) << "kind " << kind;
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
    EXPECT_LT(turning.cross(axle).norm(), 0.02 * turning.norm() + 1e-3);
  }
}

// It turns so fast that some steps are taken in several parts
TEST_F(CollisionStepperTest, DoesNotSpeedUpAPoleThatSpins) {
  AddGround();
  SetVehicle({1.5, 0.025, 0.025}, 2.0);
  body_.SetInertia(Vector3(0.00083f, 1.5f, 1.5f).asDiagonal());
  std::mt19937 random(4);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  for (double step : {0.003, 0.01, 0.02}) {
    step_sec_ = step;
    for (int i = 0; i < 100; ++i) {
      SCOPED_TRACE(step);
      SCOPED_TRACE(i);
      const double roll = 3 * any(), pitch = any();
      const Vector3d spin(200 * any(), 8 * any(), 8 * any());
      Start({0, 0, -1.6}, {0, 0, 4}, roll, pitch, 0.0, spin);
      Fly(1.5);
      ExpectNothingWasEntered();
      ExpectNoEnergyWasAdded();
    }
  }
}

TEST_F(CollisionStepperTest, DoesNotSpeedUpAPoleInAGroove) {
  // It hits both walls so often that its steps are halved again and again
  SetVehicle({0.3, 0.005, 0.005}, 0.1);
  body_.SetInertia(Vector3(1.7e-6f, 0.003f, 0.003f).asDiagonal());
  std::mt19937 random(7);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  for (double step : {0.003, 0.01, 0.02}) {
    step_sec_ = step;
    for (int i = 0; i < 100; ++i) {
      SCOPED_TRACE(step);
      SCOPED_TRACE(i);
      AddGroove(0.35 + 0.15 * any());
      body_.SetRestitution(static_cast<float>(0.5 + 0.45 * any()));
      body_.SetFriction(i % 2 == 0 ? 0.0f : 0.5f);
      const Vector3d velocity(any(), any(), 1 + any());
      const double roll = 3 * any(), pitch = any(), yaw = 3 * any();
      const Vector3d spin(any(), any(), any());
      Start({0, 0, -2}, velocity, roll, pitch, yaw, 20 * spin);
      Fly(1.5);
      ExpectNothingWasEntered();
      ExpectNoEnergyWasAdded();
    }
  }
}

TEST_F(CollisionStepperTest, NeverHangsInTheAir) {
  // Thin and smooth poles with a mass that does not fit their shape turn so
  // fast after a hit that no part of a step is short enough
  std::mt19937 random(3);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  const auto vector = [&]() -> Vector3d {
    const double x = any(), y = any();
    return Vector3d(x, y, any());
  };
  AddGround();
  AddBox({3.6, -20, -20}, {5, 20, 0});
  const Vector3d half(2.8, 0.05, 0.05);
  SetVehicle(half, 27);
  body_.SetRestitution(0.1f);
  body_.SetFriction(0.0f);
  for (int i = 0; i < 80; ++i) {
    SCOPED_TRACE(i);
    const Vector3d wide = 27 * 0.3 * half.cwiseProduct(half);
    const Vector3d inertia = Vector3d::Constant(wide.sum()) - wide;
    const Eigen::Matrix3d turn =
        Eigen::AngleAxisd(3 * any(), vector().normalized()).toRotationMatrix();
    body_.SetInertia(
        (turn * inertia.asDiagonal() * turn.transpose()).cast<float>());
    const double roll = 3 * any(), pitch = 1.4 * any(), yaw = 3 * any();
    const Vector3d velocity = 15 * vector();
    Start({0, 0, -2.9}, velocity, roll, pitch, yaw, 10 * vector());
    now_.accels.linear.z() = kGravity;
    int hangs = 0;
    for (int step = 0; step < 700 && hangs < 5; ++step) {
      const Pose before = now_.pose;
      Fly(step_sec_);
      if ((now_.twist.linear - free_.twist.linear).norm() > 0.1f)
        EXPECT_FALSE(stepper_.GetTouches().empty()) << "Should tell who did it";
      const bool moves =
          now_.pose.position != before.position ||
          now_.pose.orientation.coeffs() != before.orientation.coeffs();
      hangs = moves || StandsStill() ? 0 : hangs + 1;
    }
    EXPECT_LT(hangs, 5) << "Hangs at a height of " << -Place().z();
    EXPECT_NEAR(Speed().y(), velocity.y(), 1e-3)
        << "The ground and the wall are smooth";
    ExpectNothingWasEntered();
    // It hits something in many steps one after the other, and each time
    // gravity does not slow it down until the end of the step
    ExpectNoEnergyWasAdded(0.01);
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

// Most robots start with their origin at the height of the floor
TEST_F(CollisionStepperTest, IsLiftedOutOfAThinFloor) {
  std::mt19937 random(6);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  for (double height : {0.04, 0.08, 0.2}) {
    SetVehicle({0.15, 0.15, 0.5 * height}, 1.5);
    for (double width : {0.0, 0.25, 9.0, 99.0}) {  // of its triangles
      SCOPED_TRACE(testing::Message() << height << " m, " << width << " m");
      obstacles_.Clear();
      solids_.clear();
      if (width > 0.0) {
        AddField(8, [&](int i, int k) {
          return Vector3d((i - 4) * width, (k - 4) * width, 0);
        });
      } else {
        AddBox({-5, -5, 0}, {5, 5, 0.01});
      }
      for (int i = 0; i < 20; ++i) {
        const double depth = 0.2 * height * std::abs(any());
        const double x = 0.4 * width * any(), y = 0.4 * width * any();
        Start({x, y, depth}, Vector3d::Zero(), 0.03 * any(), 0.03 * any(),
              3 * any());
        Fly(1.5);
        EXPECT_NEAR(Place().z(), -0.5 * height - 0.001, 4e-4);
        EXPECT_LT(most_speed_, 1.0) << "Should not be shot out";
      }
    }
  }
}

// Only one corner is in a triangle, and the others still carry the other side
TEST_F(CollisionStepperTest, DoesNotTrembleAfterItWasLifted) {
  std::mt19937 random(3);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  AddField(20, [](int i, int k) {
    return Vector3d(0.15 * (i - 10), 0.15 * (k - 10), 0);
  });
  step_sec_ = 0.02;
  for (int i = 0; i < 100; ++i) {
    SCOPED_TRACE(i);
    const double tilt = 0.04 * any(), yaw = 3.0 * any();
    const double corner = 0.25 * std::sin(std::abs(tilt)) + 0.1;
    Start({0.2 * any(), 0.2 * any(), -corner + 0.01 * (1.0 + any())},
          Vector3d::Zero(), 0.0, tilt, yaw);
    Hurry(4.0);
    EXPECT_TRUE(StandsStill());
    EXPECT_NEAR(Place().z(), -0.101, 5e-4);
  }
}

TEST_F(CollisionStepperTest, GetsOutOfSomethingRound) {
  Add({{0, 0, -3}, {0, 0, 3}}, 0.3);
  for (double depth : {0.002, 0.02, 0.045}) {
    for (double yaw : {0.0, 0.3}) {
      SCOPED_TRACE(testing::Message() << depth << " m, " << yaw);
      const double half = 0.25 * (std::cos(yaw) + std::sin(yaw));
      Start({0.3 + half - depth, 0, 0}, Vector3d::Zero(), 0, 0, yaw);
      Fly(1.0, {0, 0, -kGravity});
      EXPECT_GT(Room(), 1e-4);
      EXPECT_LT(most_speed_, 1.0) << "Should not be shot out";
    }
  }
}

// The way down into the ground is the shortest one, but there is no room
TEST_F(CollisionStepperTest, GetsOutOfAWallThatStandsOnTheGround) {
  AddGround();
  AddBox({0, -3, -2}, {0.2, 3, 0});
  SetVehicle({0.05, 0.05, 0.015}, 0.1);
  for (double depth : {0.01, 0.035, 0.045}) {
    SCOPED_TRACE(depth);
    Start({-0.05 + depth, 0, -0.016});
    Fly(1.0);
    EXPECT_TRUE(StandsStill());
    EXPECT_LT(Place().x(), -0.05);
    EXPECT_NEAR(Place().z(), -0.016, 5e-4);
  }

  // It is lifted onto a pad that is higher than itself
  AddBox({-3, -3, -0.04}, {-1, 3, 0});
  Start({-2, 0, -0.016});
  Fly(1.0);
  EXPECT_TRUE(StandsStill());
  EXPECT_NEAR(Place().z(), -0.056, 5e-4);
}

// The ground lifts everybody through what is above him. But this one is only in
// the wall.
TEST_F(CollisionStepperTest, IsHeldByACeilingWhileItGetsOutOfAWall) {
  AddGround();
  AddBox({0, -3, -3}, {1, 3, 0});
  AddBox({-3, -3, -0.2055}, {0, 3, -0.2035});
  for (double depth : {0.01, 0.03, 0.045}) {
    SCOPED_TRACE(depth);
    Start({-0.25 + depth, 0, -0.102});
    stepper_.Forget();
    Hurry(0.5, {0, 0, -5 * kGravity});
    EXPECT_LT(Place().x(), -0.25);
    EXPECT_GT(Place().z(), -0.104);
  }
}

TEST_F(CollisionStepperTest, IsPushedDownOutOfACeiling) {
  AddBox({-2, -2, -3}, {2, 2, -2});
  for (double depth : {0.005, 0.02, 0.045}) {
    SCOPED_TRACE(depth);
    Start({0, 0, -1.9 - depth});
    stepper_.Forget();
    Hurry(1.0, {0, 0, -kGravity});
    EXPECT_GT(Room(), 1e-4);
    EXPECT_LT(Place().z(), -1.8);
  }
}

// It is squeezed between both, but nothing pulls it up through the ceiling
TEST_F(CollisionStepperTest, StaysUnderACeilingThatIsTooLow) {
  for (double height : {0.2, 0.03}) {
    SetVehicle({0.25, 0.25, 0.5 * height}, 1.5);
    for (double share : {0.02, 0.1, 0.18}) {
      for (bool is_solid : {true, false}) {
        SCOPED_TRACE(testing::Message() << height << " m, " << share << " in "
                                        << (is_solid ? "plate" : "triangles"));
        obstacles_.Clear();
        solids_.clear();
        AddGround();
        const double level = -0.001 - (1.0 - share) * height;
        if (is_solid) {
          AddBox({-2, -2, level - 0.003}, {2, 2, level});
        } else {
          AddField(8, [&](int i, int k) {
            return Vector3d(0.5 * (i - 4), 0.5 * (k - 4), level);
          });
        }
        Start({0.1, 0.2, -0.5 * height - 0.001});
        Hurry(2.0);
        EXPECT_NEAR(Place().z(), -0.5 * height - 0.001, 5e-4);
      }
    }
  }
}

// Every triangle is an obstacle of its own. None of them knows that it is a
// part of a wall and that the vehicle cannot get out to the side.
TEST_F(CollisionStepperTest, GetsOutOfAWallOfSmallTriangles) {
  constexpr double kCell = 0.05;
  AddField(60, [&](int i, int k) {
    return Vector3d(kCell * (i - 30), kCell * (k - 30), 0);
  });
  AddField(60, [&](int i, int k) {
    return Vector3d(1, kCell * (i - 30), 0.2 - kCell * k);
  });
  for (double depth : {0.002, 0.01, 0.03}) {
    for (double yaw : {0.0, 0.3}) {
      SCOPED_TRACE(depth);
      SCOPED_TRACE(yaw);
      const double reach = 0.25 * (std::cos(yaw) + std::sin(yaw));
      Start({1.0 - reach + depth, 0.013, -0.09}, Vector3d::Zero(), 0, 0, yaw);
      Hurry(3.0);
      EXPECT_TRUE(StandsStill());
      EXPECT_LT(BoxAroundIt().max().x(), 1.0);
      EXPECT_GT(BoxAroundIt().max().x(), 1.0 - 0.02);
      EXPECT_NEAR(Place().y(), 0.013, 0.02) << "Should not creep along it";
      EXPECT_NEAR(Place().z(), -0.101, 4e-4);
    }
  }
}

// The shortest way out of one cube often leads into the next one. The vehicle
// must not hang between them, and the computer must not think for too long.
TEST_F(CollisionStepperTest, GetsOutOfACornerOfSmallCubes) {
  for (int seed : Seeds(60, {238, 621, 2680})) {
    SCOPED_TRACE(seed);
    std::mt19937 random(seed);
    const auto between = [&](double low, double high) {
      return low + (high - low) * (random() / 4294967296.0);
    };
    const double size = between(0.08, 0.4);
    const int count = static_cast<int>(std::ceil(0.7 / size));
    obstacles_.Clear();
    solids_.clear();
    AddCubes(size, {-2 * count, -count, 0}, {0, count, 1});  // a floor
    AddCubes(size, {0, -count, -count}, {1, count, 0});      // and two walls
    AddCubes(size, {-2 * count, count, -count}, {0, count + 1, 0});

    const double length = between(0.1, 0.35), width = between(0.1, 0.35);
    const double height = between(0.04, 0.15), yaw = between(-3, 3);
    SetVehicle({length, width, height}, 1.5);
    const double c = std::abs(std::cos(yaw)), s = std::abs(std::sin(yaw));
    const double x = -c * length - s * width + between(0.001, 0.03);
    const double y =
        count * size - s * length - c * width + between(0.001, 0.03);
    Start({x, y, -height + between(0.001, 0.03)}, Vector3d::Zero(), 0, 0, yaw);
    EXPECT_LT(Hurry(2.0), 1.0) << "Should be faster than in reality";
    EXPECT_TRUE(StandsStill());
    EXPECT_LT((Place() - Vector3d(x, y, -height)).norm(), 0.08);
    EXPECT_GT(Room(), 0.0);
    Hurry(1.0, {-4, -4, -2 * kGravity});
    EXPECT_LT(Place().x(), x - 1.0) << "Should fly away";
  }
}

// Beside a trunk and in a crown of balls that lie in each other. Only one start
// in 4000 is caught there.
TEST_F(CollisionStepperTest, GetsOutOfATree) {
  for (int seed : Seeds(100, {149, 539, 709, 824})) {
    SCOPED_TRACE(seed);
    std::mt19937 random(seed);
    const auto between = [&](double low, double high) {
      return low + (high - low) * (random() / 4294967296.0);
    };
    obstacles_.Clear();
    solids_.clear();
    AddGround();
    const double trunk = between(0.05, 0.3);
    Add({{0, 0, 0.3}, {0, 0, -2}}, trunk);
    for (int i = 0; i < 3; ++i) {
      const double x = between(-0.4, 0.4), y = between(-0.4, 0.4);
      const double z = between(-2.6, -1.8);
      Add({{x, y, z}}, between(0.4, 0.9));
    }
    const double length = between(0.1, 0.35), width = between(0.1, 0.35);
    const double height = between(0.04, 0.15), side = between(-3, 3);
    SetVehicle({length, width, height}, 1.5);
    const Vector3d out(std::cos(side), std::sin(side), 0);
    const Vector3d place =
        (trunk + 0.2) * out + Vector3d(0, 0, between(-3.0, -height));
    Start(place, Vector3d::Zero(), 0, 0, between(-3, 3));
    EXPECT_LT(Hurry(2.0), 1.0) << "Should be faster than in reality";
    Hurry(1.5, 8.0 * out - Vector3d(0, 0, 1.6 * kGravity));
    EXPECT_GT((Place() - place).norm(), 1.5) << "Should fly away";
  }
}

// The walls, the floor and the ceiling are one mesh. While somebody gets out of
// the floor, the edges of that mesh do not hold him. But nobody gets out of the
// room there, however fast he is.
TEST_F(CollisionStepperTest, StaysInARoomOfTriangles) {
  std::vector<Vector3d> points;
  std::vector<int> corners;
  const auto add_side = [&](const Vector3d& start, const Vector3d& along,
                            const Vector3d& across, double cell) {
    const int n = std::max(1, static_cast<int>(along.norm() / cell + 0.5));
    const int m = std::max(1, static_cast<int>(across.norm() / cell + 0.5));
    const int first = static_cast<int>(points.size());
    for (int i = 0; i <= n; ++i) {
      for (int k = 0; k <= m; ++k)
        points.push_back(start + along * i / n + across * k / m);
    }
    for (int i = 0; i < n; ++i) {
      for (int k = 0; k < m; ++k) {
        const int a = first + i * (m + 1) + k, b = a + m + 1;
        for (int corner : {a, b, b + 1, a, b + 1, a + 1})
          corners.push_back(corner);
      }
    }
  };
  for (int seed : Seeds(150, {23657})) {
    SCOPED_TRACE(seed);
    std::mt19937 random(seed);
    const auto between = [&](double low, double high) {
      return low + (high - low) * (random() / 4294967296.0);
    };
    points.clear();
    corners.clear();
    const double cell = std::exp(between(-2.3, 1.1));
    const Vector3d x(4, 0, 0), y(0, 4, 0), z(0, 0, 2);
    for (double height : {0.0, -2.0}) add_side({-2, -2, height}, x, y, cell);
    for (double side : {-2.0, 2.0}) {
      add_side({-2, side, -2}, x, z, cell);
      add_side({side, -2, -2}, y, z, cell);
    }
    // And a few poles
    for (int i = 0; i < seed % 4; ++i) {
      const double px = between(-1.8, 1.8), py = between(-1.8, 1.8);
      add_side({px, py, -2}, {0.03, 0.03, 0}, z, 9);
    }
    obstacles_.Clear();
    obstacles_.Place("Room", obstacles_.AddMesh(points, corners),
                     Eigen::Affine3d::Identity());

    const double length = between(0.05, 0.3), width = between(0.05, 0.3);
    const double height = between(0.03, 0.15), way = between(-3, 3);
    SetVehicle({length, width, height}, 1.5);
    const double speed = std::exp(between(0.0, 3.4));
    const double rise = between(-0.5, 0.1), px = between(-1.3, 1.3);
    const double py = between(-1.3, 1.3), depth = between(0.001, 0.045);
    const Vector3d ahead(std::cos(way), std::sin(way), 0);
    step_sec_ = std::exp(between(-6.9, -3.9));
    Start({px, py, -height + depth}, speed * (ahead + Vector3d(0, 0, rise)), 0,
          0, between(-3, 3));
    Hurry(1.0, 6.0 * ahead);
    const Eigen::AlignedBox3d room(Vector3d(-2, -2, -2), Vector3d(2, 2, 0));
    EXPECT_TRUE(room.contains(BoxAroundIt()));
  }
}

// A rock of many small triangles that look into all directions
TEST_F(CollisionStepperTest, GetsOutOfARock) {
  int count = 0;
  for (double size : {0.3, 0.1, 0.05}) {  // of a triangle
    for (int seed : Seeds(40, {945, 1152})) {
      SCOPED_TRACE(testing::Message() << size << " m, " << seed);
      std::mt19937 random(seed);
      const auto between = [&](double low, double high) {
        return low + (high - low) * (random() / 4294967296.0);
      };
      obstacles_.Clear();
      solids_.clear();
      AddGround();
      const double x = between(0.4, 1.2), y = between(0.4, 1.2);
      const double z = between(0.4, 1.0);
      const int around = std::max(6, static_cast<int>(5.0 / size));
      const int down = std::max(4, static_cast<int>(2.5 / size));
      std::vector<Vector3d> points;
      std::vector<int> corners;
      for (int i = 0; i <= down; ++i) {
        for (int k = 0; k < around; ++k) {
          const double a = M_PI * i / down, b = 2.0 * M_PI * k / around;
          const double rough = 1.0 + between(-0.05, 0.05) * size;
          points.push_back(rough * Vector3d(x * std::sin(a) * std::cos(b),
                                            y * std::sin(a) * std::sin(b),
                                            z * (std::cos(a) - 0.7)));
        }
      }
      for (int i = 0; i < down; ++i) {
        for (int k = 0; k < around; ++k) {
          const int a = i * around + k, b = i * around + (k + 1) % around;
          for (int corner : {a, a + around, b + around, a, b + around, b})
            corners.push_back(corner);
        }
      }
      for (size_t i = 0; i < corners.size(); i += 3) {
        AddSolid(MakeTriangle(points[corners[i]], points[corners[i + 1]],
                              points[corners[i + 2]]));
      }
      obstacles_.Place("Rock", obstacles_.AddMesh(points, corners),
                       Eigen::Affine3d::Identity());

      const double length = between(0.1, 0.3), width = between(0.1, 0.3);
      const double height = between(0.04, 0.12);
      SetVehicle({length, width, height}, 1.5);
      // It overlaps the surface somewhere by at most 4.5 cm
      const double a = between(0.2, 1.5), b = between(-3, 3);
      const double yaw = between(-3, 3);
      const Vector3d out(std::sin(a) * std::cos(b), std::sin(a) * std::sin(b),
                         -std::cos(a));
      Vector3d place = out.cwiseProduct(Vector3d(x, y, z));
      place.z() -= 0.7 * z;
      do {
        place += 0.01 * out;
        Start(place, Vector3d::Zero(), 0, 0, yaw);
      } while (Room() <= 0.0);
      place -= between(0.002, 0.045) * out;
      Start(place, Vector3d::Zero(), 0, 0, yaw);
      if (Place().z() > -height) continue;
      ++count;
      EXPECT_LT(Hurry(2.0), 1.0) << "Should be faster than in reality";
      EXPECT_GT(Room(), 0.0);
    }
  }
  EXPECT_GT(count, 60);
}

// Somebody put it a little into the side of a hill
TEST_F(CollisionStepperTest, IsLiftedOutOfATerrain) {
  int still_inside = 0;
  for (double cell : {1.0, 0.3, 0.1}) {
    for (double slope : {0.2, 0.7, 1.5}) {
      for (int seed : Seeds(5, {108, 117, 386})) {
        SCOPED_TRACE(testing::Message()
                     << cell << " m, " << slope << ", " << seed);
        std::mt19937 random(seed);
        const auto between = [&](double low, double high) {
          return low + (high - low) * (random() / 4294967296.0);
        };
        obstacles_.Clear();
        solids_.clear();
        const double length = between(1, 3) / (2 * M_PI);
        const double x0 = between(0, 6), y0 = between(0, 6);
        AddHeights(static_cast<int>(8 / cell), cell, [&](double x, double y) {
          return slope * length *
                     (std::sin(x / length + x0) + std::cos(y / length + y0)) +
                 between(-0.05, 0.05) * cell;
        });
        const double half_x = between(0.1, 0.3), half_y = between(0.1, 0.3);
        const double half_z = between(0.04, 0.15);
        SetVehicle({half_x, half_y, half_z}, 1.5);
        const double x = between(-1.5, 1.5), y = between(-1.5, 1.5);
        Ground ground;
        ASSERT_TRUE(obstacles_.FindGround({x, y, -50}, &ground));
        const double top = ground.depth - 50 - half_z;
        Start({x, y, top + between(0.002, 1.8 * half_z)});
        EXPECT_LT(Hurry(2.0), 1.0) << "Should be faster than in reality";
        if (Room() <= 0.0) ++still_inside;
        const Vector3d place = Place();
        ASSERT_TRUE(
            obstacles_.FindGround({place.x(), place.y(), -50}, &ground));
        EXPECT_LT(place.z(), ground.depth - 50);
      }
    }
  }
  EXPECT_LE(still_inside, 1) << "One in 500 needs a little longer";
}

// A pad or the floor of a house stands on the ground, and a drone starts at the
// height of the ground
TEST_F(CollisionStepperTest, TakesOffWhereAPadStandsOnTheGround) {
  for (double pad : {0.02, 0.05, 0.1, 0.2}) {
    for (double half_height : {0.02, 0.04, 0.1}) {
      for (double depth : {0.0, 0.1}) {
        SCOPED_TRACE(pad);
        SCOPED_TRACE(half_height);
        SCOPED_TRACE(depth);
        obstacles_.Clear();
        solids_.clear();
        AddGround();
        AddBox({-1, -1, -pad}, {1, 1, 0});
        SetVehicle({0.1, 0.1, half_height}, 1.0);
        Start({0, 0, depth});
        Hurry(1.0);
        EXPECT_LT(Place().z(), -half_height) << "The ground should lift it";
        Hurry(1.0, {0, 0, -2 * kGravity});
        EXPECT_LT(Place().z(), -3.0);
      }
    }
  }
}

// Something jumps beside it and pushes it against the edge of a pillar
TEST_F(CollisionStepperTest, IsNotPushedIntoTheEdgeOfAMesh) {
  const std::vector<Vector3d> corners = {
      {0, 0, -3}, {0.2, -0.2, -3}, {0.4, 0, -3}, {0.2, 0.2, -3},
      {0, 0, 3},  {0.2, -0.2, 3},  {0.4, 0, 3},  {0.2, 0.2, 3}};
  std::vector<int> triangles;
  for (int i = 0; i < 4; ++i) {
    const int k = (i + 1) % 4;
    for (int corner : {i, k, k + 4, i, k + 4, i + 4})
      triangles.push_back(corner);
  }
  obstacles_.Place("Pillar", obstacles_.AddMesh(corners, triangles),
                   Eigen::Affine3d::Identity());
  AddSolid(MakeConvexShape(corners));
  for (double beside : {-0.1, 0.0, 0.07}) {
    SCOPED_TRACE(beside);
    Start({-0.254, beside, 0});
    stepper_.Forget();
    Fly(0.1, {0, 0, -kGravity});
    const int car =
        obstacles_.Add("Car", BoxCorners({-3, -1, -1}, {-0.464, 1, 1}));
    Fly(1.0, {0, 0, -kGravity});
    ExpectNothingWasEntered();
    obstacles_.Remove(car);
  }
}

// It is a little in the floor. The edges of that mesh do not hold it then, but
// its walls do.
TEST_F(CollisionStepperTest, StopsAtAWallOfTheMeshThatItIsIn) {
  const std::vector<Vector3d> corners = {{-2, -2, 0}, {0, -2, 0},  {0, 2, 0},
                                         {-2, 2, 0},  {0, -2, -2}, {0, 2, -2}};
  obstacles_.Place(
      "Room", obstacles_.AddMesh(corners, {0, 1, 2, 0, 2, 3, 1, 4, 5, 1, 5, 2}),
      Eigen::Affine3d::Identity());
  for (double speed : {0.2, 1.0}) {
    for (double depth : {0.01, 0.03}) {
      SCOPED_TRACE(testing::Message() << speed << " m/s, " << depth << " m");
      Start({-0.255, 0.1, -0.1 + depth}, {speed, 0, 0});
      stepper_.Forget();
      for (int i = 0; i < 100; ++i) {
        Step({3, 0, 0});
        ASSERT_LT(BoxAroundIt().max().x(), 0.0) << i;
      }
    }
  }
}

// A pad jumps under one side of a drone that falls and turns
TEST_F(CollisionStepperTest, StaysOverTheGroundBesideAPadThatLiftsIt) {
  AddHeights(41, 0.1, [](double, double) { return 0.0; });
  std::mt19937 random(1);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  for (int i = 0; i < 50; ++i) {
    SCOPED_TRACE(i);
    const double height = 0.16 + 0.14 * any(), over = 0.235 + 0.215 * any();
    const double vx = 3 * any(), vz = 2.5 + 2.5 * any();
    const double roll = 5 * any(), pitch = 20 * any();
    Start({-0.25 + over, 0, -0.09 - height}, {vx, 0, vz}, 0, 0, 0,
          {roll, pitch, 0});
    stepper_.Forget();
    const int pad =
        obstacles_.Add("Pad", BoxCorners({0, -1, -height}, {1, 1, 0.1}));
    Fly(0.5);
    ExpectNothingWasEntered();
    obstacles_.Remove(pad);
  }
}

// The deeper it is in one thing, the less another one would count
TEST_F(CollisionStepperTest, GetsOutOfAWallWhileItIsDeepInTheGround) {
  AddGround();
  AddBox({0, -5, -5}, {1, 5, 1});
  Start({-0.21, 0, 0.7});
  Hurry(0.15);
  EXPECT_LT(Place().x(), -0.25);
  EXPECT_GT(Place().z(), 0.5);
}

// It hovers, so nothing has pushed it before a car or a person moves into it
TEST_F(CollisionStepperTest, IsMovedByWhatMovesIntoIt) {
  const int car = AddBox({-1, -1, -1}, {0, 1, 1});
  const int person = Add({{-0.3, 0, -1}, {-0.3, 0, 1}}, 0.3);
  const ConvexShape box = shape_, ball = MakeConvexShape({{0, 0, 0}}, 0.25);
  for (const ConvexShape& shape : {box, ball}) {
    stepper_.SetShape(shape);
    for (int moved : {car, person}) {
      const auto put = [&](double front) {
        const Eigen::Translation3d far(0, 50, 0), place(front, 0, 0);
        for (int obstacle : {car, person}) {
          ASSERT_TRUE(obstacles_.Move(
              obstacle, Eigen::Affine3d(obstacle == moved ? place : far)));
        }
      };
      for (double speed : {0.05, 0.3, 0.9}) {
        SCOPED_TRACE(testing::Message()
                     << (shape.radius > 0.0 ? "ball, " : "box, ")
                     << (moved == car ? "car, " : "person, ") << speed);
        put(0.0);
        Start({0.26, 0, 0});
        double front = 0.0;
        bool was_touched = false;
        for (int i = 0; i < std::lround(0.3 / speed / step_sec_); ++i) {
          front += speed * step_sec_;
          put(front);
          Step({0, 0, -kGravity});
          was_touched = was_touched || !stepper_.GetTouches().empty();
          ASSERT_GT(Place().x() - 0.25, front - 0.03) << i;
        }
        EXPECT_TRUE(was_touched);
        EXPECT_NEAR(Speed().norm(), 0.0, 1e-3);
      }
    }
  }
}

// Unity moves its things once per picture, so they jump
TEST_F(CollisionStepperTest, IsMovedByWhatJumps) {
  const int door = AddBox({-0.1, -1, -1}, {0, 1, 1});
  for (double yaw : {0.0, 0.2, 0.5, 0.785}) {
    SCOPED_TRACE(yaw);
    constexpr double kSpeed = 0.6;  // m/s
    Start({0.4, 0, 0}, Vector3d::Zero(), 0, 0, yaw);
    double front = 0.0;
    for (int i = 0; i < std::lround(2.0 / kSpeed / step_sec_); ++i) {
      if (i % 6 == 0) front = i * kSpeed * step_sec_;
      ASSERT_TRUE(obstacles_.Move(
          door, Eigen::Affine3d(Eigen::Translation3d(front, 0, 0))));
      Step({0, 0, -kGravity});
      ASSERT_GT(Place().x(), front + 0.2) << i;
    }
  }
}

// What pushes it may reach through the wall. But that is no way out for it,
// however small the triangles of the wall are.
TEST_F(CollisionStepperTest, IsNotPushedOutOfARoomOfTriangles) {
  int count_out = 0;
  for (int seed : Seeds(5, {63, 97, 187, 379, 414})) {
    std::mt19937 random(seed);
    const auto get = [&](double low, double high) {
      return low + (high - low) * (random() / 4294967296.0);
    };
    obstacles_.Clear();
    solids_.clear();
    for (int axis = 0; axis < 3; ++axis) {
      for (double side : {-0.75, 0.75}) {
        AddField(12, [&](int i, int k) {
          Vector3d place;
          place[axis] = side;
          place[(axis + 1) % 3] = -0.75 + 0.125 * i;
          place[(axis + 2) % 3] = -0.75 + 0.125 * k;
          return place;
        });
      }
    }
    const Vector3d half(get(0.05, 0.25), get(0.05, 0.25), get(0.05, 0.25));
    const int thing = AddBox(-half, half);
    const Vector3d way =
        Vector3d(get(-1, 1), get(-1, 1), get(-1, 1)).normalized();
    const Vector3d axis =
        Vector3d(get(-1, 1), get(-1, 1), get(-1, 1)).normalized();
    const double angle = get(0, 3);
    const Vector3d aside(get(-0.2, 0.2), get(-0.2, 0.2), get(-0.2, 0.2));
    Start(Vector3d::Zero(), Vector3d::Zero(), 0, 0, get(-3, 3));
    for (double place = -1.2; place < 1.2; place += 0.3 * step_sec_) {
      ASSERT_TRUE(
          obstacles_.Move(thing, Eigen::Translation3d(aside + place * way) *
                                     Eigen::AngleAxisd(angle, axis)));
      Step(Vector3d(0, 0, -kGravity) - 2.0 * Speed());
    }
    if (Place().cwiseAbs().maxCoeff() > 0.75) ++count_out;
  }
  EXPECT_EQ(count_out, 0);
}

// There is less and less room for it. It gets into the car at last, but never
// through the wall, and when the car is gone it can fly away.
TEST_F(CollisionStepperTest, IsSqueezedAgainstAWallByACar) {
  for (double speed : {0.3, 2.0}) {
    for (double yaw : {0.0, 0.4}) {
      for (bool is_solid : {true, false}) {
        SCOPED_TRACE(testing::Message() << speed << " m/s, " << yaw);
        obstacles_.Clear();
        solids_.clear();
        AddGround();
        if (is_solid) {
          AddBox({0.4, -5, -5}, {1, 5, 0});
        } else {
          AddField(40, [&](int i, int k) {
            return Vector3d(0.4, 0.1 * (i - 20), 0.1 - 0.1 * k);
          });
        }
        const int car = AddBox({-3, -1, -1}, {-1, 1, -0.02});
        Start({0, 0, -0.102}, Vector3d::Zero(), 0, 0, yaw);
        double farthest = -1.0, fastest = 0.0;
        const auto drive = [&](double from, double to) {
          const int steps =
              std::lround(std::abs(to - from) / speed / step_sec_);
          for (int i = 1; i <= steps; ++i) {
            const double front = from + (to - from) * i / steps;
            ASSERT_TRUE(obstacles_.Move(
                car, Eigen::Affine3d(Eigen::Translation3d(front + 1, 0, 0))));
            Step({0, 0, 0});
            farthest = std::max(farthest, BoxAroundIt().max().x());
            fastest = std::max(fastest, Speed().norm());
          }
        };
        drive(-1.0, 0.2);
        EXPECT_LT(farthest, 0.4005);
        EXPECT_LT(fastest, 0.5);
        EXPECT_LT(Hurry(1.0), 0.5);
        drive(0.2, -1.0);
        Hurry(1.0, {0, 0, -2 * kGravity});
        EXPECT_LT(Place().z(), -2.0);
        EXPECT_LT(farthest, 0.4005);
      }
    }
  }
}

// It would take forever to find what stops it. Its numbers can explode before
// the step or in it.
TEST_F(CollisionStepperTest, LetsAVehicleGoWhoseNumbersHaveExploded) {
  AddGround();
  const double nothing = std::numeric_limits<double>::quiet_NaN();
  for (const Vector3d& speed :
       {Vector3d(0, 0, 0), Vector3d(0, 0, 2e5), Vector3d(nothing, 0, 0)}) {
    for (const Vector3d& spin :
         {Vector3d(0, 0, 0), Vector3d(2e5, 0, 0), Vector3d(0, nothing, 0)}) {
      if (speed.isZero() && spin.isZero()) continue;
      SCOPED_TRACE(speed.transpose());
      SCOPED_TRACE(spin.transpose());
      Start({0, 0, -0.11}, speed, 0, 0, 0, spin);
      const Twist exploded = now_.twist;
      for (int when = 0; when < 3; ++when) {
        SCOPED_TRACE(when);
        Kinematics next = now_;
        next.pose.position.z() = 0.1f;
        next.twist = when == 0 ? Twist::Zero() : exploded;
        now_.twist = when == 1 ? Twist::Zero() : exploded;
        EXPECT_FALSE(stepper_.Step(obstacles_, body_, now_, 0.003, &next));
        EXPECT_EQ(next.pose.position.z(), 0.1f);
      }
    }
  }
}

// On edges and corners too. Many grounds were tried, and these are those on
// which something kept it moving for ever.
TEST_F(CollisionStepperTest, ComesToRestOnRoughGround) {
  const std::vector<Vector3d> body =
      BoxCorners({-0.25, -0.25, -0.05}, {0.25, 0.25, 0.05});
  for (int seed : {121, 256, 687, 800, 835}) {
    for (bool is_mesh : {true, false}) {
      SCOPED_TRACE(seed);
      SCOPED_TRACE(is_mesh ? "mesh" : "height field");
      std::mt19937 random(seed);
      const auto between = [&](double low, double high) {
        return low + (high - low) * random() / 4294967296.0;
      };
      step_sec_ = seed % 3 == 0 ? 0.003 : 0.001;
      std::vector<Vector3d> points = body;
      const double leg = between(0.05, 0.25);
      for (double x : {-leg, leg})
        for (double y : {-leg, leg}) points.emplace_back(x, y, 0.15);
      shape_ = MakeConvexShape(points);
      stepper_.SetShape(shape_);
      obstacles_.Clear();
      const double cell = between(0.05, 0.3), rough = between(0.02, 0.1);
      if (is_mesh) {
        AddField(30, [&](int i, int k) {
          return Vector3d(cell * (i - 15), cell * (k - 15), between(0, rough));
        });
      } else {
        AddHeights(31, cell, [&](double, double) { return between(0, rough); });
      }
      Start({0, 0, 0});  // in the ground, but that is long ago when it lands
      Step(Vector3d::Zero());
      const double speed_x = between(-0.5, 0.5), speed_y = between(-0.5, 0.5);
      const double roll = between(-0.3, 0.3), pitch = between(-0.3, 0.3);
      Start({0, 0, -0.4}, {speed_x, speed_y, 0}, roll, pitch, between(0, 6));
      // One that is almost balanced on two corners may rock for some seconds
      Hurry(12.0);
      EXPECT_TRUE(StandsStill());
    }
  }
}

// A position has only seven digits. So six kilometers from the origin it can
// only change by half a millimeter, and that is more than what is left of a
// skin.
TEST_F(CollisionStepperTest, KeepsMovingOverEdgesFarAway) {
  const Vector3d there(4200, std::sqrt(6000.0 * 6000.0 - 4200.0 * 4200.0), 0);
  step_sec_ = 0.003;
  for (int seed : {1, 454}) {
    SCOPED_TRACE(seed);
    std::mt19937 random(seed);
    const auto between = [&](double low, double high) {
      return low + (high - low) * random() / 4294967296.0;
    };
    obstacles_.Clear();
    solids_.clear();
    const double cell = between(0.1, 0.5), rough = between(0.005, 0.1);
    for (int i = -12; i < 12; ++i) {
      for (int k = -12; k < 12; ++k) {
        AddBox(there + Vector3d(cell * i, cell * k, between(0, rough)),
               there + Vector3d(cell * (i + 1), cell * (k + 1), 1));
      }
    }
    const double speed_x = between(-2, 2), speed_y = between(-2, 2);
    const double roll = between(-1, 1), pitch = between(-1, 1);
    Start(there - Vector3d(0, 0, 0.5), {speed_x, speed_y, 0}, roll, pitch,
          between(0, 6));
    int steps_at_one_place = 0;
    for (int i = 0; i < 1333; ++i) {
      const Pose before = now_.pose;
      Step(Vector3d::Zero());
      const bool moves =
          now_.pose.position != before.position ||
          now_.pose.orientation.coeffs() != before.orientation.coeffs();
      if (moves || Speed().norm() < 0.05) steps_at_one_place = 0;
      ASSERT_LT(steps_at_one_place++, 30) << "at " << i * step_sec_ << " s";
    }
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
TEST_F(CollisionStepperTest, NeverGetsThroughHeights) {
  const auto hills = [](double x, double y) {
    return 0.8 * std::sin(1.3 * x) * std::cos(1.7 * y) + 0.3 * std::sin(5 * y);
  };
  AddHeights(81, 0.25, hills);
  std::mt19937 random{1};
  std::uniform_real_distribution<double> number(-1.0, 1.0);
  const auto vector = [&]() -> Vector3d {
    const double x = number(random), y = number(random);
    return Vector3d(x, y, number(random));
  };
  int hits = 0;
  for (int i = 0; i < 60; ++i) {
    SCOPED_TRACE(i);
    const double speed = i % 3 == 0 ? 3.0 : i % 3 == 1 ? 10.0 : 30.0;
    Start(vector() - Vector3d(0, 0, 2.6),
          speed * (vector() + Vector3d(0, 0, 1.5)).normalized(),
          3 * number(random), number(random), 3 * number(random),
          10 * vector());
    const Vector3d velocity = Speed();
    Fly(4.0 / speed, {0, 0, -kGravity});
    ExpectNoEnergyWasAdded();
    hits += (Speed() - velocity).norm() > 0.05 * speed;
    Fly(0.5, 10 * vector());
    ExpectNothingWasEntered();
    if (Place().head<2>().cwiseAbs().maxCoeff() < 9.0)
      EXPECT_LT(Place().z(), hills(Place().x(), Place().y()));
  }
  EXPECT_GT(hits, 40);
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

// The world moves its things whenever it draws, so at other steps in every run
TEST_F(CollisionStepperTest, IsNotChangedByWhatMovesElsewhere) {
  std::uniform_real_distribution<double> number(-1.0, 1.0);
  for (int run = 0; run < 15; ++run) {
    std::mt19937 random(run);
    const auto vector = [&]() -> Vector3d {
      const double x = number(random), y = number(random);
      return Vector3d(x, y, number(random));
    };
    obstacles_.Clear();
    solids_.clear();
    if (run % 3 == 0) AddGround();
    if (run % 3 == 1) {  // a plate that leans
      Eigen::Affine3d place = Eigen::Affine3d::Identity();
      place.rotate(Eigen::AngleAxisd(0.1, Vector3d(1, 1, 0).normalized()));
      obstacles_.Add("Plate", BoxCorners({-500, -500, 0}, {500, 500, 10}), 0.0,
                     place);
    }
    if (run % 3 == 2) {  // hills of large triangles
      AddField(8, [&](int i, int k) -> Vector3d {
        return Vector3d(80 * i - 300, 80 * k - 310, 8 * number(random));
      });
    }
    for (int i = 0; i < 60; ++i) {
      const Vector3d center = 3 * vector().cwiseProduct(Vector3d(1, 1, 0.3));
      std::vector<Vector3d> points;
      for (int k = 0; k < 6; ++k) points.push_back(center + 0.5 * vector());
      Add(points, 0.0);
    }
    const int bird = obstacles_.Add("Bird", {{0, 0, 0}}, 0.1);

    Kinematics undisturbed;
    for (int steps_between : {0, 1, 7, 50}) {
      SCOPED_TRACE(testing::Message() << "run " << run << ", something moves "
                                      << "every " << steps_between << " steps");
      SetVehicle({0.25, 0.25, 0.1}, 1.5);
      Eigen::Affine3d place = Eigen::Affine3d::Identity();
      place.translation() << 500, 0, -50;
      ASSERT_TRUE(obstacles_.Move(bird, place));
      Start({0, 0, -5}, {1, 0.5, 0}, 0.3, 0.2, 0.1, {3, 2, 1});
      for (int i = 0; i < 1500; ++i) {
        if (steps_between > 0 && i % steps_between == 0) {
          // Sometimes it is close, but it touches nothing
          place.translation() =
              i % 2 == 0 ? Place() - Vector3d(0, 0, 0.6) : Vector3d(500, i, 0);
          ASSERT_TRUE(obstacles_.Move(bird, place));
        }
        Step({3 * std::sin(0.01 * i), 3 * std::cos(0.013 * i), 0});
      }
      if (steps_between == 0) undisturbed = now_;
      EXPECT_EQ(now_.pose.position, undisturbed.pose.position);
      EXPECT_EQ(now_.twist.linear, undisturbed.twist.linear);
      EXPECT_EQ(now_.twist.angular, undisturbed.twist.angular);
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

// It fits in nowhere, so it stays in the middle. The walls push it so unequally
// that it always turns a little, by much less than anybody can measure.
TEST_F(CollisionStepperTest, StandsStillInAGapThatIsTooNarrow) {
  body_.SetInertia(Vector3(0.03625f, 0.03625f, 0.0625f).asDiagonal());
  for (int seed = 0; seed < 16; ++seed) {
    SCOPED_TRACE(seed);
    std::mt19937 random(seed);
    const auto any = [&] { return random() / 4294967296.0; };
    const double right = 0.25 - 0.001 * (0.2 + 0.8 * any());
    const double left = -0.25 + 0.001 * (0.2 + 0.8 * any());
    obstacles_.Clear();
    solids_.clear();
    AddBox({-2e3, -2e3, 0}, {2e3, 2e3, 10});
    AddBox({right, -5, -5}, {right + 1, 5, 0});
    AddBox({left - 1, -5, -5}, {left, 5, 0});
    Start({0, 0, -0.5});
    Hurry(2.0);
    EXPECT_TRUE(StandsStill());
    EXPECT_NEAR(Place().x(), 0.5 * (left + right), 3e-4);
    EXPECT_NEAR(Place().z(), -0.101, 0.001);
  }
}

// The plate is smaller than the vehicle and not level. Only one of its corners
// is as high as the bottom of the vehicle when that comes down.
TEST_F(CollisionStepperTest, SettlesOnASlantedPlate) {
  const Vector3d a(-0.15, -0.12, 0.0), b(0.17, -0.1, 0.004),
      c(0.01, 0.18, 0.006);
  obstacles_.Place("Plate", obstacles_.AddMesh({a, b, c}, {0, 1, 2}),
                   Eigen::Affine3d::Identity());
  Start({0, 0, -0.12});
  Hurry(3.0);
  EXPECT_TRUE(StandsStill());
  const Vector3d up = (c - a).cross(b - a).normalized();
  const Vector3d own_up =
      now_.pose.orientation.cast<double>() * Vector3d(0, 0, -1);
  EXPECT_LT((own_up - up).norm(), 0.003);
}

// It is thrown up at one end. How far the rail goes on beside it is no matter.
TEST_F(CollisionStepperTest, DoesNotCareHowLongARailIs) {
  std::vector<Vector3d> speeds, spins;
  for (double length : {0.5, 100.0}) {
    obstacles_.Clear();
    solids_.clear();
    Add({{0, -0.5 * length, 0.05}, {0, 0.5 * length, 0.05}}, 0.05);
    Start({0, 0, -0.101}, {0, 0, 0}, 0, 0, 0, {3.0, 0, 0});
    Hurry(0.02);
    speeds.push_back(Speed());
    spins.push_back(now_.twist.angular.cast<double>());
  }
  EXPECT_LT((speeds[1] - speeds[0]).norm(), 1e-3);
  EXPECT_LT((spins[1] - spins[0]).norm(), 1e-3);
  EXPECT_GT(spins[1].x(), 0.3);
}

TEST_F(CollisionStepperTest, LandsWithoutInertia) {
  AddGround();
  body_.SetInertia(Matrix3x3::Zero());
  Start({0, 0, -1}, {1, 0, 0}, 0.3);
  Fly(3.0);
  EXPECT_TRUE(StandsStill());
  EXPECT_LT(std::abs(Room()), 0.002);
}

TEST_F(CollisionStepperTest, RollsLikeABall) {
  AddGround();
  shape_ = MakeConvexShape({{0, 0, 0}}, 0.2);
  stepper_.SetShape(shape_);
  body_.SetInertia(Matrix3x3::Identity() * 0.4f * body_.GetMass() * 0.04f);
  for (double step_sec : {0.003, 0.02}) {
    step_sec_ = step_sec;
    Start({0, 0, -0.201});
    Hurry(1.2, {1.0, 0, 0});
    // A solid ball needs 2/7 of the push to turn. The first step has only half
    // of the push, because it starts from rest.
    EXPECT_NEAR(Speed().x(), (1.2 - 0.5 * step_sec) * 5.0 / 7.0, 0.001);
    EXPECT_NEAR(now_.twist.angular.norm(), Speed().x() / 0.2, 0.02);
  }
}

// Within one step it turns so far that its corners go anywhere
TEST_F(CollisionStepperTest, KnowsWhereItIsHoweverFastItSpins) {
  AddGround();
  SetVehicle({1.0, 0.02, 0.02}, 1.0);
  for (double spin : {300.0, 3000.0, 30000.0}) {
    for (double step_sec : {0.003, 0.02}) {
      SCOPED_TRACE(testing::Message() << spin << " rad/s, " << step_sec);
      step_sec_ = step_sec;
      Start({0, 0, -0.8}, {0, 0, 1}, 0.1, 0.5, 0, spin * Vector3d(0.1, 1, 0.3));
      Hurry(1.0);
      ASSERT_TRUE(now_.pose.position.allFinite());
      ASSERT_TRUE(now_.pose.orientation.coeffs().allFinite());
      EXPECT_GT(Room(), 1e-5);
      EXPECT_LE(Energy() - body_.GetMass() * kGravity * (Place().z() + 0.8),
                1.001 * start_energy_);
    }
  }
}

// Its ends go around several times in a step. At the end of a step they may be
// far away from the ground, but they were there.
TEST_F(CollisionStepperTest, HitsTheGroundWithEndsThatNobodySees) {
  AddGround();
  SetVehicle({1.0, 0.02, 0.02}, 1.0);
  for (double spin : {500.0, 1500.0, 3000.0}) {
    for (double start : {0.0, 0.4, 0.8, 1.2}) {
      SCOPED_TRACE(testing::Message() << spin << " rad/s from " << start);
      Start({0, 0, -1.2}, {0, 0, 1}, 0, start, 0, {0, spin, 0});
      double height = 0.0;
      do {
        height = -Place().z();
        Step(Vector3d::Zero());
      } while (!is_hit_ && Place().z() < 0.0);
      EXPECT_NEAR(height, 1.0, 0.05);
    }
  }
}

// Its skin is 2 mm thick there, and a gap of 1 mm more counts as none
// It moves with the speed from before, but stands at the end of the step
TEST_F(CollisionStepperTest, HitsWhatIsThereWhileItBrakes) {
  AddBox({0, -3, -3}, {1, 3, 3});
  step_sec_ = 0.02;
  Start({-0.35, 0, 0}, {6, 0, 0});
  Step({-600, 0, -kGravity});
  EXPECT_LT(Place().x(), -0.25);
}

TEST_F(CollisionStepperTest, FeelsAWallThatIsNearFarAway) {
  step_sec_ = 0.001;
  AddBox({10000.2525, -5, -5}, {10001, 5, 5});
  Start({10000, 0, 0});
  Step({0.1, 0, -kGravity});
  EXPECT_EQ(stepper_.GetTouches().size(), 1u);
}

// A position has only few digits there, 4 mm at 50 km
TEST_F(CollisionStepperTest, DoesNotHangFarFromTheOrigin) {
  for (double distance : {20e3, 50e3}) {
    obstacles_.Clear();
    solids_.clear();
    AddBox({distance - 1e3, -1e3, 0}, {distance + 1e3, 1e3, 10});
    for (int seed = 0; seed < 12; ++seed) {
      SCOPED_TRACE(testing::Message() << distance << " m, seed " << seed);
      std::mt19937 random(seed);
      const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
      const Vector3d speed(3 * any(), 3 * any(), 2.0);
      const double roll = 3 * any(), pitch = any();
      Start({distance, 0, -1.0}, speed, roll, pitch, 0,
            {5 * any(), 5 * any(), 5 * any()});
      Hurry(8.0);
      EXPECT_LT(Speed().norm(), 0.01);
      EXPECT_LT(Tilt(), 1e-3) << "Should lie on one of its sides";
      const double height = Place().z();
      Hurry(1.0, {0, 0, -1.5 * kGravity});
      EXPECT_LT(Place().z(), height - 1.0);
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
