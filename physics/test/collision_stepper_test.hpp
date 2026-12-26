// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_TEST_COLLISION_STEPPER_TEST_HPP_
#define PHYSICS_TEST_COLLISION_STEPPER_TEST_HPP_

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <ctime>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <string>
#include <vector>

#include "collision_stepper.hpp"
#include "contact_finder.hpp"
#include "gtest/gtest.h"

namespace microsoft {
namespace projectairsim {

using Eigen::Vector3d;

constexpr double kGravity = 9.81;

inline std::vector<Vector3d> BoxCorners(const Vector3d& low,
                                        const Vector3d& high) {
  std::vector<Vector3d> corners;
  for (double x : {low.x(), high.x()})
    for (double y : {low.y(), high.y()})
      for (double z : {low.z(), high.z()}) corners.emplace_back(x, y, z);
  return corners;
}

// The first ones, and those for which simpler rules have failed
inline std::vector<int> Seeds(int count,
                              const std::vector<int>& difficult = {}) {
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

  // A solid whose place is known at every time since the start
  using Way = std::function<Eigen::Affine3d(double)>;
  int AddMover(const std::vector<Vector3d>& points, const Way& way) {
    const ConvexShape shape = MakeConvexShape(points);
    const int number = obstacles_.AddMoving("Mover", {shape});
    movers_.push_back({number, shape, way});
    return number;
  }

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
    time_ = 0.0;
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
    for (const Mover& mover : movers_) {
      obstacles_.SetMotion(mover.number, mover.way(time_),
                           mover.way(time_ + step_sec_));
    }
    is_hit_ = stepper_.Step(obstacles_, body_, now_, step_sec_, &next);
    now_ = next;
    time_ += step_sec_;
  }

  // How a spin turns its own axis, as an acceleration
  Vector3d TurnsItself(const Vector3d& spin) const {
    const Eigen::Matrix3d inertia = body_.GetInertia().cast<double>();
    return -body_.GetInertiaInv().cast<double>() * spin.cross(inertia * spin);
  }

  // Between the vehicle and the nearest obstacle, 0 if it is in one. Very large
  // if nothing is near.
  double Room() { return Rooms()[0]; }

  // The same for all that are near, the nearest first. There are always two.
  std::vector<double> Rooms() {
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
    std::vector<double> rooms = {1e9, 1e9};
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
      rooms.push_back(
          is_apart ? separation.gap - solid.shape.radius - shape_.radius : 0.0);
    }
    for (const Mover& mover : movers_) {
      const Eigen::Affine3d place = mover.way(time_);
      ConvexShape shape;
      MoveShape(mover.shape, place.linear(), place.translation(), &shape);
      Separation separation;
      const bool is_apart =
          FindSeparation(placed, shape, Vector3d::UnitZ(), &separation);
      rooms.push_back(is_apart ? separation.gap - shape_.radius : 0.0);
    }
    std::sort(rooms.begin(), rooms.end());
    return rooms;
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
  struct Mover {
    int number;
    ConvexShape shape;
    Way way;
  };
  std::vector<Mover> movers_;
  double time_ = 0.0;  // since the start
  Kinematics now_;
  Kinematics free_;                   // the last step without obstacles
  Vector3d turn_ = Vector3d::Zero();  // by the motors, as an acceleration
  bool is_hit_ = false;
  double start_energy_ = 0.0;
  double work_ = 0.0;       // of the motors and gravity
  double most_gain_ = 0.0;  // of other energy, in a step or since the start
  double most_speed_ = 0.0;
  double least_room_ = 0.0;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_TEST_COLLISION_STEPPER_TEST_HPP_
