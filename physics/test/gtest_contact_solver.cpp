// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <ctime>
#include <limits>
#include <random>
#include <vector>

#include "contact_solver.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

using Matrix3 = Eigen::Matrix3d;
using Rotation = Eigen::Quaterniond;
using Vector = Eigen::Vector3d;

// A body that flies freely or meets a flat obstacle with its corners
class ContactSolver : public ::testing::Test {
 protected:
  void SetUp() override { SetBody(1.2, {0.012, 0.021, 0.034}); }

  void SetBody(double mass, const Vector& inertia) {
    mass_ = mass;
    inertia_ = inertia.asDiagonal();
  }

  // Half of the length, width and height of the body
  void SetSize(const Vector& half) {
    corners_.clear();
    for (double x : {-1.0, 1.0})
      for (double y : {-1.0, 1.0})
        for (double z : {-1.0, 1.0})
          corners_.push_back(half.cwiseProduct(Vector(x, y, z)));
  }

  void Place(const Vector& position, const Rotation& attitude,
             const Vector& speed, const Vector& turning) {
    state_ = projectairsim::Kinematics();
    state_.pose.position = position.cast<float>();
    state_.pose.orientation = attitude.cast<float>();
    state_.twist.linear = speed.cast<float>();
    state_.twist.angular = turning.cast<float>();
  }

  // The step without obstacles, with a force in the directions of the world
  projectairsim::Kinematics Free(const Vector& force) const {
    const float half = 0.5f * static_cast<float>(kStep);
    auto next = state_;
    next.contact_accels.linear.setZero();
    next.accels.linear = (force / mass_).cast<float>();
    next.twist.linear += half * (state_.accels.linear + next.accels.linear);
    next.pose.position += static_cast<float>(kStep) *
                          (state_.twist.linear + half * state_.accels.linear);
    const Vector turn = Turning(state_) * kStep;
    if (turn.norm() > 0) {
      next.pose.orientation =
          (Rotation(Eigen::AngleAxisd(turn.norm(), turn.normalized())) *
           Attitude(state_))
              .normalized()
              .cast<float>();
    }
    return next;
  }

  bool Solve(std::vector<projectairsim::Contact>* contacts,
             projectairsim::Kinematics* next) {
    return projectairsim::SolveContacts(state_, static_cast<float>(1 / mass_),
                                        inertia_.inverse().cast<float>(),
                                        surface_, kStep, contacts, next);
  }

  // The corners that are closer to the obstacle than 5 cm
  std::vector<projectairsim::Contact> Corners() const {
    std::vector<projectairsim::Contact> contacts;
    for (const auto& corner : corners_) {
      projectairsim::Contact contact;
      contact.arm = Attitude(state_) * corner;
      contact.normal = normal_;
      contact.gap = normal_.dot(Position(state_) + contact.arm - ground_);
      contact.velocity = ground_speed_;
      if (contact.gap < 0.05) contacts.push_back(contact);
    }
    return contacts;
  }

  double Gap() const {
    double gap = 1e9;
    for (const auto& corner : corners_)
      gap = std::min(gap, normal_.dot(Position(state_) - ground_ +
                                      Attitude(state_) * corner));
    return gap;
  }

  void Fly(double seconds, const Vector& force) {
    for (int i = 0; i < std::lround(seconds / kStep); ++i) {
      auto next = Free(force);
      auto contacts = Corners();
      Solve(&contacts, &next);
      const double jump = (Position(next) - Position(state_)).norm() -
                          Speed(next).norm() * kStep;
      state_ = next;
      ground_ += ground_speed_ * kStep;
      longest_jump_ = std::max(longest_jump_, jump);
      deepest_ = std::max(deepest_, -Gap());
    }
  }

  // From -1 to 1, the same on every computer
  double Any() { return 2.0 * random_() / random_.max() - 1.0; }

  Vector AnyDirection() {
    Vector v;
    do {
      const double x = Any(), y = Any(), z = Any();
      v = Vector(x, y, z);
    } while (v.norm() > 1 || v.norm() < 0.1);
    return v.normalized();
  }

  // Any body, in any motion, touches something with some places on one side
  std::vector<projectairsim::Contact> HitAnything(int places) {
    const double a = 0.6 + 0.4 * Any(), b = 0.6 + 0.4 * Any();
    SetBody(std::pow(10.0, Any()), {a, b, 0.3 * (a + b) + 0.3});
    const Vector place = AnyDirection(), axis = AnyDirection();
    const Vector speed = 5 * AnyDirection(), turning = 5 * AnyDirection();
    Place(place, Rotation(Eigen::AngleAxisd(3 * Any(), axis)), speed, turning);
    std::vector<projectairsim::Contact> contacts(places);
    const Vector side = AnyDirection();
    for (auto& contact : contacts) {
      contact.arm = AnyDirection();
      contact.normal = (side + 0.5 * AnyDirection()).normalized();
    }
    return contacts;
  }

  static Vector Position(const projectairsim::Kinematics& state) {
    return state.pose.position.cast<double>();
  }
  static Rotation Attitude(const projectairsim::Kinematics& state) {
    return state.pose.orientation.cast<double>().normalized();
  }
  static Vector Speed(const projectairsim::Kinematics& state) {
    return state.twist.linear.cast<double>();
  }
  // In the directions of the world
  static Vector Turning(const projectairsim::Kinematics& state) {
    return Attitude(state) * state.twist.angular.cast<double>();
  }
  // Around the centre of gravity, in the directions of the world
  Vector Spin(const projectairsim::Kinematics& state) const {
    return Attitude(state) * (inertia_ * state.twist.angular.cast<double>());
  }
  double Energy(const projectairsim::Kinematics& state) const {
    const Vector turning = state.twist.angular.cast<double>();
    return 0.5 * mass_ * Speed(state).squaredNorm() +
           0.5 * turning.dot(inertia_ * turning);
  }
  Vector Weight() const { return {0, 0, mass_ * kGravity}; }

  // Of the place `arm` on the body
  static Vector SpeedAt(const projectairsim::Kinematics& state,
                        const Vector& arm) {
    return Speed(state) + Turning(state).cross(arm);
  }

  static constexpr double kStep = 0.003;
  static constexpr double kGravity = 9.81;

  projectairsim::Kinematics state_;
  double mass_ = 0;
  Matrix3 inertia_;
  std::vector<Vector> corners_;
  Vector normal_ = -Vector::UnitZ();  // the ground, at a height of 0
  Vector ground_ = Vector::Zero();    // a place on it
  Vector ground_speed_ = Vector::Zero();
  projectairsim::ContactSurface surface_;
  double longest_jump_ = 0;  // what the speed does not explain in a step
  double deepest_ = -1e9;
  std::mt19937 random_{5};
};

TEST_F(ContactSolver, LeavesAFreeStepAlone) {
  SetSize({0.2, 0.2, 0.05});
  const Rotation level = Rotation::Identity();
  for (double height : {0.055, 0.08, 1.0}) {
    SCOPED_TRACE(height);
    Place({3, 2, -height}, level, {1, 0, 1}, {0.1, 0.2, 0.3});
    auto next = Free(Weight());
    const auto free = next;
    auto contacts = Corners();
    EXPECT_FALSE(Solve(&contacts, &next));
    EXPECT_EQ(next.pose.position, free.pose.position);
    EXPECT_EQ(next.pose.orientation.coeffs(), free.pose.orientation.coeffs());
    EXPECT_EQ(next.twist.linear, free.twist.linear);
    EXPECT_EQ(next.twist.angular, free.twist.angular);
    EXPECT_EQ(next.accels.linear, free.accels.linear);
    EXPECT_EQ(next.contact_accels.linear, projectairsim::Vector3::Zero());
  }

  // Also if it cannot say how a push would turn the body
  inertia_(0, 0) = 0.0;
  auto next = Free(Weight());
  std::vector<projectairsim::Contact> no_contacts;
  EXPECT_FALSE(Solve(&no_contacts, &next));
  EXPECT_TRUE(next.twist.angular.allFinite());
}

// What a hit does to the turning follows from two laws: the push changes the
// momentum, and it has no lever around the place where it acts.
TEST_F(ContactSolver, TurnsABodyThatIsHitOffItsCentre) {
  const Rotation attitude(
      Eigen::AngleAxisd(0.8, Vector(1, 2, -1).normalized()));
  for (float friction : {0.0f, 0.4f, 5.0f}) {
    SCOPED_TRACE(friction);
    surface_.friction = friction;
    Place({0, 0, -1}, attitude, {1, -2, 3}, {2, -1, 4});
    projectairsim::Contact contact;
    contact.arm = Vector(0.2, -0.1, 0.15);
    contact.normal = Vector(0.3, -0.2, -1).normalized();
    std::vector<projectairsim::Contact> contacts = {contact};
    auto next = Free(Vector::Zero());
    const auto free = next;
    ASSERT_LT(SpeedAt(free, contact.arm).dot(contact.normal), -1);
    EXPECT_TRUE(Solve(&contacts, &next));

    const Vector push = contacts[0].impulse;
    EXPECT_LT((mass_ * (Speed(next) - Speed(free)) - push).norm(), 1e-5);
    // The body still has its attitude from the start when it is hit
    const Vector change =
        attitude *
        (inertia_ * (next.twist.angular - free.twist.angular).cast<double>());
    EXPECT_LT((change - contact.arm.cross(push)).norm(), 1e-5);

    const double pressed = push.dot(contact.normal);
    const double rubbed = (push - pressed * contact.normal).norm();
    EXPECT_GT(pressed, 0);
    EXPECT_LE(rubbed, friction * pressed + 1e-6);
    const Vector after =
        Speed(next) +
        (attitude * next.twist.angular.cast<double>()).cross(contact.arm);
    EXPECT_NEAR(after.dot(contact.normal), 0, 1e-5) << "Should stop there";
    if (friction > 1) {
      EXPECT_LT(after.norm(), 1e-5) << "Should not slide";
    } else if (friction > 0) {
      const Vector rub = push - pressed * contact.normal;
      EXPECT_NEAR(rub.normalized().dot(after.normalized()), -1, 1e-5)
          << "Friction should act against the slide";
    }
  }
}

// A body that spins turns its own axis, even without a torque
TEST_F(ContactSolver, TellsHowTheNewSpinTurns) {
  const Vector torque(0.1, -0.2, 0.05);
  const auto accel = [&](const projectairsim::Kinematics& state) -> Vector {
    const Vector spin = state.twist.angular.cast<double>();
    return inertia_.inverse() * (torque - spin.cross(inertia_ * spin));
  };
  Place({0, 0, -1}, Rotation(Eigen::AngleAxisd(0.8, Vector::UnitY())),
        {1, -2, 3}, {2, -1, 4});
  projectairsim::Contact contact;
  contact.arm = Vector(0.2, -0.1, 0.15);
  contact.normal = -Vector::UnitZ();
  std::vector<projectairsim::Contact> contacts = {contact};
  auto next = Free(Vector::Zero());
  next.accels.angular = accel(next).cast<float>();
  const auto free = next;
  ASSERT_TRUE(Solve(&contacts, &next));
  ASSERT_GT((accel(next) - accel(free)).norm(), 5.0);
  EXPECT_LT((next.accels.angular.cast<double>() - accel(next)).norm(), 1e-3);
}

// Without a torque a body keeps its energy and the momentum of its spin. And
// however fast it spins, this has to be fast as well.
TEST_F(ContactSolver, TurnsItsOwnAxes) {
  constexpr double kStep = 0.003;  // s
  const Matrix3 inertia_inv = inertia_.inverse();
  for (double speed : {1.0, 30.0, 1e3, 5e4}) {
    const Vector spin = speed * Vector(0.6, -0.48, 0.64);
    const Vector end =
        spin + projectairsim::GetOwnTurn(inertia_, inertia_inv, spin, kStep);
    EXPECT_NEAR(end.dot(inertia_ * end) / spin.dot(inertia_ * spin), 1.0, 1e-3);
    EXPECT_NEAR((inertia_ * end).norm() / (inertia_ * spin).norm(), 1.0, 1e-3);
    EXPECT_GT((end - spin).norm(), 1e-4 * speed);
  }
  const std::clock_t start = std::clock();
  const double infinity = std::numeric_limits<double>::infinity();
  for (double speed : {1e9, 1e12, 1e300, infinity, std::nan("")}) {
    const Vector turn = projectairsim::GetOwnTurn(
        inertia_, inertia_inv, speed * Vector::UnitX(), kStep);
    EXPECT_EQ(turn, Vector::Zero()) << speed;
  }
  EXPECT_LT(static_cast<double>(std::clock() - start) / CLOCKS_PER_SEC, 0.1);
}

TEST_F(ContactSolver, BouncesOffWhenItIsFast) {
  SetSize({0.2, 0.2, 0.05});
  surface_.restitution = 0.5f;
  for (double speed : {0.1, 2.0}) {
    SCOPED_TRACE(speed);
    Place({0, 0, -0.05}, Rotation::Identity(), {0, 0, speed}, Vector::Zero());
    Fly(kStep, Vector::Zero());
    EXPECT_NEAR(Speed(state_).z(), speed > 1 ? -0.5 * speed : 0.0, 1e-5);
  }
}

// Friction makes the end of a tilted rod press harder. There is not enough
// energy to give all of that back, but it still bounces.
TEST_F(ContactSolver, BouncesAsHighAsItsEnergyAllows) {
  surface_.friction = surface_.restitution = 1.0f;
  Place({0, 0, -0.3}, Rotation::Identity(), {0, 0, 3}, Vector::Zero());
  std::vector<projectairsim::Contact> contacts(1);
  contacts[0].arm = Vector(0.3, 0, 0.3);
  contacts[0].normal = normal_;
  auto next = Free(Vector::Zero());
  ASSERT_TRUE(Solve(&contacts, &next));
  EXPECT_LT(SpeedAt(next, contacts[0].arm).z(), -1);
  EXPECT_LT(Energy(next), 1.00001 * Energy(state_));
}

TEST_F(ContactSolver, DoesNotHoldABodyThatLeaves) {
  SetSize({0.2, 0.2, 0.05});
  surface_.friction = 1.0f;
  surface_.restitution = 0.5f;
  Place({0, 0, -0.03}, Rotation::Identity(), {1, 0, -3}, {0.1, 0, 0});
  auto next = Free(Vector::Zero());
  const auto free = next;
  auto contacts = Corners();
  Solve(&contacts, &next);
  EXPECT_EQ(next.twist.linear, free.twist.linear);
  EXPECT_EQ(next.twist.angular, free.twist.angular);
}

TEST_F(ContactSolver, ComesToRestOnTheGround) {
  SetSize({0.2, 0.25, 0.05});
  surface_.friction = 0.5f;
  surface_.restitution = 0.1f;
  Place({0, 0, -1},
        Rotation(Eigen::AngleAxisd(0.4, Vector(1, 0.5, 0).normalized())),
        {0.5, 0, 0}, {0.3, 0, 1});
  Fly(4.0, Weight());
  EXPECT_LT(deepest_, 0.002);
  EXPECT_NEAR(Gap(), 0, 0.0011);
  const auto rest = state_;
  Fly(3.0, Weight());
  EXPECT_EQ(state_.pose.position, rest.pose.position) << "Should not creep";
  EXPECT_EQ(state_.pose.orientation.coeffs(), rest.pose.orientation.coeffs());
  EXPECT_EQ(state_.twist.linear, projectairsim::Vector3::Zero());
  EXPECT_EQ(state_.twist.angular, projectairsim::Vector3::Zero());
}

TEST_F(ContactSolver, SlidesLikeItsFrictionTells) {
  SetSize({0.2, 0.2, 0.05});
  surface_.friction = 0.5f;
  // On flat ground until friction has stopped it
  Place({0, 0, -0.05}, Rotation::Identity(), {1, 0, 0}, Vector::Zero());
  Fly(1.0, Weight());
  EXPECT_NEAR(Position(state_).x(), 1 / (2 * surface_.friction * kGravity),
              0.003);
  EXPECT_EQ(state_.twist.linear, projectairsim::Vector3::Zero());

  // Down a slope only if that is steep enough: tan(26.6 degrees) is 0.5
  for (double slope : {25.0, 28.0}) {
    SCOPED_TRACE(slope);
    const double angle = slope * M_PI / 180;
    const Rotation tilt(Eigen::AngleAxisd(angle, Vector::UnitY()));
    normal_ = tilt * -Vector::UnitZ();
    Place(tilt * Vector(0, 0, -0.05), tilt, Vector::Zero(), Vector::Zero());
    const Vector start = Position(state_);
    Fly(1.0, Weight());
    const double pull = kGravity * (std::sin(angle) - 0.5 * std::cos(angle));
    EXPECT_NEAR((Position(state_) - start).norm(), std::max(0.0, 0.5 * pull),
                0.003);
  }
}

TEST_F(ContactSolver, LiftsOffWhenThrustExceedsTheWeight) {
  SetSize({0.2, 0.2, 0.05});
  surface_.friction = 0.5f;
  Place({0, 0, -0.05}, Rotation::Identity(), Vector::Zero(), Vector::Zero());
  Fly(1.0, Weight() * 0.0001);
  EXPECT_NEAR(Position(state_).z(), -0.05, 1e-6);
  Fly(3.0, -Weight() * 0.0001);
  EXPECT_NEAR(Position(state_).z(), -0.05 - 0.5 * 0.0001 * kGravity * 9, 1e-4);
}

// What an accelerometer feels must add up to the change of speed
TEST_F(ContactSolver, TellsHowItChangesTheSpeed) {
  SetSize({0.2, 0.2, 0.05});
  surface_.friction = 0.5f;
  const auto check = [&](const Vector& force) {
    const auto before = state_;
    Fly(kStep, force);
    const Vector change = (Speed(state_) - Speed(before)) / kStep;
    const auto told = state_.GetTotalAccels();
    EXPECT_LT((told.linear.cast<double>() - change).norm(), 1e-3);
    const auto turned = state_.twist.angular - before.twist.angular;
    EXPECT_LT((told.angular * kStep - turned).norm(), 1e-6);
  };
  Place({0, 0, -0.05}, Rotation::Identity(), {0, 0, 2}, Vector::Zero());
  check(Weight());
  EXPECT_NEAR(state_.contact_accels.linear.z(), -2 / kStep, 10)
      << "Hits the ground";
  Fly(1.0, Weight());
  EXPECT_EQ(state_.contact_accels.linear, projectairsim::Vector3::Zero())
      << "Stands";
  EXPECT_EQ(state_.accels.linear, projectairsim::Vector3::Zero()) << "Stands";
  EXPECT_EQ(state_.accels.angular, projectairsim::Vector3::Zero()) << "Stands";

  const Vector push(mass_ * kGravity, 0, 0);
  check(Weight() + push);
  check(Weight() + push);
  EXPECT_NEAR(state_.contact_accels.linear.z(), -kGravity, 1e-3) << "Slides";
  EXPECT_NEAR(state_.contact_accels.linear.x(), -0.5 * kGravity, 1e-3)
      << "Slides";
  EXPECT_LT(state_.contact_spin.norm(), 1e-3) << "Slides";
}

TEST_F(ContactSolver, GetsOutGently) {
  SetSize({0.2, 0.2, 0.05});
  surface_.friction = 0.5f;
  Place({0, 0, 0}, Rotation::Identity(), Vector::Zero(), Vector::Zero());
  longest_jump_ = 0;
  Fly(1.0, Weight());
  EXPECT_NEAR(Gap(), 0, 0.0011);
  EXPECT_LT(longest_jump_, 0.0031) << "Should not jump out";
  EXPECT_EQ(state_.twist.linear, projectairsim::Vector3::Zero())
      << "Should not be thrown out";
}

TEST_F(ContactSolver, DoesNotBounceBeforeItGetsThere) {
  SetSize({0.2, 0.2, 0.05});
  surface_.restitution = 0.5f;
  Place({0, 0, -0.08}, Rotation::Identity(), {0, 0, 5}, Vector::Zero());
  Fly(kStep, Vector::Zero());
  EXPECT_EQ(Speed(state_), Vector(0, 0, 5));
}

// The belt drags it along, but that does not keep it from bouncing off
TEST_F(ContactSolver, BouncesOffAFastBelt) {
  SetSize({0.2, 0.2, 0.05});
  surface_.friction = 0.5f;
  surface_.restitution = 0.5f;
  ground_speed_ = Vector(20, 0, 0);
  Place({0, 0, -0.05}, Rotation::Identity(), {0, 0, 4}, Vector::Zero());
  Fly(kStep, Vector::Zero());
  EXPECT_NEAR(Speed(state_).z(), -2, 1e-5);
  EXPECT_NEAR(Speed(state_).x(), 0.5 * (4 + 2), 1e-5);
}

TEST_F(ContactSolver, GetsOutBitByBit) {
  // A fifth of what is more than the allowed depth per step
  const auto get_next = [](double depth) {
    return depth - 0.2 * (depth - 3e-4);
  };
  SetSize({0.2, 0.2, 0.05});
  for (double speed : {0.0, -1.0}) {
    SCOPED_TRACE(speed);
    ground_ = Vector::Zero();
    ground_speed_ = Vector(0, 0, speed);
    Place({0, 0, -0.049}, Rotation::Identity(), ground_speed_, Vector::Zero());
    double depth = 0.001;
    for (int i = 0; i < 10; ++i) {
      Fly(kStep, Vector::Zero());
      depth = get_next(depth);
      EXPECT_NEAR(-Gap(), depth, 1e-6);
    }
  }

  ground_ = ground_speed_ = Vector::Zero();
  Place({0, 0, -0.045}, Rotation::Identity(), {0, 0, -1}, Vector::Zero());
  Fly(kStep, Vector::Zero());
  EXPECT_NEAR(-Gap(), get_next(0.002), 1e-6) << "Leaves already";
  Fly(kStep, Vector::Zero());
  EXPECT_NEAR(Gap(), 0.003 - get_next(0.002), 1e-6) << "Leaves already";
}

TEST_F(ContactSolver, GetsOutTheSameWayWhileItSlides) {
  SetSize({0.2, 0.2, 0.05});
  surface_.friction = 0.5f;
  for (double speed : {0.0, 5.0}) {
    Place({0, 0, -0.045}, Rotation::Identity(), {speed, 0, 0}, Vector::Zero());
    Fly(kStep, Weight());
    EXPECT_NEAR(-Gap(), 0.005 - 0.2 * (0.005 - 3e-4), 3e-6) << speed;
  }
}

TEST_F(ContactSolver, FrictionDoesNotKeepItInAGroove) {
  surface_.friction = 1.0f;
  Place(Vector::Zero(), Rotation::Identity(), Vector::Zero(), Vector::Zero());
  std::vector<projectairsim::Contact> contacts(2);
  contacts[0].normal = Vector(1, 0, 1).normalized();
  contacts[1].normal = Vector(-1, 0, 1).normalized();
  contacts[0].gap = contacts[1].gap = -0.005;
  auto next = Free(Vector::Zero());
  Solve(&contacts, &next);
  EXPECT_NEAR(next.pose.position.z(), std::sqrt(2.0) * 0.2 * (0.005 - 3e-4),
              3e-6);
}

TEST_F(ContactSolver, GetsOutOfOneThingWithoutGettingIntoAnother) {
  std::vector<projectairsim::Contact> contacts(2);
  contacts[0].normal = Vector(1, 0, 1).normalized();
  contacts[1].normal = Vector(-1, 0, 0);  // a wall
  const double way = std::sqrt(2.0) * 0.2 * (0.005 - 3e-4);
  for (double gap : {0.0, 2e-4, -2e-4}) {
    SCOPED_TRACE(gap);
    Place(Vector::Zero(), Rotation::Identity(), Vector::Zero(), Vector::Zero());
    contacts[0].gap = -0.005;
    contacts[1].gap = gap;
    auto next = Free(Vector::Zero());
    Solve(&contacts, &next);
    const double room = std::max(gap, 0.0);
    EXPECT_NEAR(next.pose.position.x(), room, 1e-6);
    EXPECT_NEAR(next.pose.position.z(), way - room, 3e-6) << "Goes up instead";
  }
}

// It would never come to rest between them
TEST_F(ContactSolver, DoesNotCreepWhereItIsPushedFromBothSides) {
  std::vector<projectairsim::Contact> contacts(2);
  contacts[0].normal = Vector(1, 0, 0);
  contacts[1].normal = Vector(-1, 0, 0);
  for (double more : {0.0, 1e-7, 1e-3}) {
    SCOPED_TRACE(more);
    Place(Vector::Zero(), Rotation::Identity(), Vector::Zero(), Vector::Zero());
    contacts[0].gap = -0.005 - more;
    contacts[1].gap = -0.005;
    auto next = Free(Vector::Zero());
    Solve(&contacts, &next);
    if (more < 1e-6)
      EXPECT_EQ(next.pose.position, state_.pose.position);
    else
      EXPECT_NEAR(next.pose.position.x(), 0.5 * 0.2 * more, 1e-6);
  }
}

// What is left of the depth could add up when a body is pushed again and again
TEST_F(ContactSolver, GetsOutGentlyWhereItDoesNotFit) {
  std::mt19937 random(3);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  SetSize({0.2, 0.25, 0.05});
  for (int i = 0; i < 1000; ++i) {
    // Two walls that are too close to each other
    Place(Vector::Zero(),
          Rotation(Eigen::AngleAxisd(any(), Vector::UnitZ()) *
                   Eigen::AngleAxisd(any(), Vector::UnitX())),
          Vector::Zero(), Vector::Zero());
    std::vector<projectairsim::Contact> contacts;
    for (double side : {-1.0, 1.0}) {
      const Vector out = Vector(-side, 0.3 * any(), 0).normalized();
      const double depth = 0.025 * (1 + any());
      double deepest = 1e9;
      for (const auto& corner : corners_)
        deepest = std::min(deepest, out.dot(Attitude(state_) * corner));
      for (const auto& corner : corners_) {
        projectairsim::Contact contact;
        contact.arm = Attitude(state_) * corner;
        contact.normal = out;
        contact.gap = out.dot(contact.arm) - deepest - depth;
        contacts.push_back(contact);
      }
    }
    const auto before = state_;
    auto next = Free(Vector::Zero());
    Solve(&contacts, &next);
    for (const auto& corner : corners_) {
      const Vector way = Position(next) + Attitude(next) * corner -
                         Position(before) - Attitude(before) * corner;
      ASSERT_LE(way.norm(), 1.01 * kStep) << "At most 1 m/s, case " << i;
    }
  }
}

TEST_F(ContactSolver, StaysOnlySlightlyInside) {
  SetSize({0.2, 0.2, 0.05});
  Place({0, 0, -0.0491}, Rotation::Identity(), {0, 0, 0}, {0, 0, 0});
  Fly(0.3, Weight());
  EXPECT_GT(Gap(), -3.1e-4);

  Place({0, 0, -0.0498}, Rotation::Identity(), {0, 0, 0}, {0, 0, 0});
  Fly(0.3, Weight());
  EXPECT_NEAR(Gap(), -2e-4, 1e-6);
}

TEST_F(ContactSolver, StopsABodyThatOnlyCreeps) {
  SetSize({0.2, 0.2, 0.05});
  Place({0, 0, -0.05}, Rotation::Identity(), {5e-6, 0, 0}, {0, 0, 0});
  Fly(2 * kStep, Weight());
  EXPECT_EQ(Speed(state_), Vector::Zero());

  // But without friction nothing stops one that slides, even slowly
  Place({0, 0, -0.05}, Rotation::Identity(), {5e-4, 0, 0}, {0, 0, 0});
  Fly(2 * kStep, Weight());
  EXPECT_NEAR(Speed(state_).x(), 5e-4, 1e-8);
}

TEST_F(ContactSolver, MovesAlongWithAMovingObstacle) {
  SetSize({0.2, 0.2, 0.05});
  surface_.friction = 0.5f;
  ground_speed_ = Vector(0.5, 0, -1);
  Place({0, 0, -0.05}, Rotation::Identity(), Vector::Zero(), Vector::Zero());
  Fly(1.0, Weight());
  EXPECT_LT((Speed(state_) - ground_speed_).norm(), 1e-3);
  EXPECT_LT(Turning(state_).norm(), 1e-3);
  EXPECT_NEAR(Gap(), 0, 0.0011);
}

TEST_F(ContactSolver, MovesAlongHoweverSlowly) {
  SetSize({0.2, 0.2, 0.05});
  surface_.friction = 0.5f;
  ground_speed_ = Vector(5e-6, 0, 0);
  Place({0, 0, -0.05}, Rotation::Identity(), Vector::Zero(), Vector::Zero());
  Fly(0.1, Weight());
  EXPECT_NEAR(Speed(state_).x(), 5e-6, 1e-7);
}

// The obstacle gives it the energy
TEST_F(ContactSolver, IsThrownByAMovingObstacle) {
  SetSize({0.2, 0.2, 0.05});
  surface_.restitution = 0.5f;
  ground_speed_ = Vector(0, 0, -2);
  Place({0, 0, -0.05}, Rotation::Identity(), Vector::Zero(), Vector::Zero());
  Fly(kStep, Vector::Zero());
  EXPECT_NEAR(Speed(state_).z(), -3, 1e-5);
}

TEST_F(ContactSolver, NeverGivesEnergy) {
  // One of 50,000 hits needs a long search
  for (int i = 0; i < 50000; ++i) {
    auto contacts = HitAnything(1 + i % 5);
    surface_.friction = static_cast<float>(1 + Any());
    surface_.restitution = static_cast<float>(std::max(0.0, Any()));
    // Every second one is also pushed by something else
    const Vector force = i % 2 == 0 ? Vector(Vector::Zero())
                                    : Vector(300 * mass_ * AnyDirection());
    state_.accels.linear = (force / mass_).cast<float>();
    auto next = Free(force);
    const double before = Energy(state_);
    const Vector more_speed = Speed(next) - Speed(state_);
    const bool is_hit = Solve(&contacts, &next);
    const Vector move = Position(next) - Position(state_);
    const double work = mass_ * more_speed.dot(move) / kStep;
    ASSERT_LE(Energy(next), before + work + 1e-5 * before) << "hit " << i;
    const Eigen::AngleAxisd turn(Attitude(next) * Attitude(state_).conjugate());
    next.pose = state_.pose;  // the arms belong to the start of the step
    Vector push = Vector::Zero(), twist = Vector::Zero();
    for (const auto& contact : contacts) {
      push += contact.impulse;
      twist += contact.arm.cross(contact.impulse);
      const double pressed = contact.impulse.dot(contact.normal);
      const double rubbed = (contact.impulse - pressed * contact.normal).norm();
      ASSERT_GE(pressed, -1e-9) << "Should never pull, hit " << i;
      const double gap = contact.normal.dot(
          move + turn.angle() * turn.axis().cross(contact.arm));
      if (is_hit) ASSERT_GE(gap, -1e-6) << "Should not go in, hit " << i;
      if (gap < projectairsim::kTouching) {
        ASSERT_GE(SpeedAt(next, contact.arm).dot(contact.normal), -1e-3)
            << "Should not go on, hit " << i;
      }
      ASSERT_LE(rubbed, surface_.friction * pressed + 1e-6) << "hit " << i;
    }
    // What the force does after a hit is left out
    const Vector change = Speed(next) - Speed(state_) - more_speed;
    ASSERT_LT((mass_ * change - push).norm(), mass_ * more_speed.norm() + 1e-3)
        << "Should tell all its pushes, hit " << i;
    ASSERT_LT((Spin(next) - Spin(state_) - twist).norm(), 1e-3)
        << "Should tell all its pushes, hit " << i;
  }
}

// A place that presses stays there. If it slides, it rubs against that as much
// as it can. So few contacts may break this, because sometimes no pushes exist
// that fit everywhere.
TEST_F(ContactSolver, KeepsTheLawOfFriction) {
  for (bool is_crowd : {false, true}) {
    int wrong = 0;
    for (int i = 0; i < (is_crowd ? 3000 : 20000); ++i) {
      auto contacts = HitAnything(is_crowd ? 7 + i % 60 : 1 + i % 5);
      surface_.friction = static_cast<float>(0.5 + 0.5 * Any());
      surface_.restitution = 0.0f;
      auto next = Free(Vector::Zero());
      if (!Solve(&contacts, &next)) continue;
      double fault = 0.0;  // m/s
      for (const auto& contact : contacts) {
        const Vector speed = SpeedAt(next, contact.arm);
        const Vector push = contact.impulse / mass_;
        const double out = speed.dot(contact.normal);
        const double press = push.dot(contact.normal);
        const Vector rub = push - press * contact.normal;
        Vector more = rub - (speed - out * contact.normal);
        const double most = surface_.friction * press;
        if (more.norm() > most) more *= most / more.norm();
        fault =
            std::max({fault, -out, std::min(out, press), (more - rub).norm()});
      }
      if (fault > 1e-3) ++wrong;
    }
    // With other random numbers it is 0 to 9, and 0 to 7 in a crowd
    EXPECT_LT(wrong, is_crowd ? 10 : 14);
  }
}

// A floor of small triangles touches it in hundreds of places. That is the same
// as if only its corners stood on it.
TEST_F(ContactSolver, StandsOnHundredsOfPlacesAsOnFour) {
  SetSize({0.3, 0.2, 0.05});
  for (float restitution : {0.0f, 0.5f}) {
    for (double friction : {0.0, 0.4, 2.0}) {
      SCOPED_TRACE(testing::Message() << restitution << ", " << friction);
      surface_.restitution = restitution;
      surface_.friction = static_cast<float>(friction);
      std::vector<projectairsim::Kinematics> results;
      for (int count : {2, 31}) {
        Place({0, 0, -0.05}, Rotation::Identity(), {3, -1, 2}, Vector::Zero());
        std::vector<projectairsim::Contact> contacts;
        for (int i = 0; i < count; ++i) {
          for (int k = 0; k < count; ++k) {
            projectairsim::Contact contact;
            contact.arm = Vector(0.6 * i / (count - 1) - 0.3,
                                 0.4 * k / (count - 1) - 0.2, 0.05);
            contact.normal = normal_;
            contacts.push_back(contact);
          }
        }
        auto next = Free(Weight());
        EXPECT_TRUE(Solve(&contacts, &next));
        results.push_back(next);
      }
      EXPECT_LT((Speed(results[1]) - Speed(results[0])).norm(), 1e-5);
      EXPECT_LT((Turning(results[1]) - Turning(results[0])).norm(), 1e-4);
      EXPECT_NEAR(Speed(results[1]).z(), -2.0 * restitution, 0.07);
    }
  }
}

// It cannot do what all of them want, and must not try for long
TEST_F(ContactSolver, GivesUpWhereThingsCloseInFromAllSides) {
  std::mt19937 random(5);
  std::normal_distribution<double> any;
  std::vector<projectairsim::Contact> contacts(1000);
  for (auto& contact : contacts) {
    const double x = any(random), y = any(random);
    contact.normal = Vector(x, y, any(random)).normalized();
    contact.arm = -0.2 * contact.normal;
    contact.velocity = 0.5 * contact.normal;
  }
  surface_.friction = 0.5f;
  Place(Vector::Zero(), Rotation::Identity(), Vector::Zero(), Vector::Zero());
  const std::clock_t start = std::clock();
  for (int i = 0; i < 20; ++i) {
    auto next = Free(Weight());
    EXPECT_TRUE(Solve(&contacts, &next));
    EXPECT_LT(next.twist.linear.norm(), 1.0f);
  }
  EXPECT_LT(static_cast<double>(std::clock() - start) / CLOCKS_PER_SEC, 1.0);
}
