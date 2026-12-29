// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Tests of robots that fly into each other, stand on each other or are moved
// by each other

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "convex_shape.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/simulator.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "physics_world.hpp"
#include "robot_contacts.hpp"
#include "test_data/physics_test_config.hpp"  // defines physics_test_config

namespace projectairsim = microsoft::projectairsim;

namespace {

using Eigen::AngleAxisd;
using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;
using projectairsim::ConvexShape;
using projectairsim::EnvActor;
using projectairsim::Kinematics;
using projectairsim::Robot;

constexpr double kGravity = 9.80665;
constexpr double kStep = 0.003;

std::vector<Vector3d> Box(const Vector3d& half) {
  std::vector<Vector3d> corners;
  for (double x : {-1.0, 1.0})
    for (double y : {-1.0, 1.0})
      for (double z : {-1.0, 1.0})
        corners.push_back(half.cwiseProduct(Vector3d(x, y, z)));
  return corners;
}

}  // namespace

class RobotsThatMeet : public ::testing::Test {
 protected:
  class Clock : public projectairsim::SteppableClock {
   public:
    using SteppableClock::Step;
  };

  void TearDown() override {
    projectairsim::SimClock::Get(
        std::make_shared<projectairsim::SteppableClock>());
  }

  // The same robot as large as this, with the same mass
  static void Resize(double size, nlohmann::json* robot) {
    const auto resize = [size](nlohmann::json& text) {
      std::istringstream numbers(text.get<std::string>());
      std::string smaller;
      for (double number; numbers >> number;)
        smaller += std::to_string(size * number) + " ";
      text = smaller;
    };
    for (const char* parts : {"links", "actuators"}) {
      for (auto& part : (*robot)[parts]) {
        if (part.contains("/origin/xyz"_json_pointer))
          resize(part["origin"]["xyz"]);
        if (part.contains("rotor-settings")) {
          auto& width = part["rotor-settings"]["propeller-diameter"];
          width = size * width.get<double>();
        }
        if (!part.contains("inertial")) continue;
        if (part["inertial"].contains("/origin/xyz"_json_pointer))
          resize(part["inertial"]["origin"]["xyz"]);
        for (auto& value : part["inertial"]["inertia"])
          if (value.is_number()) value = size * size * value.get<double>();
      }
    }
  }

  // Robots with these masses and the names Drone1, Drone2, ... The one with the
  // number `rover` has a wheel, and the one with the number `landed` is held
  // where it starts.
  void Load(const std::vector<double>& masses, int rover = -1, int landed = -1,
            const nlohmann::json& actors = nlohmann::json::array(),
            double size = 1.0) {
    auto config = nlohmann::json::parse(physics_test_config);
    config["environment-actors"] = actors;
    if (size != 1.0) Resize(size, &config["actors"][0]["robot-config"]);
    const auto drone = config["actors"][0];
    config["actors"].clear();
    for (size_t i = 0; i < masses.size(); ++i) {
      auto other = drone;
      other["name"] = "Drone" + std::to_string(i + 1);
      other["start-landed"] = static_cast<int>(i) == landed;
      for (auto& link : other["robot-config"]["links"]) {
        auto& inertial = link["inertial"];
        inertial["mass"] = masses[i] * inertial["mass"].get<double>();
        for (auto& value : inertial["inertia"])
          if (value.is_number()) value = masses[i] * value.get<double>();
      }
      if (static_cast<int>(i) == rover) {
        auto& robot = other["robot-config"];
        auto wheel = robot["actuators"][0];
        wheel["name"] = "Wheel";
        wheel["type"] = "wheel";
        wheel["wheel-settings"] = {{"normal-vector", "0.0 -1.0 0.0"},
                                   {"coeff-of-friction", 0.8},
                                   {"coeff-of-wheel-torque", 0.04},
                                   {"smoothing-tc", 0.005}};
        wheel.erase("rotor-settings");
        robot["actuators"].push_back(wheel);
      }
      config["actors"].push_back(other);
    }
    world_.RemoveAllBodiesAndModels();
    robots_.clear();
    shapes_.clear();
    simulator_.LoadSceneWithJSON(config.dump());
    for (const auto& actor : simulator_.GetScene().GetActors()) {
      robots_.push_back(dynamic_cast<Robot*>(&actor.get()));
      world_.AddRobot(*robots_.back());
      GetEnvironment(robots_.size() - 1).env_info.air_density = 0.0f;
    }
    actors_.clear();
    for (const auto& actor : simulator_.GetScene().GetEnvActors()) {
      actors_.push_back(dynamic_cast<EnvActor*>(&actor.get()));
      world_.AddActor(*actors_.back());
    }
    clock_ = std::make_shared<Clock>();
    projectairsim::SimClock::Get(clock_);
  }

  // Somebody with the name Person1 who is at these places at these times, 100 m
  // above the origin
  static nlohmann::json MakePerson(const std::vector<double>& times,
                                   const std::vector<double>& north,
                                   const std::vector<double>& down = {}) {
    const std::vector<double> zeros(times.size(), 0.0);
    nlohmann::json path = {{"name", "Way"}, {"time_sec", times}};
    for (const char* key :
         {"pose_y", "pose_roll", "pose_pitch", "pose_yaw", "velocity_linear_x",
          "velocity_linear_y", "velocity_linear_z"})
      path[key] = zeros;
    path["pose_x"] = north;
    path["pose_z"] = std::vector<double>(times.size(), -100.0);
    for (size_t i = 0; i < down.size(); ++i) path["pose_z"][i] = down[i] - 100;
    nlohmann::json person = {{"type", "env_actor"}, {"name", "Person1"}};
    person["origin"] = {{"xyz", "0 0 -100"}, {"rpy-deg", "0 0 0"}};
    person["env-actor-config"]["script"] = {{"loop", true},
                                            {"trajectory", path}};
    return nlohmann::json::array({person});
  }

  void AddBox(const std::string& name, const Vector3d& low,
              const Vector3d& high) {
    auto corners = Box(0.5 * (high - low));
    for (auto& corner : corners) corner += 0.5 * (low + high);
    world_.GetObstacles().Add(name, corners);
  }

  void SetBodies(const Vector3d& half) {
    for (size_t i = 0; i < robots_.size(); ++i) {
      ASSERT_EQ(world_.SetRobotBody(robots_[i]->GetID(), Box(half)),
                !robots_[i]->HasWheels());
      auto corners = Box(half);
      for (const auto& corner : projectairsim::GetPropellerCorners(*robots_[i]))
        corners.push_back(corner);
      shapes_.push_back(projectairsim::MakeConvexShape(corners));
    }
  }

  // Like rubber, or else they hardly bounce
  void MakeBouncy() {
    for (auto* body : world_.GetPhysicsBodies()) {
      body->SetRestitution(0.95f);
      body->SetFriction(1.0f);
    }
  }

  void Put(int i, const Vector3d& position,
           const Vector3d& speed = Vector3d::Zero(),
           const Vector3d& spin = Vector3d::Zero(),
           const Quaterniond& attitude = Quaterniond::Identity()) {
    Kinematics kinematics;
    kinematics.pose.position = position.cast<float>();
    kinematics.pose.orientation = attitude.cast<float>();
    kinematics.twist.linear = speed.cast<float>();
    kinematics.twist.angular = spin.cast<float>();
    kinematics.accels.linear = projectairsim::Vector3::Zero();
    kinematics.accels.angular = projectairsim::Vector3::Zero();
    robots_[i]->UpdateKinematics(kinematics);
  }

  projectairsim::Environment& GetEnvironment(size_t i) {
    return const_cast<projectairsim::Environment&>(
        robots_[i]->GetEnvironment());
  }

  // The motors are off, and there is no air
  void Fly(double seconds) {
    for (int i = 0; i < std::lround(seconds / kStep); ++i) {
      clock_->Step();
      for (EnvActor* actor : actors_)
        actor->UpdateKinematics(1e-9 * clock_->NowSimNanos());
      world_.StepPhysicsWorld(3000000);
    }
  }

  // Returns how far south the first robot gets
  double FlyAndTurnBack(double seconds) {
    double least = Place(0).x();
    for (int i = 0; i < std::lround(seconds / kStep); ++i) {
      Fly(kStep);
      least = std::min(least, Place(0).x());
    }
    return least;
  }

  Vector3d Place(int i) const {
    return robots_[i]->GetKinematics().pose.position.cast<double>();
  }
  Vector3d Speed(int i) const {
    return robots_[i]->GetKinematics().twist.linear.cast<double>();
  }
  Matrix3d Turned(int i) const {
    return robots_[i]
        ->GetKinematics()
        .pose.orientation.cast<double>()
        .normalized()
        .toRotationMatrix();
  }
  double Mass(int i) const { return world_.GetPhysicsBodies()[i]->GetMass(); }
  Matrix3d Inertia(int i) const {
    return world_.GetPhysicsBodies()[i]->GetInertia().cast<double>();
  }
  // Around the origin
  Vector3d AngularMomentum(int i) const {
    return Place(i).cross(Mass(i) * Speed(i)) +
           Turned(i) *
               (Inertia(i) *
                robots_[i]->GetKinematics().twist.angular.cast<double>());
  }
  double Energy(int i, const Vector3d& wind) const {
    const Vector3d spin =
        robots_[i]->GetKinematics().twist.angular.cast<double>();
    return 0.5 * Mass(i) * (Speed(i) - wind).squaredNorm() +
           0.5 * spin.dot(Inertia(i) * spin);
  }

  // Between two of them. If one is in the other, it is minus the way that it
  // has to go to get out.
  double Room(int a, int b) const {
    ConvexShape shape_a, shape_b;
    projectairsim::MoveShape(shapes_[a], Turned(a), Place(a), &shape_a);
    projectairsim::MoveShape(shapes_[b], Turned(b), Place(b), &shape_b);
    projectairsim::Separation separation;
    if (projectairsim::FindSeparation(shape_a, shape_b, Place(a) - Place(b),
                                      &separation)) {
      return separation.gap;
    }
    double depth = 10.0;
    for (const auto* shape : {&shape_a, &shape_b}) {
      const auto& other = shape == &shape_a ? shape_b : shape_a;
      for (const auto& face : shape->faces) {
        depth = std::min(depth, shape->FindHighest(face.normal) -
                                    other.FindLowest(face.normal));
      }
    }
    return -depth;
  }

  projectairsim::Simulator simulator_;
  projectairsim::PhysicsWorld world_;
  std::vector<Robot*> robots_;
  std::vector<EnvActor*> actors_;
  std::vector<ConvexShape> shapes_;
  std::shared_ptr<Clock> clock_;
};

// Like two balls: together they keep their momentum, and they part with a
// tenth of the speed that they met with
TEST_F(RobotsThatMeet, ShareTheirMomentum) {
  for (const auto& masses :
       std::vector<std::vector<double>>{{1, 1}, {1, 3}, {3, 1}, {1, 30}}) {
    Load(masses);
    SetBodies({0.5, 0.5, 0.2});
    for (const auto& speeds : {Vector3d(5, 0, 0), Vector3d(0, -5, 0),
                               Vector3d(1, -1, 0), Vector3d(25, -30, 0)}) {
      SCOPED_TRACE(testing::Message()
                   << "masses " << masses[0] << " and " << masses[1] << " at "
                   << speeds.transpose());
      Put(0, {0, 0, -100}, {speeds[0], 0, 0});
      Put(1, {1.5, 0, -100}, {speeds[1], 0, 0});
      Fly(0.6);
      const double share = Mass(1) / (Mass(0) + Mass(1));
      const double together = speeds[1] + (1 - share) * (speeds[0] - speeds[1]);
      const double apart = 0.1 * (speeds[0] - speeds[1]);
      EXPECT_NEAR(Speed(0).x(), together - share * apart, 0.01);
      EXPECT_NEAR(Speed(1).x(), together + (1 - share) * apart, 0.01);
      for (int i : {0, 1}) {
        EXPECT_NEAR(Speed(i).z(), 0.6 * kGravity, 0.06) << "It just falls";
        const auto events = robots_[i]->DrainStepEvents();
        ASSERT_EQ(events.size(), 1u) << "Both are told once";
        EXPECT_EQ(events[0]["object_name"], i == 0 ? "Drone2" : "Drone1");
        EXPECT_NEAR(events[0]["normal"]["x"], i == 0 ? -1.0 : 1.0, 1e-3);
      }
    }
  }
}

// Many come together from all sides, with any spin. No force from outside is
// there, so nothing gets lost, and nothing is won.
TEST_F(RobotsThatMeet, KeepWhatTheyHaveTogether) {
  Load({1.0, 1.0, 2.0, 0.5, 5.0});
  SetBodies({0.3, 0.2, 0.1});
  const int count = static_cast<int>(robots_.size());
  int met = 0;
  for (int scene = 0; scene <= 40; ++scene) {
    if (scene == 20) MakeBouncy();
    // In the last one, somebody with a fast spin gets a hard push
    const int seed = scene < 40 ? scene : 5847;
    SCOPED_TRACE(seed);
    std::mt19937 random(seed);
    const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
    for (int i = 0; i < count; ++i) {
      const double angle = 2 * M_PI * i / count;
      const Vector3d side(std::cos(angle), std::sin(angle), 0.3 * any());
      const double speed = 4 + 3 * any();
      const Vector3d spin = 6 * Vector3d(any(), any(), any());
      const Quaterniond attitude(any(), any(), any(), any());
      Put(i, 1.5 * side, -speed * side, spin, attitude.normalized());
      robots_[i]->DrainStepEvents();
    }
    const auto get_all = [&](double time) {
      const Vector3d fall(0, 0, kGravity * time);
      double mass = 0.0, energy = 0.0;
      Vector3d momentum(0, 0, 0), angular(0, 0, 0), middle(0, 0, 0);
      for (int i = 0; i < count; ++i) {
        mass += Mass(i);
        momentum += Mass(i) * (Speed(i) - fall);
        middle += Mass(i) * Place(i);
        angular += AngularMomentum(i);
        energy += Energy(i, fall);
      }
      middle /= mass;
      angular -= middle.cross(momentum + mass * fall);
      return std::make_tuple(momentum, angular, energy);
    };
    Fly(kStep);  // in the first step they only fall half as much
    const auto [momentum, angular, energy] = get_all(0.5 * kStep);
    double energy_before = energy;
    for (int step = 0; step < 300; ++step) {
      Fly(kStep);
      for (int a = 0; a < count; ++a)
        for (int b = 0; b < a; ++b) ASSERT_GT(Room(a, b), 0.003) << step;
      const double energy_after = std::get<2>(get_all((step + 1.5) * kStep));
      EXPECT_LT(energy_after, 1.001 * energy_before) << step;
      energy_before = energy_after;
    }
    const auto [momentum_after, angular_after, energy_after] =
        get_all(300.5 * kStep);
    EXPECT_LT((momentum_after - momentum).norm(), 0.05);
    EXPECT_LT((angular_after - angular).norm(), 0.1);
    for (Robot* robot : robots_) met += robot->DrainStepEvents().size();
  }
  EXPECT_GT(met, 100);
}

// Two moments in which it is hard to see where they get into each other. In the
// first one, two glide along each other while they turn. In the second one, a
// side comes down on an edge that ends outside of it.
TEST_F(RobotsThatMeet, StayOutOfEachOtherWhileTheyTurn) {
  Load({1.0, 1.0, 2.0, 0.5, 5.0});
  SetBodies({0.3, 0.2, 0.1});
  const auto fly = [&](int steps) {
    for (int step = 0; step < steps; ++step) {
      Fly(kStep);
      for (int a = 0; a < 5; ++a)
        for (int b = 0; b < a; ++b) EXPECT_GT(Room(a, b), 0.0) << step;
    }
  };
  Put(0, {0.880985498, 0, 0.335922301}, {-2.94768214, 0, 1.63389575},
      {-2.10069108, -5.67230177, -2.42767739},
      {-0.203918055, 0.315576017, 0.922021866, -0.0933001339});
  Put(1, {0.352333039, 1.08437061, 0.148822501},
      {-0.529488623, -1.62959838, 2.14135289},
      {-5.13565063, 0.693048596, -1.93023145},
      {-0.0949088261, 0.683603644, 0.0982031077, -0.71696198});
  Put(2, {-0.227795541, 0.223802879, 0.142874494},
      {2.17555642, 0.446354896, 2.08703971},
      {-22.0633869, 1.59311485, -5.12766933},
      {0.411992759, 0.856316805, 0.29601723, 0.0967339799});
  Put(3, {-0.248304904, -0.304918766, 0.0834943205},
      {2.38807964, 0.52390933, -1.28331947},
      {-24.8668518, 3.77671099, -2.52207637},
      {-0.256966323, 0.255057424, 0.0995025635, 0.926829755});
  Put(4, {0.113419995, -0.273498744, 0.306608349},
      {-0.438987643, 4.28150034, 1.36050189},
      {-0.980542064, -22.4543457, -4.82135582},
      {0.529477596, 0.271098137, -0.116600111, 0.795338809});
  fly(4);
  Put(0, {0.588180125, -0.0218682103, 0.471984416},
      {-0.29615283, -0.626984119, 2.50801134},
      {21.777689, 4.48946238, 7.81906652},
      {-0.0434858985, -0.873112798, 0.0165558904, 0.485292822});
  Put(1, {0.260521621, 0.801802158, 0.601158142},
      {-0.735524476, -2.26371169, 2.03776145},
      {2.3911767, -0.601632297, 2.42577767},
      {-0.468975306, -0.470015436, -0.62381047, 0.412320584});
  Put(2, {0.133320481, -0.0119307758, 0.336971462},
      {3.27964115, -1.23949564, 1.68050838},
      {4.88567734, 1.91629624, 0.0191917941},
      {0.572674632, -0.738771915, -0.347274005, 0.0752372667});
  Put(3, {-0.204606727, -0.389713019, 0.339548498},
      {-0.349435806, -2.44500136, 3.25923038},
      {5.34606171, -6.22674942, -1.18439984},
      {-0.624664247, 0.715406418, 0.276558399, 0.146641374});
  Put(4, {0.182306841, -0.532577038, 0.261743367},
      {-0.579831243, 2.97217131, 3.32123399},
      {-6.14138174, -5.54099798, -1.84841001},
      {0.25753814, 0.587619424, -0.481274962, 0.597287238});
  fly(4);
}

TEST_F(RobotsThatMeet, StandOnEachOther) {
  for (const auto& masses :
       std::vector<std::vector<double>>{{1, 1, 1}, {1, 10, 1}, {10, 1, 5}}) {
    SCOPED_TRACE(masses[1]);
    Load(masses);
    AddBox("Floor", {-9, -9, 0}, {9, 9, 1});
    SetBodies({0.5, 0.5, 0.2});
    for (int i : {0, 1, 2}) Put(i, {0.1 * i, 0, -0.25 - 0.45 * i});
    Fly(4.0);
    for (int i : {0, 1, 2}) {
      SCOPED_TRACE(i);
      // Some air is between them
      EXPECT_NEAR(Place(i).z(), -0.201 - 0.405 * i, 0.003);
      EXPECT_NEAR(Place(i).x(), 0.1 * i, 0.01);
      EXPECT_EQ(Speed(i).norm(), 0.0);
      // Its sensor feels its weight and nothing else
      const auto& kinematics = robots_[i]->GetKinematics();
      EXPECT_EQ(kinematics.GetTotalAccels().linear.norm(), 0.0f);
      EXPECT_EQ(kinematics.accels.linear.norm(), 0.0f);
    }
  }
}

// The lower one hovers alone. With somebody on its back it has to sink.
TEST_F(RobotsThatMeet, CarryTheWeightOfEachOther) {
  for (const auto& masses :
       std::vector<std::vector<double>>{{1, 1}, {1, 4}, {4, 1}}) {
    SCOPED_TRACE(masses[1]);
    Load(masses);
    SetBodies({0.5, 0.5, 0.2});
    Put(0, {0, 0, -100});
    Put(1, {0, 0, -100.41});
    GetEnvironment(0).env_info.gravity.setZero();
    Fly(0.3);
    const double before = Speed(0).z();
    Fly(0.3);
    const double share = Mass(1) / (Mass(0) + Mass(1));
    EXPECT_NEAR((Speed(0).z() - before) / 0.3, share * kGravity,
                0.03 * kGravity);
    EXPECT_NEAR(Speed(1).z(), Speed(0).z(), 0.01);
    EXPECT_GT(Room(0, 1), 0.0);
  }
}

// A light one between a heavy one and a wall gets pushed hard from both sides.
// That must not throw it away faster than anybody came.
TEST_F(RobotsThatMeet, WinNoEnergyAtAWall) {
  for (const auto& masses :
       std::vector<std::vector<double>>{{1, 1}, {30, 1}, {1, 30}}) {
    Load(masses);
    AddBox("Wall", {10.0, -9, -109}, {11.0, 9, -91});
    SetBodies({0.5, 0.5, 0.2});
    for (int i : {0, 1}) GetEnvironment(i).env_info.gravity.setZero();
    for (double gap : {0.002, 0.01, 0.1, 0.5}) {
      for (double speed : {0.2, 5.0, 40.0}) {
        SCOPED_TRACE(testing::Message() << masses[0] << " and " << masses[1]
                                        << " gap " << gap << " at " << speed);
        const Quaterniond attitude(AngleAxisd(0.1, Vector3d::UnitY()));
        Put(1, {9.45 - gap, 0.1, -100});
        Put(0, {8.2 - gap, 0, -100}, {speed, 0, 0}, {0, 0, 0}, attitude);
        double energy = Energy(0, {0, 0, 0});
        const int steps = static_cast<int>((0.5 + 2.0 / speed) / kStep);
        for (int step = 0; step < steps; ++step) {
          Fly(kStep);
          const double now = Energy(0, {0, 0, 0}) + Energy(1, {0, 0, 0});
          ASSERT_LT(now, 1.001 * energy + 0.02 * masses[0]) << step;
          energy = std::min(energy, now);
          ASSERT_LT(Place(1).x(), 9.6) << step;
          ASSERT_LT(Place(0).x(), Place(1).x() - 0.8) << step;
        }
        EXPECT_LT(Speed(0).x(), 0.05) << "It cannot go on";
      }
    }
  }
}

// Racing drones that hit each other turn a lot in every step
TEST_F(RobotsThatMeet, WinNoEnergyIfTheyAreSmallAndFast) {
  constexpr double kSize = 0.3;
  Load({0.5, 0.5}, -1, -1, nlohmann::json::array(), kSize);
  SetBodies(kSize * Vector3d(0.3, 0.2, 0.1));
  for (int i : {0, 1}) GetEnvironment(i).env_info.gravity.setZero();
  double reach = 0.0;
  for (const Vector3d& point : shapes_[0].points)
    reach = std::max(reach, point.norm());
  EXPECT_LT(reach, 0.15);

  std::mt19937 random(1);
  std::uniform_real_distribution<double> any(-1.0, 1.0);
  const auto get_any = [&]() {
    const double x = any(random), y = any(random), z = any(random);
    return Vector3d(x, y, z);
  };
  const auto get_energy = [&]() {
    return Energy(0, {0, 0, 0}) + Energy(1, {0, 0, 0});
  };
  int met = 0;
  for (int scene = 0; scene < 300; ++scene) {
    const double speed = 45.0 + 15.0 * any(random);  // m/s
    SCOPED_TRACE(testing::Message() << "scene " << scene << ", " << speed);
    const Vector3d way = get_any().normalized();
    for (int i : {0, 1}) {
      const Vector3d place = Vector3d(0, 0, -100) + i * way;
      const Vector3d axis = get_any().normalized();
      const Quaterniond attitude(AngleAxisd(3.0 * any(random), axis));
      Put(i, place, (0.5 - i) * speed * way, 20.0 * get_any(), attitude);
      robots_[i]->DrainStepEvents();
    }
    double energy = get_energy();
    for (int step = 0; step < 100; ++step) {
      Fly(kStep);
      ASSERT_LT(get_energy(), 1.02 * energy) << step;
      energy = std::min(energy, get_energy());
    }
    EXPECT_GT(Room(0, 1), 0.0) << "They do not stay in each other";
    met += robots_[0]->DrainStepEvents().empty() ? 0 : 1;
  }
  EXPECT_GT(met, 250);
}

// The ground holds the light one while the heavy one comes down on it. In these
// scenes there is no push that keeps all of them out of each other.
TEST_F(RobotsThatMeet, WinNoEnergyUnderAHeavyOne) {
  Load({1, 10});
  AddBox("Floor", {-90, -90, 0}, {90, 90, 1});
  SetBodies({0.3, 0.2, 0.1});
  struct Start {
    Vector3d place, turn, speed, spin;
  };
  const std::vector<Start> starts{{{0.32, 0.14, -0.7},
                                   {0.15, 0.27, 0.2},
                                   {1.71, 0.85, 4.75},
                                   {0.64, -0.89, -1.71}},
                                  {{-0.08, -0.09, -0.7},
                                   {0.01, -0.11, -0.09},
                                   {-0.84, -1.09, 1.03},
                                   {0.61, 1.56, -0.63}},
                                  {{0.03, 0.02, -0.7},
                                   {-0.06, 0.1, -0.14},
                                   {1.77, 1.25, 1.23},
                                   {-0.87, -0.92, 1.51}},
                                  {{0.16, -0.03, -0.7},
                                   {-0.19, -0.29, 0.27},
                                   {-1.53, -0.95, 1.05},
                                   {1.1, -1.88, -0.62}},
                                  {{-0.1, 0, -0.7},
                                   {0.02, -0.49, 0.03},
                                   {-0.58, -0.33, 0.84},
                                   {-1.8, 0.13, -1.24}},
                                  {{0.03, -0.1, -0.7},
                                   {0.04, 0.12, -0.19},
                                   {1.66, -1.18, 1.55},
                                   {0.73, -0.81, 0.42}},
                                  {{0.11, 0.22, -0.7},
                                   {-0.05, 0.32, 0.15},
                                   {-1.08, 0.73, 3.57},
                                   {0.71, 0.44, -1.06}},
                                  {{-0.24, 0.12, -0.7},
                                   {0.04, -0.02, 0.03},
                                   {-1.02, -1.49, 1.83},
                                   {-1.27, -1.51, -1.67}},
                                  {{0.26, -0.03, -0.7},
                                   {-0.23, 0.27, 0.09},
                                   {1.39, -1.28, 3.97},
                                   {0.13, 0.21, 1.79}},
                                  {{-0.15, -0.02, -0.7},
                                   {-0.02, -0.03, -0.08},
                                   {0.77, -1.61, 1.33},
                                   {-0.94, 1.55, 0.09}}};
  const auto get_energy = [&]() {
    double energy = 0.0;
    for (int i : {0, 1})
      energy += Energy(i, {0, 0, 0}) - Mass(i) * kGravity * Place(i).z();
    return energy;
  };
  for (const Start& start : starts) {
    SCOPED_TRACE(start.speed.transpose());
    Put(1, {50, 50, -1});
    Put(0, {0, 0, -0.102});
    Fly(0.09);
    const Quaterniond attitude(
        AngleAxisd(start.turn.norm(), start.turn.normalized()));
    Put(1, start.place, start.speed, start.spin, attitude);
    double energy = get_energy();
    for (int step = 0; step < 300; ++step) {
      Fly(kStep);
      EXPECT_LT(get_energy(), 1.02 * energy) << step;
      energy = std::min(energy, get_energy());
    }
    EXPECT_GT(Room(0, 1), -0.001) << "They do not stay in each other";
  }
}

// One stands on the ground and another one flies into its side
TEST_F(RobotsThatMeet, PushOneThatStands) {
  Load({1, 1});
  AddBox("Floor", {-90, -90, 0}, {90, 90, 1});
  SetBodies({0.5, 0.5, 0.2});
  Put(0, {0, 0, -0.21});
  Put(1, {-60, 0, -0.5});
  GetEnvironment(1).env_info.gravity.setZero();
  Fly(1.0);
  ASSERT_EQ(Speed(0).norm(), 0.0) << "It stands";
  const double start = Place(0).x();
  Put(1, {-1.5, 0, -0.3}, {5, 0, 0});
  Fly(0.3);
  EXPECT_GT(Speed(0).x(), 1.0) << "It slides";
  EXPECT_GT(robots_[0]->DrainStepEvents().size(), 0u);
  Put(1, {-60, 0, -0.5});
  Fly(3.0);
  EXPECT_EQ(Speed(0).norm(), 0.0) << "It stands again";
  EXPECT_GT(Place(0).x(), start + 0.3);
  EXPECT_LT(Place(0).x(), start + 3.0);
}

// One that starts landed is held at its place, but only until it is hit
TEST_F(RobotsThatMeet, PushOneThatHasLanded) {
  Load({1, 1}, -1, 0);
  SetBodies({0.5, 0.5, 0.2});
  const Vector3d start = Place(0);
  Put(1, start - Vector3d(2.5, 0, 0));
  Fly(0.3);
  ASSERT_EQ(Place(0), start);
  Put(1, start - Vector3d(1.5, 0, 0), {5, 0, 0});
  Fly(0.3);
  EXPECT_GT(Speed(0).x(), 2.0);
  EXPECT_NEAR(Speed(0).x() + Speed(1).x(), 5.0, 1e-3);
}

// Nobody can push robots with wheels, because they do not look for obstacles
// themselves. But they push others.
TEST_F(RobotsThatMeet, CannotPushARover) {
  Load({1, 1}, 1);
  SetBodies({0.5, 0.5, 0.2});
  for (int i : {0, 1}) GetEnvironment(i).env_info.gravity.setZero();
  Put(0, {0, 0, -100});
  Put(1, {1.5, 0, -100}, {-4, 0, 0});
  for (int step = 0; step < 170; ++step) {
    Fly(kStep);
    ASSERT_GT(Room(0, 1), 0.0) << step;
  }
  EXPECT_LT(Speed(0).x(), -4.0);
  EXPECT_NEAR(Speed(1).x(), -4.0, 1e-3);
  const auto events = robots_[0]->DrainStepEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["object_name"], "Drone2");
}

// Somebody who is put to another place was never between both
TEST_F(RobotsThatMeet, AreNotHitByOneThatIsPutElsewhere) {
  Load({1, 1});
  SetBodies({0.5, 0.5, 0.2});
  Put(0, {0, 0, -100});
  Put(1, {-3, 0, -100});
  Fly(0.03);
  Put(1, {3, 0, -100});
  Fly(0.3);
  EXPECT_FALSE(robots_[0]->GetCollisionInfo().has_collided);
  EXPECT_NEAR(Speed(0).x(), 0.0, 1e-6);
}

// Two that start at the same place, as in a scene where nobody has moved them
TEST_F(RobotsThatMeet, PartIfTheyStartInEachOther) {
  Load({1, 1});
  SetBodies({0.5, 0.5, 0.2});
  const Quaterniond level = Quaterniond::Identity();
  const Quaterniond tilted(AngleAxisd(0.7, Vector3d(1, 0.4, 0).normalized()));
  const Vector3d corner(0.5, 0.5, 0.2);
  const Quaterniond stands_on_corner =
      Quaterniond::FromTwoVectors(corner, Vector3d::UnitZ());
  const double deep_in = 0.2 + corner.norm() - 0.06;
  struct Scene {
    Quaterniond attitude_a, attitude_b;
    Vector3d from_a_to_b;
  };
  for (const Scene& scene : {Scene{level, level, {0.1, 0.05, -0.3}},
                             Scene{level, tilted, {0.1, 0.05, -0.3}},
                             Scene{tilted, level, {0.1, 0.05, -0.3}},
                             Scene{level, stands_on_corner, {0, 0, -deep_in}},
                             Scene{stands_on_corner, level, {0, 0, deep_in}}}) {
    SCOPED_TRACE(testing::Message()
                 << scene.attitude_a.w() << " " << scene.attitude_b.w());
    const Vector3d place(0, 0, -100);
    Put(0, place, {0, 0, 0}, {0, 0, 0}, scene.attitude_a);
    Put(1, place + scene.from_a_to_b, {0, 0, 0}, {0, 0, 0}, scene.attitude_b);
    const double depth = -Room(0, 1);
    ASSERT_GT(depth, 0.05);
    double time = 0.0;
    for (; Room(0, 1) < 0.0 && time < 3.0; time += kStep) Fly(kStep);
    // They part slowly, and a bit faster if they turn meanwhile
    EXPECT_GT(depth / time, 0.29);
    EXPECT_LT(depth / time, 0.36);
    EXPECT_LT((Speed(0) - Speed(1)).norm(), 1.0);
  }
}

TEST_F(RobotsThatMeet, StillDoAfterTheObstaclesWereCleared) {
  Load({1, 1});
  SetBodies({0.5, 0.5, 0.2});
  world_.ClearObstacles();
  Put(0, {0, 0, -100}, {5, 0, 0});
  Put(1, {1.5, 0, -100});
  Fly(0.6);
  EXPECT_GT(Speed(1).x(), 2.0);

  Load({1, 1}, 0);  // the same for a rover
  SetBodies({0.5, 0.5, 0.2});
  for (int i : {0, 1}) GetEnvironment(i).env_info.gravity.setZero();
  world_.ClearObstacles();
  Put(0, {0, 0, -100}, {5, 0, 0});
  Put(1, {1.5, 0, -100});
  Fly(0.6);
  EXPECT_GT(Speed(1).x(), 5.0);
}

// The one who does not touch anybody flies as if it was alone
TEST_F(RobotsThatMeet, ChangeNothingForOthers) {
  std::vector<Kinematics> ends;
  for (int count : {1, 3}) {
    Load(std::vector<double>(count, 1.0));
    SetBodies({0.5, 0.5, 0.2});
    Put(0, {0, 0, -100}, {5, 1, 0}, {1, 2, 3});
    if (count > 1) Put(1, {2, 0, -97.5}, {-1, 0, 0});
    if (count > 2) Put(2, {-3, 0, -100}, {5, 1, 0});
    Fly(1.5);
    EXPECT_FALSE(robots_[0]->GetCollisionInfo().has_collided);
    ends.push_back(robots_[0]->GetKinematics());
  }
  EXPECT_EQ(ends[0].pose.position, ends[1].pose.position);
  EXPECT_EQ(ends[0].pose.orientation.coeffs(),
            ends[1].pose.orientation.coeffs());
  EXPECT_EQ(ends[0].twist.linear, ends[1].twist.linear);
}

// Somebody walks into two of them at a wall and goes on. Then there is not
// enough room for all, so they stay where they are and get out behind.
TEST_F(RobotsThatMeet, AreNotThrownAwayWhereTheyAreSqueezed) {
  std::mt19937 random(1);
  std::uniform_real_distribution<double> any(-1.0, 1.0);
  const auto person =
      MakePerson({0, 4, 8}, {-3, 3, -3}, {99.1, 99.1, 99.1});  // 1.5 m/s
  for (int scene = 0; scene < 12; ++scene) {
    SCOPED_TRACE(scene);
    const double wall = scene % 2 == 0 ? 1.5 : 2.0;  // m to the north
    Load({1, 1}, -1, -1, person);
    AddBox("Floor", {-90, -90, 0}, {90, 90, 1});
    AddBox("Wall", {wall, -90, -5}, {wall + 1, 90, 1});
    SetBodies({0.3, 0.2, 0.1});
    ASSERT_TRUE(
        world_.SetActorBody("Person1", {Box(Vector3d(0.25, 0.25, 0.88))}));
    for (int i : {0, 1}) {
      const double heading = 3.1 * any(random), east = 0.25 * any(random);
      const Quaterniond attitude(AngleAxisd(heading, Vector3d::UnitZ()));
      Put(i, {wall - 1.5 + 0.98 * i, east, -0.103}, {0, 0, 0}, {0, 0, 0},
          attitude);
    }
    ASSERT_GT(Room(0, 1), 0.0);
    double fastest = 0.0;
    for (int step = 0; step < 2600; ++step) {
      Fly(kStep);
      for (int i : {0, 1}) {
        fastest = std::max(fastest, Speed(i).norm());
        ASSERT_LT(Place(i).x(), wall) << step;
        ASSERT_GT(Place(i).z(), -1.5) << step;
      }
      ASSERT_LT(fastest, 6.0) << step;
    }
    EXPECT_GT(fastest, 1.0);
    EXPECT_GT(Room(0, 1), -0.005) << "They do not stay in each other";
  }
}

// People and all others who move on their own path go on whatever is there
TEST_F(RobotsThatMeet, ArePushedByThoseWhoGoTheirOwnWay) {
  Load({1}, -1, -1, MakePerson({0, 4, 8}, {-3, 3, -3}));
  SetBodies({0.5, 0.5, 0.2});
  ASSERT_TRUE(world_.SetActorBody("Person1", {Box({0.25, 0.25, 0.9})}));
  GetEnvironment(0).env_info.gravity.setZero();
  Put(0, {0, 0, -100});
  double nearest = 1.0;
  for (int step = 0; step < 1000; ++step) {
    Fly(kStep);
    const double person = actors_[0]->GetKinematics().pose.position.x();
    nearest = std::min(nearest, Place(0).x() - person - 0.75);
  }
  EXPECT_GT(nearest, 0.0) << "They never get into each other";
  EXPECT_LT(nearest, 0.01) << "They have met";
  EXPECT_GT(Speed(0).x(), 1.49);
  EXPECT_LT(Speed(0).x(), 1.8);
  const auto events = robots_[0]->DrainStepEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0]["object_name"], "Person1");
}

// One stands on the other one, so both already push each other when somebody
// walks or drives into them
TEST_F(RobotsThatMeet, ArePushedByThoseWhoGoTheirOwnWayWhereverTheyAre) {
  for (double speed : {1.5, 12.0}) {
    SCOPED_TRACE(speed);
    Load({1, 1}, -1, -1,
         MakePerson({0, 4}, {-1.5, 4 * speed - 1.5}, {99.1, 99.1}));
    AddBox("Floor", {-90, -90, 0}, {90, 90, 1});
    SetBodies({0.5, 0.5, 0.2});
    ASSERT_TRUE(world_.SetActorBody("Person1", {Box({0.25, 0.25, 0.9})}));
    Put(0, {0, 0, -0.201});
    Put(1, {0, 0, -0.602});
    double nearest = 1.0;
    for (int step = 0; step * kStep * speed < 1.5; ++step) {
      Fly(kStep);
      const double person = actors_[0]->GetKinematics().pose.position.x();
      for (int i : {0, 1})
        nearest = std::min(nearest, Place(i).x() - person - 0.75);
    }
    EXPECT_GT(nearest, -0.001) << "They never get into each other";
    EXPECT_LT(nearest, 0.01) << "They have met";
    EXPECT_GT(Speed(0).x(), 0.9 * speed);
    EXPECT_GT(Speed(1).x(), 0.9 * speed);
  }
}

TEST_F(RobotsThatMeet, BounceOffThoseWhoGoTheirOwnWay) {
  Load({1}, -1, -1, MakePerson({0, 1}, {0, 0}));
  SetBodies({0.5, 0.5, 0.2});
  // Its body gets smaller after the first step. Then it has two solids, of which
  // only the second one is in the way.
  ASSERT_TRUE(world_.SetActorBody("Person1", {Box({3, 3, 3})}));
  Put(0, {9, 0, -100});
  Fly(kStep);
  ASSERT_TRUE(
      world_.SetActorBody("Person1", {{{0, 0, 5}}, Box({0.25, 0.25, 0.9})}));
  GetEnvironment(0).env_info.gravity.setZero();
  Put(0, {5, 0, -100}, {-5, 0, 0});
  EXPECT_NEAR(FlyAndTurnBack(1.2), 0.75, 0.01);
  EXPECT_GT(Speed(0).x(), 0.4);
  EXPECT_EQ(actors_[0]->GetKinematics().pose.position.x(), 0.0f);
}

// Nobody is in the way of those who are somewhere else all of a sudden
TEST_F(RobotsThatMeet, AreNotHitByThoseWhoJump) {
  // Its path ends above the robot and starts again below it
  const auto starts_again =
      MakePerson({0, 0.1, 0.2, 0.3}, {0, 3, 3, 0}, {0.27, 0.27, -0.27, -0.27});
  // Its path gets to the other side within a step
  const auto is_too_fast = MakePerson({0, 0.15, 0.153, 0.3}, {-3, -3, 3, 3});
  for (const auto& person : {starts_again, is_too_fast}) {
    Load({1}, -1, -1, person);
    SetBodies({0.1, 0.1, 0.1});
    ASSERT_TRUE(world_.SetActorBody("Person1", {Box({0.05, 0.05, 0.05})}));
    GetEnvironment(0).env_info.gravity.setZero();
    Put(0, {0, 0, -100});
    Fly(1.0);
    EXPECT_EQ(robots_[0]->DrainStepEvents().size(), 0u);
    EXPECT_EQ(Place(0), Vector3d(0, 0, -100));
  }
}

// The simulator does not know the body of an actor until somebody tells it
TEST_F(RobotsThatMeet, FlyThroughActorsWithoutABody) {
  Load({1}, -1, -1, MakePerson({0, 1}, {0, 0}));
  SetBodies({0.5, 0.5, 0.2});
  EXPECT_FALSE(world_.SetActorBody("Person2", {Box({0.25, 0.25, 0.9})}));
  EXPECT_FALSE(world_.SetActorBody("Person1", {}));
  auto broken = Box({0.25, 0.25, 0.9});
  broken[3].z() = NAN;
  EXPECT_FALSE(world_.SetActorBody("Person1", {broken}));
  GetEnvironment(0).env_info.gravity.setZero();
  Put(0, {2, 0, -100}, {-5, 0, 0});
  Fly(0.6);
  EXPECT_EQ(robots_[0]->DrainStepEvents().size(), 0u);
  EXPECT_NEAR(Speed(0).x(), -5.0, 1e-6);
}

// They are where they were when the ray started. That is so also for a robot
// that nobody can meet.
TEST_F(RobotsThatMeet, AreSeenBySensors) {
  Load({1}, -1, -1, MakePerson({0, 1, 2}, {0, 4, 0}));
  SetBodies({0.5, 0.5, 0.2});
  ASSERT_TRUE(world_.SetActorBody("Person1", {Box({0.25, 0.25, 0.9})}));
  GetEnvironment(0).env_info.gravity.setZero();
  Put(0, {5, 3, -100}, {-10, 0, 0});
  Fly(0.3);

  projectairsim::Surroundings surroundings;
  world_.ShowTo(&surroundings);
  projectairsim::HiddenThings hidden;
  projectairsim::Ray ray;
  ray.farthest = 50.0;
  Vector3d movement;
  const auto look = [&](const std::string& expected, double still_to_come) {
    ray.still_to_come = still_to_come;
    const auto hit = surroundings.Look({ray}, &hidden)[0];
    EXPECT_EQ(surroundings.GetThings().GetName(hit.thing), expected);
    if (hit.thing >= 0) EXPECT_GT(hit.reflectivity, 0.0f);
    movement = hit.movement.cast<double>();
    return hit.distance;
  };
  const Vector3d north = Vector3d::UnitX();
  ray.from = {-10, 0, -100};
  EXPECT_NEAR(look("Person1", 0.0), 10 + 1.2 - 0.25, 1e-4);
  EXPECT_LT((movement - 4 * kStep * north).norm(), 1e-4);
  EXPECT_NEAR(look("Person1", 1.0), 10 + 1.2 - 0.25 - 4 * kStep, 1e-4);
  EXPECT_NEAR(look("Person1", 0.5), 10 + 1.2 - 0.25 - 2 * kStep, 1e-4);

  ray.from = {-10, 3, -100};
  double to_robot = 50.0;
  Vector3d normal;
  ASSERT_TRUE(FindEntry(shapes_[0], ray.from - Vector3d(2, 3, -100), north,
                        &to_robot, &normal));
  EXPECT_NEAR(look("Drone1", 0.0), to_robot, 1e-4);
  EXPECT_LT((movement + 10 * kStep * north).norm(), 1e-4);
  EXPECT_NEAR(look("Drone1", 1.0), to_robot + 10 * kStep, 1e-4);

  // Somebody has just put it there, so it was never on the way
  Put(0, {8, 3, -100});
  EXPECT_NEAR(look("Drone1", 0.0), to_robot + 6, 1e-4);
  EXPECT_EQ(movement, Vector3d::Zero());
  EXPECT_NEAR(look("Drone1", 1.0), to_robot + 6, 1e-4);
  hidden = projectairsim::HiddenThings({"Drone1"});
  EXPECT_EQ(look("", 0.0), 50.0);

  // While it turns, its sides move, too
  const Vector3d middle(8, 3, -100);
  Put(0, middle, Vector3d::Zero(), {0, 0, 100});
  Fly(kStep);
  ASSERT_GT(Turned(0)(1, 0), 0.2);
  hidden = projectairsim::HiddenThings();
  const Vector3d place = ray.from + look("Drone1", 0.0) * north;
  const Vector3d on_robot = Turned(0).transpose() * (place - Place(0));
  EXPECT_LT((movement - (place - middle - on_robot)).norm(), 1e-3);
  EXPECT_LT(movement.y(), -0.05);

  // From inside its body it does not see itself
  hidden = projectairsim::HiddenThings();
  ray.from = Place(0);
  EXPECT_EQ(look("", 0.0), 50.0);

  // So fast that it gets out of its old place within one step
  const Vector3d start(5, 3, -100);
  Put(0, start, {1000, 0, 0});
  Fly(kStep);
  const Vector3d end = Place(0);
  ASSERT_GT(end.x(), start.x() + 2.0);
  ray.direction = Vector3d::UnitZ();
  for (const double aside : {-0.4, 0.4}) {
    ray.from = start + Vector3d(aside, 0, -10);
    look("Drone1", 1.0);
    look("", 0.0);
    ray.from = end + Vector3d(aside, 0, -10);
    look("Drone1", 0.0);
    look("", 1.0);
  }
}

// The body of those who belong to a world is that of their model
TEST_F(RobotsThatMeet, HitThePeopleOfAWorld) {
  Load({1}, -1, -1, MakePerson({0, 1}, {0, 0}));
  SetBodies({0.5, 0.5, 0.2});
  projectairsim::GeneratedWorld world;
  world.models.resize(2);
  world.models[1].solids.push_back({{{0, 0, -0.8}, {0, 0, 0.8}}, 0.25});
  world.movers.resize(1);
  world.movers[0].name = "Person1";
  world.movers[0].model = 1;
  world_.SetWorld(std::make_shared<projectairsim::GeneratedWorld>(world));
  GetEnvironment(0).env_info.gravity.setZero();
  for (int i = 0; i < 2; ++i) {
    Put(0, {2, 0, -100}, {-5, 0, 0});
    EXPECT_NEAR(FlyAndTurnBack(0.6), 0.75, 0.01);
    EXPECT_GT(Speed(0).x(), 0.4);
    const auto events = robots_[0]->DrainStepEvents();
    ASSERT_EQ(events.size(), 1u);
    EXPECT_EQ(events[0]["object_name"], "Person1");
    world_.ClearObstacles();  // they stay
  }

  // Sensors do not see this simple body, because the world shows its people
  // with arms and legs
  projectairsim::Surroundings surroundings;
  world_.ShowTo(&surroundings);
  projectairsim::HiddenThings hidden({"Drone1"});
  projectairsim::Ray ray;
  ray.from = {-10, 0, -100};
  ray.farthest = 50.0;
  EXPECT_EQ(surroundings.Look({ray}, &hidden)[0].thing, -1);
}
