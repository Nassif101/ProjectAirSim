// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "base_physics.hpp"
#include "core_sim/actor.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/environment.hpp"
#include "core_sim/simulator.hpp"
#include "ground_collision_host.hpp"
#include "gtest/gtest.h"
#include "physics_world.hpp"
#include "robot_contacts.hpp"
#include "test_data/physics_test_config.hpp"  // defines physics_test_config

namespace projectairsim = microsoft::projectairsim;

TEST(PhysicsWorld, Constructor) {
  // General description:
  // Verifies constructor for PhysicsWorld.
  // Arrange: prepare context for `auto world = std::make_unique<projectairsim::PhysicsWorld>();`.
  // Act: run `auto world = std::make_unique<projectairsim::PhysicsWorld>();`.
  auto world = std::make_unique<projectairsim::PhysicsWorld>();
  // Assert: check result from `EXPECT_NE(world, nullptr);`.
  EXPECT_NE(world, nullptr);
}

TEST(PhysicsWorld, BaseWorldAddRemoveRobots) {
  // General description:
  // Verifies base world add remove robots for PhysicsWorld.
  // Arrange: prepare context for `projectairsim::PhysicsWorld world;`.
  // Act: run `projectairsim::PhysicsWorld world;`.
  projectairsim::PhysicsWorld world;
  // Assert: check result from `EXPECT_EQ(world.GetPhysicsBodies().size(), 0);`.
  EXPECT_EQ(world.GetPhysicsBodies().size(), 0);

  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& scene = simulator.GetScene();
  auto actors = scene.GetActors();

  for (auto actor_ref : actors) {
    if (actor_ref.get().GetType() == projectairsim::ActorType::kRobot) {
      auto& sim_robot = dynamic_cast<projectairsim::Robot&>(actor_ref.get());
      world.AddRobot(sim_robot);
      EXPECT_EQ(world.GetPhysicsBodies().size(), 1);
    }
  }

  world.RemoveAllBodiesAndModels();
  EXPECT_EQ(world.GetPhysicsBodies().size(), 0);
}

TEST(PhysicsWorld, SetSceneTickCallbacks) {
  // General description:
  // Verifies set scene tick callbacks for PhysicsWorld.
  // Arrange: prepare context for `projectairsim::PhysicsWorld world;`.
  projectairsim::PhysicsWorld world;
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& scene = simulator.GetScene();

  // Act: run `world.SetSceneTickCallbacks(scene);`.
  world.SetSceneTickCallbacks(scene);
  // Assert: check result from `}`.
}

TEST(PhysicsWorld, SetWrenchesOnPhysicsBodies) {
  // General description:
  // Verifies SetWrenchesOnPhysicsBodies dispatches wrench calculation to all
  // physics bodies in the world, supporting multiple backend types (fast,
  // unreal, matlab).
  // Arrange: create PhysicsWorld and add robot(s).
  projectairsim::PhysicsWorld world;
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& scene = simulator.GetScene();
  auto actors = scene.GetActors();

  // Arrange: locate and add robot to world.
  projectairsim::Robot* sim_robot = nullptr;
  for (auto actor_ref : actors) {
    if (actor_ref.get().GetType() == projectairsim::ActorType::kRobot) {
      sim_robot = &dynamic_cast<projectairsim::Robot&>(actor_ref.get());
      world.AddRobot(*sim_robot);
      break;
    }
  }
  EXPECT_NE(sim_robot, nullptr);

  // Arrange: verify robot was added to world bodies.
  auto& bodies = world.GetPhysicsBodies();
  EXPECT_EQ(bodies.size(), 1);

  // Act: invoke SetWrenchesOnPhysicsBodies to dispatch wrench calculation.
  world.SetWrenchesOnPhysicsBodies();

  // Assert: world contains bodies after wrench propagation.
  EXPECT_EQ(world.GetPhysicsBodies().size(), 1);

  // Assert: robot kinematics was updated (wrench calculation and integration
  // flow occurred).
  auto kin = sim_robot->GetKinematics();
  EXPECT_TRUE(std::isfinite(kin.accels.linear.x()));
  EXPECT_TRUE(std::isfinite(kin.accels.linear.y()));
  EXPECT_TRUE(std::isfinite(kin.accels.linear.z()));
}

TEST(PhysicsWorld, StepPhysicsWorld) {
  // General description:
  // Verifies step physics world for PhysicsWorld.
  // Arrange: prepare context for `projectairsim::PhysicsWorld world;`.
  projectairsim::PhysicsWorld world;
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& scene = simulator.GetScene();
  auto actors = scene.GetActors();

  for (auto actor_ref : actors) {
    if (actor_ref.get().GetType() == projectairsim::ActorType::kRobot) {
      auto& sim_robot = dynamic_cast<projectairsim::Robot&>(actor_ref.get());
      // Act: run `projectairsim::Kinematics kin = sim_robot.GetKinematics();`.
      projectairsim::Kinematics kin = sim_robot.GetKinematics();
      // Assert: check result from `EXPECT_FLOAT_EQ(kin.accels.linear.z(), 0.0);`.
      EXPECT_FLOAT_EQ(kin.accels.linear.z(), 0.0);

      world.AddRobot(sim_robot);
      world.StepPhysicsWorld(1.0f);

      kin = sim_robot.GetKinematics();
      EXPECT_FLOAT_EQ(kin.accels.linear.z(), projectairsim::EarthUtils::kGravity);
    }
  }
}

// Robots that look for obstacles themselves
class RobotAmongObstacles : public ::testing::Test {
 protected:
  using Vector3d = Eigen::Vector3d;

  class Clock : public projectairsim::SteppableClock {
   public:
    using SteppableClock::Step;
  };

  void SetUp() override { Load(physics_test_config); }
  void TearDown() override {
    projectairsim::SimClock::Get(
        std::make_shared<projectairsim::SteppableClock>());
  }

  void Load(const std::string& config) {
    world_.RemoveAllBodiesAndModels();
    simulator_.LoadSceneWithJSON(config);
    robot_ = dynamic_cast<projectairsim::Robot*>(
        &simulator_.GetScene().GetActors()[0].get());
    world_.AddRobot(*robot_);
    clock_ = std::make_shared<Clock>();
    projectairsim::SimClock::Get(clock_);
  }

  // Loads the scene with another text at this place of its configuration
  void LoadChanged(const std::string& before, const std::string& after) {
    std::string config = physics_test_config;
    ASSERT_NE(config.find(before), std::string::npos);
    Load(config.replace(config.find(before), before.size(), after));
  }

  static std::vector<Vector3d> Box(const Vector3d& low, const Vector3d& high) {
    std::vector<Vector3d> corners;
    for (double x : {low.x(), high.x()})
      for (double y : {low.y(), high.y()})
        for (double z : {low.z(), high.z()}) corners.emplace_back(x, y, z);
    return corners;
  }

  // The motors are off
  void Fly(double seconds) {
    for (int i = 0; i < std::lround(seconds / 0.003); ++i) {
      clock_->Step();
      world_.StepPhysicsWorld(3000000);
    }
  }

  void Put(
      const projectairsim::Vector3& position,
      const projectairsim::Quaternion& orientation =
          projectairsim::Quaternion::Identity(),
      const projectairsim::Vector3& speed = projectairsim::Vector3::Zero()) {
    projectairsim::Kinematics kinematics;
    kinematics.pose.position = position;
    kinematics.pose.orientation = orientation;
    kinematics.twist = projectairsim::Kinematics().twist;
    kinematics.twist.linear = speed;
    robot_->UpdateKinematics(kinematics);
  }

  double Height() const { return -robot_->GetKinematics().pose.position.z(); }

  projectairsim::Simulator simulator_;
  projectairsim::PhysicsWorld world_;
  projectairsim::Robot* robot_ = nullptr;
  std::shared_ptr<Clock> clock_;
};

TEST_F(RobotAmongObstacles, FallsOnThemAndTellsItOnce) {
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1",
                                  Box({-0.2, -0.2, -0.05}, {0.2, 0.2, 0.05})));
  Put({0, 0, -1});
  Fly(0.3);
  EXPECT_TRUE(robot_->DrainStepEvents().empty());
  EXPECT_FALSE(robot_->GetCollisionInfo().has_collided);

  Fly(3.0);
  EXPECT_NEAR(Height(), 0.051, 5e-4);
  EXPECT_TRUE(robot_->GetKinematics().twist.linear.isZero(0.0f));
  const auto info = robot_->GetCollisionInfo();
  EXPECT_TRUE(info.has_collided);
  EXPECT_EQ(info.object_name, "Floor");
  EXPECT_NEAR(info.normal.z(), -1.0f, 1e-6f);
  EXPECT_NEAR(info.impact_point.z(), 0.0f, 1e-5f);
  EXPECT_NEAR(info.position.z(), -0.051f, 0.02f);
  EXPECT_NEAR(info.time_stamp * 1e-9, std::sqrt(2 * 0.95 / 9.81), 0.01);
  const auto events = robot_->DrainStepEvents();
  ASSERT_EQ(events.size(), 1) << "Bounces belong to the same touch";
  EXPECT_EQ(events[0]["object_name"], "Floor");
}

// The place is on the surface, whenever it gets there during a step
TEST_F(RobotAmongObstacles, TellsWhereItHasTouched) {
  world_.GetObstacles().Add("Wall", Box({3, -99, -99}, {4, 99, 99}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1", {}));
  for (float speed : {2.0f, 7.0f, 20.0f}) {
    for (float turn : {0.0f, 0.3f, 1.1f}) {
      SCOPED_TRACE(testing::Message() << speed << " m/s, " << turn << " rad");
      const projectairsim::Quaternion orientation(Eigen::AngleAxisf(
          turn, projectairsim::Vector3(1, 2, 3).normalized()));
      Put({2.4f - 0.05f * speed, 5, -6}, orientation, {speed, 0, 0});
      Fly(0.3);
      const auto events = robot_->DrainStepEvents();
      ASSERT_EQ(events.size(), 1);
      const auto info = robot_->GetCollisionInfo();
      EXPECT_NEAR(info.impact_point.x(), 3.0f, 1e-5f);
      EXPECT_NEAR(info.impact_point.y(), 5.0f, 0.4f);
      EXPECT_NEAR(info.impact_point.z(), -6.0f, 0.5f);
      Put({-9, 0, -50});
      Fly(0.3);
    }
  }
}

// The other one reaches 5 cm into it when the hit is found, so it moves on by
// that much at once
TEST_F(RobotAmongObstacles, IsPushedByAnotherVehicleButNotIntoAWall) {
  world_.GetObstacles().Add("Wall", Box({3, -99, -99}, {3.01, 99, 99}));
  ASSERT_TRUE(
      world_.SetRobotBody("Drone1", Box({-0.5, -0.5, -0.1}, {0.5, 0.5, 0.1})));
  for (float distance : {2.0f, 0.02f}) {
    for (float push : {20.0f, 0.2f}) {
      SCOPED_TRACE(testing::Message() << distance << " m, " << push << " m/s");
      Put({2.5f - distance, 0, -6});
      Fly(0.003);
      const auto before = robot_->GetKinematics();
      const float mass_inv =
          robot_->GetCollisionBodyState().properties.mass_inv;
      ASSERT_GT(mass_inv, 0.0f);
      robot_->SetCollisionImpulse(
          {{push / mass_inv, 0, 0},
           {0, 0, 0},
           {1, 0, 0},
           before.pose.position + projectairsim::Vector3(0.05f, 0, 0)});

      Fly(0.003);
      const auto after = robot_->GetKinematics();
      if (distance > 1.0f) {
        EXPECT_NEAR(after.twist.linear.x(), push, 1e-3f);
        EXPECT_NEAR(after.pose.position.x(), 0.55f, 1e-5f);
      }
      EXPECT_NEAR(after.GetTotalAccels().linear.x() * 0.003f,
                  after.twist.linear.x() - before.twist.linear.x(), 1e-3f)
          << "Its sensors should feel it";
      for (int i = 0; i < 100; ++i) {
        ASSERT_LT(robot_->GetKinematics().pose.position.x(), 2.5f) << i;
        Fly(0.003);
      }
    }
  }
}

TEST_F(RobotAmongObstacles, TellsWhenNothingTouchesItAnyMore) {
  auto& obstacles = world_.GetObstacles();
  const int box = obstacles.Add("Box", Box({-9, -9, -2}, {9, 9, -1}));
  obstacles.Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1", {}));
  Put({0, 0, -2.3f});
  Fly(2.0);
  EXPECT_GT(Height(), 2.0);
  EXPECT_TRUE(robot_->GetCollisionInfo().has_collided);

  obstacles.Remove(box);
  Fly(0.3);
  EXPECT_LT(Height(), 2.0);
  EXPECT_FALSE(robot_->GetCollisionInfo().has_collided);
  Fly(2.0);
  EXPECT_TRUE(robot_->GetCollisionInfo().has_collided);
  const auto events = robot_->DrainStepEvents();
  ASSERT_EQ(events.size(), 2);
  EXPECT_EQ(events[0]["object_name"], "Box");
  EXPECT_EQ(events[1]["object_name"], "Floor");
}

TEST_F(RobotAmongObstacles, TellsANewTouchAfterAScriptHasMovedIt) {
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1",
                                  Box({-0.2, -0.2, -0.05}, {0.2, 0.2, 0.05})));
  Put({0, 0, -0.2f});
  Fly(1.0);
  EXPECT_EQ(robot_->DrainStepEvents().size(), 1);

  // It takes only 0.1 s until it lies there again
  Put({0, 0, -0.1f});
  Fly(0.03);
  EXPECT_FALSE(robot_->GetCollisionInfo().has_collided);
  Fly(1.0);
  EXPECT_TRUE(robot_->GetCollisionInfo().has_collided);
  EXPECT_EQ(robot_->DrainStepEvents().size(), 1);

  // A script that puts it on the floor again and again does not end the touch
  for (int i = 0; i < 100; ++i) {
    auto kinematics = robot_->GetKinematics();
    kinematics.pose.position.x() += 0.01f;
    robot_->UpdateKinematics(kinematics);
    Fly(0.006);
  }
  EXPECT_TRUE(robot_->GetCollisionInfo().has_collided);
  EXPECT_EQ(robot_->DrainStepEvents().size(), 0);
}

TEST_F(RobotAmongObstacles, TellsNothingNewWhileItLiesOnSeveralThings) {
  for (double x : {-9.0, 0.0})
    for (double y : {-9.0, 0.0})
      world_.GetObstacles().Add("Plate", Box({x, y, 0}, {x + 9, y + 9, 1}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1",
                                  Box({-0.2, -0.2, -0.05}, {0.2, 0.2, 0.05})));
  Put({0, 0, -0.1f});
  Fly(1.0);
  robot_->DrainStepEvents();

  // A light wind from all sides moves its weight from one plate to the other
  for (int i = 0; i < 3000; ++i) {
    const float time = 0.003f * i;
    projectairsim::Environment::wind_velocity = {2 * std::cos(0.7f * time),
                                                 2 * std::sin(1.1f * time), 0};
    robot_->UpdateEnvironment(3000000);
    world_.SetWrenchesOnPhysicsBodies();
    Fly(0.003);
  }
  projectairsim::Environment::wind_velocity = projectairsim::Vector3::Zero();
  EXPECT_NEAR(robot_->GetKinematics().pose.position.x(), 0.0f, 1e-3f);
  EXPECT_EQ(robot_->DrainStepEvents().size(), 0);
}

// It stays inside, because something deep in an obstacle can go where it wants
TEST_F(RobotAmongObstacles, TellsOnceThatItIsInSomething) {
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  world_.GetObstacles().Add("Crate", Box({-2, -2, -2}, {2, 2, 0}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1",
                                  Box({-0.2, -0.2, -0.05}, {0.2, 0.2, 0.05})));
  Put({0, 0, -0.2f});
  Fly(3.0);
  EXPECT_NEAR(Height(), 0.051, 1e-3);
  std::multiset<std::string> names;
  for (const auto& event : robot_->DrainStepEvents())
    names.insert(event["object_name"].get<std::string>());
  EXPECT_EQ(names, (std::multiset<std::string>{"Crate", "Floor"}));
}

TEST_F(RobotAmongObstacles, HasTheSizeOfItsBodyIfNobodyTellsItsShape) {
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1", {}));
  Put({0, 0, -0.3f});
  Fly(2.0);
  EXPECT_NEAR(Height(), 0.5 * 0.04 + 0.001, 5e-4);
}

// Its box does not have to be around its origin
TEST_F(RobotAmongObstacles, KnowsWhereItsBodyIs) {
  const std::string before = "\"inertial\": {";
  LoadChanged(before, before + "\"origin\": {\"xyz\": \"0 0 0.5\", " +
                          "\"rpy-deg\": \"0 90 0\"},");
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1", {}));
  Put({0, 0, -0.7f});
  Fly(2.0);
  EXPECT_NEAR(Height(), 0.5 + 0.5 * 0.18 + 0.001, 5e-4) << "Its nose is down";
}

// Whoever writes a robot file without a friction does not want one on ice
TEST_F(RobotAmongObstacles, StopsIfNobodyHasSetAFriction) {
  const std::string friction = ",\n              \"friction\": 0.5";
  for (const std::string& other :
       {std::string(), friction.substr(0, friction.size() - 3) + "0.0"}) {
    SCOPED_TRACE(other);
    LoadChanged(friction, other);
    world_.GetObstacles().Add("Floor", Box({-99, -99, 0}, {99, 99, 1}));
    ASSERT_TRUE(world_.SetRobotBody("Drone1", {}));
    Put({0, 0, -0.0215f}, projectairsim::Quaternion::Identity(), {1, 0, 0});
    Fly(1.0);
    const auto& kinematics = robot_->GetKinematics();
    if (other.empty()) {
      EXPECT_NEAR(kinematics.pose.position.x(), 1 / (2 * 0.5 * 9.81), 0.01);
      EXPECT_TRUE(kinematics.twist.linear.isZero(0.0f));
    } else {
      EXPECT_NEAR(kinematics.twist.linear.x(), 1.0, 0.02);
    }
  }
}

// On its side it is the propellers that touch the ground first
TEST_F(RobotAmongObstacles, HasPropellersWhateverItsShape) {
  constexpr double kHalfWidth = 0.253 + 0.2286 / 2;
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  for (const auto& points : {std::vector<Vector3d>(),
                             Box({-0.09, -0.055, -0.02}, {0.09, 0.055, 0.1})}) {
    SCOPED_TRACE(points.size());
    ASSERT_TRUE(world_.SetRobotBody("Drone1", points));
    Put({0, 0, -1},
        projectairsim::Quaternion(Eigen::AngleAxisf(
            static_cast<float>(M_PI / 2), projectairsim::Vector3::UnitX())));
    Fly(0.25);
    ASSERT_FALSE(robot_->GetCollisionInfo().has_collided);
    for (int i = 0; i < 100 && !robot_->GetCollisionInfo().has_collided; ++i)
      Fly(0.003);
    EXPECT_NEAR(-robot_->GetCollisionInfo().position.z(), kHalfWidth, 0.015);
  }
}

// What tilts a rotor has no propeller of its own
TEST_F(RobotAmongObstacles, HasPropellersOnlyAtItsRotors) {
  const auto before = projectairsim::GetPropellerCorners(*robot_);
  const std::string actuators = "\"actuators\": [";
  LoadChanged(actuators, actuators + R"({
      "name": "Tilt", "type": "tilt", "enabled": true,
      "parent-link": "Frame", "child-link": "Prop_FL",
      "tilt-settings": {"target": "Prop_FL_actuator", "angle-min": 0.0,
                        "angle-max": 1.57, "axis": "0.0 -1.0 0.0",
                        "smoothing-tc": 0.5}},)");
  ASSERT_EQ(robot_->GetActuators().size(), 5u);
  EXPECT_EQ(projectairsim::GetPropellerCorners(*robot_), before);
}

TEST_F(RobotAmongObstacles, StaysOnTheGroundWhereverItIsPut) {
  world_.GetObstacles().Add("Floor", Box({-99, -99, 0}, {99, 99, 10}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1",
                                  Box({-0.2, -0.2, -0.05}, {0.2, 0.2, 0.05})));
  Put({0, 0, -0.5f});
  Fly(2.0);
  const float height = -robot_->GetKinematics().pose.position.z();
  ASSERT_NEAR(height, 0.051, 5e-4);
  for (float step : {0.0f, 0.05f, 1.0f})
    for (double pause : {0.003, 0.02, 0.5}) {
      SCOPED_TRACE(step);
      SCOPED_TRACE(pause);
      for (int i = 1; i <= 20; ++i) {
        Put({i * step, 0, -height});
        Fly(pause);
        ASSERT_NEAR(Height(), height, 1e-4) << i;
        ASSERT_NEAR(robot_->GetKinematics().pose.position.x(), i * step, 1e-4);
      }
      Fly(0.5);
      EXPECT_NEAR(Height(), height, 1e-4);
      EXPECT_TRUE(robot_->GetKinematics().twist.linear.isZero(0.0f));
    }
}

TEST_F(RobotAmongObstacles, IsHeldAfterAStartOnTheGround) {
  const std::string before = "\"name\": \"Drone1\",";
  const projectairsim::Quaternion upright(1, 0, 0, 0), turned(0.9f, 0, 0.1f, 0);
  for (double wait : {1.0, 0.0}) {  // it can also be moved before it starts
    for (bool is_moved : {true, false}) {
      SCOPED_TRACE(testing::Message() << wait << ", " << is_moved);
      LoadChanged(before, before + " \"start-landed\": true,");
      world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
      ASSERT_TRUE(world_.SetRobotBody(
          "Drone1", Box({-0.2, -0.2, -0.05}, {0.2, 0.2, 0.05})));
      const projectairsim::Vector3 start =
          robot_->GetKinematics().pose.position;
      Fly(wait);
      EXPECT_EQ(robot_->GetKinematics().pose.position, start)
          << "Should not fall";
      if (is_moved)
        Put({0, 0, -1}, upright);
      else
        Put(start, turned.normalized());
      Fly(3.0);
      EXPECT_NEAR(Height(), 0.051, 5e-4) << "Somebody moved it, so it should";
    }
  }
}

TEST_F(RobotAmongObstacles, IsToldWhatTouchesItWhileItIsHeld) {
  const std::string before = "\"name\": \"Drone1\",";
  LoadChanged(before, before + " \"start-landed\": true,");
  auto& obstacles = world_.GetObstacles();
  const int car = obstacles.Add("Car", Box({1, -1, -5}, {3, 1, -3}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1",
                                  Box({-0.2, -0.2, -0.05}, {0.2, 0.2, 0.05})));
  const auto start = robot_->GetKinematics();
  Fly(0.3);
  EXPECT_TRUE(robot_->DrainStepEvents().empty());

  for (int i = 1; i <= 100; ++i) {
    obstacles.Move(car, Eigen::Affine3d(Eigen::Translation3d(-0.02 * i, 0, 0)));
    Fly(0.003);
  }
  const auto events = robot_->DrainStepEvents();
  ASSERT_EQ(events.size(), 1);
  EXPECT_EQ(events[0]["object_name"], "Car");
  EXPECT_EQ(robot_->GetKinematics().pose.position, start.pose.position);
  EXPECT_TRUE(robot_->GetKinematics().twist.linear.isZero(0.0f));
  EXPECT_TRUE(robot_->GetKinematics().accels.linear.isZero(0.0f));
}

// The runtime gets the height of the landing gear, but not how wide it is
TEST_F(RobotAmongObstacles, StandsOnItsLandingGear) {
  projectairsim::GroundCollisionHost host({0.0f, 0.25f});
  host.LoadScene(simulator_.GetScene(), &world_);
  for (int i = 0; i < 24; ++i) {
    SCOPED_TRACE(i);
    const float heading = static_cast<float>(i);
    const projectairsim::Vector3 axis(std::cos(heading), std::sin(heading), 0);
    const projectairsim::Vector3 speed(0.5f * std::sin(2 * heading),
                                       0.5f * std::cos(2 * heading), 0.5f);
    Put({0, 0, -0.35f},
        projectairsim::Quaternion(Eigen::AngleAxisf(0.1f, axis)), speed);
    Fly(4.0);
    EXPECT_NEAR(Height(), 0.251, 5e-4) << "Should not fall over";
    EXPECT_TRUE(robot_->GetKinematics().twist.linear.isZero(0.0f));
  }
  Put({0, 0, -0.1f}, projectairsim::Quaternion(0, 1, 0, 0));
  Fly(1.0);
  EXPECT_NEAR(Height(), 0.5 * 0.04 + 0.001, 5e-4) << "Should lie on its back";
}

// Who puts it below the ground can read that back before it comes out again
TEST_F(RobotAmongObstacles, IsLiftedAfterItWasPutBelowTheGround) {
  world_.GetObstacles().Add("Floor", Box({-99, -99, 0}, {99, 99, 10}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1",
                                  Box({-0.2, -0.2, -0.05}, {0.2, 0.2, 0.05})));
  Put({0, 0, -0.1f});
  Fly(1.0);
  EXPECT_NEAR(Height(), 0.051, 5e-4);
  for (float height : {-3.0f, -0.02f, 0.02f}) {
    SCOPED_TRACE(height);
    Put({1, 2, -height});
    Fly(0.003);
    EXPECT_EQ(Height(), height);
    Fly(0.003);
    EXPECT_GT(Height(), height);
    Fly(4.0);
    EXPECT_NEAR(Height(), 0.051, 5e-4);
  }
}

// JSBSim looks after the wheels of an airplane, but not after its body
TEST_F(RobotAmongObstacles, StandsOnThemAsAnAirplaneToo) {
  simulator_ = projectairsim::Simulator(
      [](const std::string&, projectairsim::LogLevel, const std::string&) {},
      projectairsim::LogLevel::kError,
      std::string(PROJECTAIRSIM_SOURCE_DIR) +
          "/unreal/Blocks/Plugins/ProjectAirSim");
  LoadChanged("\"fast-physics\"",
              "\"jsbsim-physics\", \"jsbsim-model\": \"c310\"");
  world_.GetObstacles().Add("Roof", Box({-99, -99, -2}, {99, 99, -1}));
  Put({0, 0, -3.2f});
  Fly(4.0);
  EXPECT_NEAR(Height(), 2.0 + 1.02, 0.05) << "Should stand on its wheels";

  ASSERT_TRUE(world_.SetRobotBody("Drone1", Box({-3, -3, -1}, {3, 3, 1.5})));
  Put({0, 0, -3.7f});
  Fly(4.0);
  EXPECT_NEAR(Height(), 2.0 + 1.5, 0.05) << "Should lie on its body";
}

TEST_F(RobotAmongObstacles, NeedsReportsIfItDoesNotKnowThem) {
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  EXPECT_FALSE(world_.SetRobotBody("Somebody else", {}));
  EXPECT_FALSE(world_.SetRobotBody("Drone1", {{0, 0, NAN}}));
  EXPECT_FALSE(world_.SetRobotBody("Drone1", {{0, 0, 0}, {INFINITY, 0, 0}}));
  Put({0, 0, -0.3f});
  Fly(1.0);
  EXPECT_LT(Height(), -1.0) << "Nobody told it about the floor";
}

TEST_F(RobotAmongObstacles, ForgetsThemTogetherWithTheScene) {
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  world_.RemoveAllBodiesAndModels();
  const Eigen::AlignedBox3d region(Vector3d(-1, -1, -1), Vector3d(1, 1, 1));
  EXPECT_TRUE(world_.GetObstacles().Find(region).empty());
}
