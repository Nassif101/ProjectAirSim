// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "base_physics.hpp"
#include "core_sim/actor.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/simulator.hpp"
#include "gtest/gtest.h"
#include "physics_world.hpp"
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

  void Put(const projectairsim::Vector3& position,
           const projectairsim::Quaternion& orientation =
               projectairsim::Quaternion::Identity()) {
    projectairsim::Kinematics kinematics;
    kinematics.pose.position = position;
    kinematics.pose.orientation = orientation;
    kinematics.twist = projectairsim::Kinematics().twist;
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
  EXPECT_NEAR(info.impact_point.z(), 0.0f, 0.02f);
  EXPECT_NEAR(info.position.z(), -0.051f, 0.02f);
  EXPECT_NEAR(info.time_stamp * 1e-9, std::sqrt(2 * 0.95 / 9.81), 0.01);
  const auto events = robot_->DrainStepEvents();
  ASSERT_EQ(events.size(), 1) << "Bounces belong to the same touch";
  EXPECT_EQ(events[0]["object_name"], "Floor");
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

TEST_F(RobotAmongObstacles, HasTheSizeOfItsBodyIfNobodyTellsItsShape) {
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1", {}));
  Put({0, 0, -0.3f});
  Fly(2.0);
  EXPECT_NEAR(Height(), 0.5 * 0.04 + 0.001, 5e-4);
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
  std::string config = physics_test_config;
  const std::string before = "\"name\": \"Drone1\",";
  config.replace(config.find(before), before.size(),
                 before + " \"start-landed\": true,");
  Load(config);
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  ASSERT_TRUE(world_.SetRobotBody("Drone1",
                                  Box({-0.2, -0.2, -0.05}, {0.2, 0.2, 0.05})));
  const double height = Height();
  Fly(1.0);
  EXPECT_EQ(Height(), height) << "Should not fall";
  Put({0, 0, -1});
  Fly(1.0);
  EXPECT_NEAR(Height(), 0.051, 5e-4) << "Somebody moved it, so it should fall";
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

TEST_F(RobotAmongObstacles, NeedsReportsIfItDoesNotKnowThem) {
  world_.GetObstacles().Add("Floor", Box({-9, -9, 0}, {9, 9, 1}));
  EXPECT_FALSE(world_.SetRobotBody("Somebody else", {}));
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
