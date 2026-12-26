// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <iterator>
#include <memory>
#include <new>
#include <utility>
#include <vector>

#include "core_sim/actor.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/simulator.hpp"
#include "core_sim/transforms/transform_utils.hpp"
#include "fast_physics.hpp"
#include "gtest/gtest.h"
#include "test_data/physics_test_config.hpp"  // defines physics_test_config

namespace microsoft {
namespace projectairsim {

class TestFastPhysicsBody : public FastPhysicsBody {
 public:
  using FastPhysicsBody::ExternalWrenchEntry;

 public:
  TestFastPhysicsBody() {}
  explicit TestFastPhysicsBody(const Robot& robot) : FastPhysicsBody(robot) {}

  void SetExternalWrench(Wrench wrench) { external_wrench_ = wrench; }
  void SetEnvGravity(Vector3 gravity) { env_gravity_ = gravity; }
  void SetIsGrounded(bool is_grounded) { is_grounded_ = is_grounded; }
  void SetKinematics(Kinematics kinematics) { kinematics_ = kinematics; }
  void SetCollisionInfo(CollisionInfo col_info) { collision_info_ = col_info; }
  void SetExternalWrenchEntries(
      std::vector<ExternalWrenchEntry> external_wrench_entries) {
    external_wrench_entries_ = external_wrench_entries;
  }
  void SetExternalForce(const std::vector<float>& ext_force) {
    ext_force_ = Vector3(ext_force[0], ext_force[1], ext_force[2]);
  }
  Wrench GetExternalWrench() { return external_wrench_; }
  Vector3 GetEnvGravity() { return env_gravity_; }
  float GetEnvAirDensity() { return env_air_density_; }
  void SetEnvAirDensity(float air_density) { env_air_density_ = air_density; }
  void SetEnvWindVelocity(Vector3 wind) { env_wind_velocity_ = wind; }
  Vector3 GetEnvWindVelocity() { return env_wind_velocity_; }
  const std::vector<DragFace>& GetDragFaces() { return drag_faces_; }
};

}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;

// Minimal Ackermann rover with four wheel actuators, based on
// robot_rover_fastphysics.jsonc without visuals or sensors.
constexpr const char* rover_test_config = R"(
{
  "id": "SceneRover",
  "actors": [
    {
      "type": "robot",
      "name": "Rover1",
      "origin": { "xyz": "0.0 0.0 0.0", "rpy-deg": "0 0 0" },
      "robot-config": {
        "physics-type": "fast-physics",
        "links": [
        { "name": "Frame", "inertial": { "mass": 1.0, "inertia": { "type": "geometry", "geometry": { "box": { "size": "0.180 0.110 0.040" } } } } },
        { "name": "Front_Left", "inertial": { "origin": { "xyz": "1.3 -0.6 0.0", "rpy-deg": "0 0 0" }, "mass": 0.055, "inertia": { "type": "geometry" } } },
        { "name": "Front_Right", "inertial": { "origin": { "xyz": "1.3 0.6 0.0", "rpy-deg": "0 0 0" }, "mass": 0.055, "inertia": { "type": "geometry" } } },
        { "name": "Rear_Left", "inertial": { "origin": { "xyz": "-1.15 -0.6 0.0", "rpy-deg": "0 0 0" }, "mass": 0.055, "inertia": { "type": "geometry" } } },
        { "name": "Rear_Right", "inertial": { "origin": { "xyz": "-1.15 0.6 0.0", "rpy-deg": "0 0 0" }, "mass": 0.055, "inertia": { "type": "geometry" } } }
        ],
        "joints": [
        { "id": "Joint_Front_Left", "type": "fixed", "parent-link": "Frame", "child-link": "Front_Left", "axis": "0 0 1" },
        { "id": "Joint_Front_Right", "type": "fixed", "parent-link": "Frame", "child-link": "Front_Right", "axis": "0 0 1" },
        { "id": "Joint_Rear_Left", "type": "fixed", "parent-link": "Frame", "child-link": "Rear_Left", "axis": "0 0 1" },
        { "id": "Joint_Rear_Right", "type": "fixed", "parent-link": "Frame", "child-link": "Rear_Right", "axis": "0 0 1" }
        ],
        "controller": {
          "id": "Simple_Drive_Controller",
          "type": "simple-drive-api",
          "simple-drive-api-settings": { "actuator-order": [] }
        },
        "actuators": [
        {
          "name": "Wheel_FL", "type": "wheel", "enabled": true,
          "parent-link": "Frame", "child-link": "Front_Left",
          "origin": { "xyz": "1.3 -0.6 0.0", "rpy-deg": "0 0 0" },
          "wheel-settings": {
            "normal-vector": "0.0 -1.0 0.0", "wheel-type": 1.0,
            "coeff-of-friction": 1.0,
            "coeff-of-wheel-torque": 0.040164, "engine": true,
            "steering": true, "brake": true,
            "smoothing-tc": 0.0
          }
        },
        {
          "name": "Wheel_FR", "type": "wheel", "enabled": true,
          "parent-link": "Frame", "child-link": "Front_Right",
          "origin": { "xyz": "1.3 0.6 0.0", "rpy-deg": "0 0 0" },
          "wheel-settings": {
            "normal-vector": "0.0 -1.0 0.0", "wheel-type": 1.0,
            "coeff-of-friction": 1.0,
            "coeff-of-wheel-torque": 0.040164, "engine": true,
            "steering": true, "brake": true,
            "smoothing-tc": 0.0
          }
        },
        {
          "name": "Wheel_RL", "type": "wheel", "enabled": true,
          "parent-link": "Frame", "child-link": "Rear_Left",
          "origin": { "xyz": "-1.15 -0.6 0.0", "rpy-deg": "0 0 0" },
          "wheel-settings": {
            "normal-vector": "0.0 -1.0 0.0", "wheel-type": 0.0,
            "coeff-of-friction": 0.0,
            "coeff-of-wheel-torque": 0.040164, "engine": true,
            "steering": false, "brake": true,
            "smoothing-tc": 0.0
          }
        },
        {
          "name": "Wheel_RR", "type": "wheel", "enabled": true,
          "parent-link": "Frame", "child-link": "Rear_Right",
          "origin": { "xyz": "-1.15 0.6 0.0", "rpy-deg": "0 0 0" },
          "wheel-settings": {
            "normal-vector": "0.0 -1.0 0.0", "wheel-type": 0.0,
            "coeff-of-friction": 0.0,
            "coeff-of-wheel-torque": 0.040164, "engine": true,
            "steering": false, "brake": true,
            "smoothing-tc": 0.0
          }
        }
        ],
        "sensors": []
      }
    }
  ],
  "clock": { "type": "steppable", "step-ns": 3000000, "real-time-update-rate": 3000000, "pause-on-start": false },
  "home-geo-point": { "latitude": 47.641468, "longitude": -122.140165, "altitude": 122.0 },
  "segmentation": { "initialize-ids": true, "ignore-existing": false, "use-owner-name": true }
}
)";

// -----------------------------------------------------------------------------
// class FastPhysicsBody

TEST(FastPhysicsBody, Constructor) {
  // General description:
  // Verifies FastPhysicsBody can be default-constructed.
  // Arrange: prepare context for `auto body = std::make_unique<projectairsim::FastPhysicsBody>();`.
  // Act: run `auto body = std::make_unique<projectairsim::FastPhysicsBody>();`.
  auto body = std::make_unique<projectairsim::FastPhysicsBody>();
  // Assert: check result from `EXPECT_NE(body, nullptr);`.
  EXPECT_NE(body, nullptr);
}

TEST(FastPhysicsBody, BasePhysicsSetGetName) {
  // General description:
  // Verifies SetName/GetName behavior including default empty name.
  // Arrange: prepare context for `projectairsim::FastPhysicsBody body;`.
  projectairsim::FastPhysicsBody body;
  // Assert: check result from `EXPECT_EQ(body.GetName(), "");`.
  EXPECT_EQ(body.GetName(), "");

  // Act: run `body.SetName("Test_Name");`.
  body.SetName("Test_Name");
  // Assert: check result from `EXPECT_EQ(body.GetName(), "Test_Name");`.
  EXPECT_EQ(body.GetName(), "Test_Name");
}

TEST(FastPhysicsBody, BasePhysicsSetGetMass) {
  // General description:
  // Verifies SetMass updates both mass and inverse-mass consistently.
  // Arrange: prepare context for `projectairsim::FastPhysicsBody body;`.
  projectairsim::FastPhysicsBody body;
  // Act: run `body.SetMass(4.0);`.
  body.SetMass(4.0);
  // Assert: check result from `EXPECT_FLOAT_EQ(body.GetMass(), 4.0f);`.
  EXPECT_FLOAT_EQ(body.GetMass(), 4.0f);
  // Assert: check result from `EXPECT_FLOAT_EQ(body.GetMassInv(), 0.25f);`.
  EXPECT_FLOAT_EQ(body.GetMassInv(), 0.25f);
}

TEST(FastPhysicsBody, BasePhysicsSetGetInertia) {
  // General description:
  // Verifies inertia tensor assignment and cached inverse computation.
  // Arrange: prepare context for `projectairsim::FastPhysicsBody body;`.
  projectairsim::FastPhysicsBody body;
  projectairsim::Matrix3x3 inertia;
  inertia << 1., 0., 0., 0., 2., 0., 0., 0., 3.;
  // Act: run `body.SetInertia(inertia);`.
  body.SetInertia(inertia);
  // Assert: check result from `EXPECT_EQ(body.GetInertia(), inertia);`.
  EXPECT_EQ(body.GetInertia(), inertia);
  // Assert: check result from `EXPECT_EQ(body.GetInertiaInv(), inertia.inverse());`.
  EXPECT_EQ(body.GetInertiaInv(), inertia.inverse());
}

// Such as a single link with the inertia of a point mass, or two on one line
TEST(FastPhysicsBody, DoesNotTurnAboutAxesWithoutInertia) {
  using projectairsim::Vector3;
  projectairsim::FastPhysicsBody body;
  for (const Vector3& moments : {Vector3(0, 0, 0), Vector3(0, 2, 4)}) {
    const projectairsim::Matrix3x3 inertia = moments.asDiagonal();
    body.SetInertia(inertia);
    EXPECT_EQ(body.GetInertia(), inertia);
    const Vector3 expected(0, moments.y() > 0 ? 0.5f : 0.0f,
                           moments.z() > 0 ? 0.25f : 0.0f);
    const projectairsim::Matrix3x3 off =
        body.GetInertiaInv() - projectairsim::Matrix3x3(expected.asDiagonal());
    EXPECT_LT(off.norm(), 1e-6f) << body.GetInertiaInv();
    EXPECT_GT(body.GetInertiaInv().determinant(), 0.0f);
  }
}

TEST(FastPhysicsBody, GetPhysicsType) {
  // General description:
  // Verifies bodies built from simulated robots report FastPhysics backend
  // type.
  // Arrange: prepare context for `projectairsim::Simulator simulator;`.
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& scene = simulator.GetScene();
  // Act: run `auto actors = scene.GetActors();`.
  auto actors = scene.GetActors();
  // Assert: check result from `EXPECT_EQ(actors.size(), 1);`.
  EXPECT_EQ(actors.size(), 1);

  for (auto actor_ref : actors) {
    if (actor_ref.get().GetType() == projectairsim::ActorType::kRobot) {
      auto& sim_robot = dynamic_cast<projectairsim::Robot&>(actor_ref.get());
      projectairsim::FastPhysicsBody body(sim_robot);
      // Assert: check result from `EXPECT_EQ(body.GetPhysicsType(),`.
      EXPECT_EQ(body.GetPhysicsType(),
                projectairsim::PhysicsType::kFastPhysics);
    }
  }
}

TEST(FastPhysicsBody, CalculateExternalWrench) {
  // General description:
  // Verifies external forces/torques are accumulated correctly from multiple
  // wrench points and extra external force.
  // Arrange: prepare context for `projectairsim::TransformTree::RefFrame refframe("TestBody");`.
  projectairsim::TransformTree::RefFrame refframe("TestBody");
  projectairsim::TransformTree transform_tree;
  projectairsim::TestFastPhysicsBody body;
  projectairsim::Kinematics kin;

  // Wrenches are in the "TestBody" reference frame which is a child of the
  // global frame
  transform_tree.Register(refframe,
                          projectairsim::TransformTree::kRefFrameGlobal);

  kin.pose.orientation =
      projectairsim::TransformUtils::ToQuaternion(0., 0., 0.);
  body.SetKinematics(kin);

  std::vector<projectairsim::TestFastPhysicsBody::ExternalWrenchEntry>
      wrench_entries;
  projectairsim::WrenchPoint wrench_pt1;
  projectairsim::WrenchPoint wrench_pt2;
  projectairsim::Vector3 force_ans;
  projectairsim::Vector3 torque_ans;
  projectairsim::Wrench ext_wrench;

  // Cancelled force on Y axis, reactive torque on Z axis
  wrench_entries.clear();
  wrench_pt1.position = {1., 0., 0.};
  wrench_pt1.wrench = projectairsim::Wrench({0., 2., 0.}, {0., 0., 0.});
  wrench_entries.emplace_back(&wrench_pt1, &refframe);

  wrench_pt2.position = {2., 0., 0.};
  wrench_pt2.wrench = projectairsim::Wrench({0., -2., 0.}, {0., 0., 0.});
  wrench_entries.emplace_back(&wrench_pt2, &refframe);

  body.SetExternalWrenchEntries(wrench_entries);
  body.CalculateExternalWrench();

  ext_wrench = body.GetExternalWrench();
  // Assert baseline: equal/opposite Y forces cancel total force.
  force_ans = {0., 0., 0.};
  // Assert baseline: resulting force vector is zero.
  EXPECT_EQ(ext_wrench.force, force_ans);

  // Assert baseline: moment arm creates -Z reaction torque.
  torque_ans = {0., 0., -2.};
  EXPECT_EQ(ext_wrench.torque, torque_ans);

  // Additive force on Y axis, cancelled torque on Z axis
  wrench_entries.clear();
  wrench_pt1.position = {1., 0., 0.};
  wrench_pt1.wrench = projectairsim::Wrench({0., 2., 0.}, {0., 0., 0.});
  wrench_entries.emplace_back(&wrench_pt1, &refframe);

  wrench_pt2.position = {2., 0., 0.};
  wrench_pt2.wrench = projectairsim::Wrench({0., -1., 0.}, {0., 0., 0.});
  wrench_entries.emplace_back(&wrench_pt2, &refframe);

  body.SetExternalWrenchEntries(wrench_entries);
  body.CalculateExternalWrench();

  ext_wrench = body.GetExternalWrench();
  force_ans = {0., 1., 0.};
  EXPECT_EQ(ext_wrench.force, force_ans);

  torque_ans = {0., 0., 0.};
  EXPECT_EQ(ext_wrench.torque, torque_ans);

  // Additive force on Y axis, reaction torque on Z axis
  wrench_entries.clear();
  wrench_pt1.position = {1., 0., 0.};
  wrench_pt1.wrench = projectairsim::Wrench({0., 2., 0.}, {0., 0., 0.});
  wrench_entries.emplace_back(&wrench_pt1, &refframe);

  wrench_pt2.position = {2., 0., 0.};
  wrench_pt2.wrench = projectairsim::Wrench({0., 1., 0.}, {0., 0., 0.});
  wrench_entries.emplace_back(&wrench_pt2, &refframe);

  body.SetExternalWrenchEntries(wrench_entries);
  body.CalculateExternalWrench();

  ext_wrench = body.GetExternalWrench();
  force_ans = {0., 3., 0.};
  EXPECT_EQ(ext_wrench.force, force_ans);

  torque_ans = {0., 0., 4.};
  EXPECT_EQ(ext_wrench.torque, torque_ans);

  // Additive force on Y axis, additive torque on Z axis
  wrench_entries.clear();
  wrench_pt1.position = {1., 0., 0.};
  wrench_pt1.wrench = projectairsim::Wrench({0., 2., 0.}, {0., 0., 1.});
  wrench_entries.emplace_back(&wrench_pt1, &refframe);

  wrench_pt2.position = {2., 0., 0.};
  wrench_pt2.wrench = projectairsim::Wrench({0., 1., 0.}, {0., 0., 2.});
  wrench_entries.emplace_back(&wrench_pt2, &refframe);

  body.SetExternalWrenchEntries(wrench_entries);
  body.CalculateExternalWrench();

  ext_wrench = body.GetExternalWrench();
  force_ans = {0., 3., 0.};
  EXPECT_EQ(ext_wrench.force, force_ans);

  torque_ans = {0., 0., 7.};
  EXPECT_EQ(ext_wrench.torque, torque_ans);

  // Additive force on Y axis, additive torque on Z axis, external force on Z
  // axis
  std::vector<float> ext_force{0., 0., 10.};
  body.SetExternalForce(ext_force);
  body.CalculateExternalWrench();

  ext_wrench = body.GetExternalWrench();
  force_ans = {0., 3., 10.};
  EXPECT_EQ(ext_wrench.force, force_ans);

  torque_ans = {0., 0., 7.};
  EXPECT_EQ(ext_wrench.torque, torque_ans);
}

TEST(FastPhysicsBody, CalculateInertia) {
  // General description:
  // Verifies calculate inertia for FastPhysicsBody.
  // Arrange: prepare context for `projectairsim::Simulator simulator;`.
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& scene = simulator.GetScene();
  // Act: run `auto actors = scene.GetActors();`.
  auto actors = scene.GetActors();
  // Assert: check result from `EXPECT_EQ(actors.size(), 1);`.
  EXPECT_EQ(actors.size(), 1);

  for (auto actor_ref : actors) {
    if (actor_ref.get().GetType() == projectairsim::ActorType::kRobot) {
      auto& sim_robot = dynamic_cast<projectairsim::Robot&>(actor_ref.get());
      projectairsim::FastPhysicsBody body(sim_robot);
      auto inertia = body.CalculateInertia(sim_robot.GetLinks());

      EXPECT_FLOAT_EQ(inertia(0, 0), 0.0152456462f);
      EXPECT_FLOAT_EQ(inertia(1, 1), 0.0169373136f);
      EXPECT_FLOAT_EQ(inertia(2, 2), 0.0318722911f);
      EXPECT_FLOAT_EQ(inertia(0, 1), 0.0);
      EXPECT_FLOAT_EQ(inertia(0, 2), 0.0);
      EXPECT_FLOAT_EQ(inertia(1, 0), 0.0);
      EXPECT_FLOAT_EQ(inertia(1, 2), 0.0);
      EXPECT_FLOAT_EQ(inertia(2, 0), 0.0);
      EXPECT_FLOAT_EQ(inertia(2, 1), 0.0);
    }
  }
}

// Until it knows the environment, there is no gravity and no wind. Without
// start values these would be whatever was in the memory before.
TEST(FastPhysicsBody, BeginsWithoutAnEnvironment) {
  using Body = projectairsim::TestFastPhysicsBody;
  alignas(Body) unsigned char memory[sizeof(Body)];
  std::fill(std::begin(memory), std::end(memory), 0x55);
  auto body = new (memory) Body();
  EXPECT_EQ(body->GetEnvGravity(), projectairsim::Vector3::Zero());
  EXPECT_EQ(body->GetEnvAirDensity(), 0.0f);
  EXPECT_EQ(body->GetEnvWindVelocity(), projectairsim::Vector3::Zero());
  body->~Body();
}

TEST(FastPhysicsBody, MassIncludesAllLinks) {
  // General description:
  // Verifies the body's mass is the sum of every link's mass, not only the root
  // link's.
  // Arrange: load a quadrotor with a 1.0 kg frame and four 0.055 kg propellers.
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto actors = simulator.GetScene().GetActors();
  ASSERT_EQ(actors.size(), 1);
  auto& sim_robot = dynamic_cast<projectairsim::Robot&>(actors[0].get());

  // Act: construct the physics body from the robot.
  projectairsim::FastPhysicsBody body(sim_robot);

  // Assert: 1.0 + 4 * 0.055 kg.
  EXPECT_FLOAT_EQ(body.GetMass(), 1.22f);
  EXPECT_FLOAT_EQ(body.GetMassInv(), 1.0f / 1.22f);
}

TEST(FastPhysicsModel, HoverForceBalancesWeightOfAllLinks) {
  // General description:
  // Verifies an upward force equal to the weight of the whole vehicle gives zero
  // linear acceleration.
  // Arrange: apply 1.22 kg of upward force (NED, so negative z), without drag.
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto actors = simulator.GetScene().GetActors();
  ASSERT_EQ(actors.size(), 1);
  auto& sim_robot = dynamic_cast<projectairsim::Robot&>(actors[0].get());
  auto body = std::make_shared<projectairsim::TestFastPhysicsBody>(sim_robot);
  const float gravity = projectairsim::EarthUtils::kGravity;
  body->SetEnvGravity(projectairsim::Vector3(0, 0, gravity));
  body->SetExternalWrench(projectairsim::Wrench(
      projectairsim::Vector3(0, 0, -1.22f * gravity),
      projectairsim::Vector3::Zero()));

  // Act: advance one 3 ms step from rest.
  projectairsim::FastPhysicsModel model;
  auto fp_body = std::static_pointer_cast<projectairsim::FastPhysicsBody>(body);
  auto next_kin = model.CalcNextKinematicsNoCollision(0.003, fp_body);

  // Assert: the vehicle hovers.
  EXPECT_NEAR(next_kin.accels.linear.z(), 0.0f, 1e-4f);
}

TEST(FastPhysicsBody, InitializeDragFaces) {
  // General description:
  // Verifies initialize drag faces for FastPhysicsBody.
  // Arrange: prepare context for `projectairsim::Simulator simulator;`.
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& scene = simulator.GetScene();
  // Act: run `auto actors = scene.GetActors();`.
  auto actors = scene.GetActors();
  // Assert: check result from `EXPECT_EQ(actors.size(), 1);`.
  EXPECT_EQ(actors.size(), 1);

  for (auto actor_ref : actors) {
    if (actor_ref.get().GetType() == projectairsim::ActorType::kRobot) {
      auto& sim_robot = dynamic_cast<projectairsim::Robot&>(actor_ref.get());
      projectairsim::FastPhysicsBody body;
      auto drag_faces = body.InitializeDragFaces(sim_robot.GetLinks());

      // Initialized 6 drag faces (2x per axis)
      EXPECT_EQ(drag_faces.size(), 6);

      // Check values of top/bottom faces
      projectairsim::Vector3 pos_ans = {0.0f, 0.0f, -0.0199999996f};
      EXPECT_EQ(drag_faces[0].position, pos_ans);
      EXPECT_EQ(drag_faces[1].position, -pos_ans);

      projectairsim::Vector3 normal_ans = {0.0f, 0.0f, -1.0f};
      EXPECT_EQ(drag_faces[0].normal, normal_ans);
      EXPECT_EQ(drag_faces[1].normal, -normal_ans);

      EXPECT_FLOAT_EQ(drag_faces[0].area, 0.18397322f);
      EXPECT_FLOAT_EQ(drag_faces[1].area, 0.18397322f);

      EXPECT_FLOAT_EQ(drag_faces[0].drag_factor, 0.162499994f);
      EXPECT_FLOAT_EQ(drag_faces[1].drag_factor, 0.162499994f);

      // Check values of left/right faces
      pos_ans = {0.0f, -0.0549999997f, 0.0f};
      EXPECT_EQ(drag_faces[2].position, pos_ans);
      EXPECT_EQ(drag_faces[3].position, -pos_ans);

      normal_ans = {0.0f, -1.0f, 0.0f};
      EXPECT_EQ(drag_faces[2].normal, normal_ans);
      EXPECT_EQ(drag_faces[3].normal, -normal_ans);

      EXPECT_FLOAT_EQ(drag_faces[2].area, 0.0163439997f);
      EXPECT_FLOAT_EQ(drag_faces[3].area, 0.0163439997f);

      EXPECT_FLOAT_EQ(drag_faces[2].drag_factor, 0.162499994f);
      EXPECT_FLOAT_EQ(drag_faces[3].drag_factor, 0.162499994f);

      // Check values of back/front faces
      pos_ans = {-0.0900000035f, 0.0f, 0.0f};
      EXPECT_EQ(drag_faces[4].position, pos_ans);
      EXPECT_EQ(drag_faces[5].position, -pos_ans);

      normal_ans = {-1.0f, 0.0f, 0.0f};
      EXPECT_EQ(drag_faces[4].normal, normal_ans);
      EXPECT_EQ(drag_faces[5].normal, -normal_ans);

      EXPECT_FLOAT_EQ(drag_faces[4].area, 0.0135439998f);
      EXPECT_FLOAT_EQ(drag_faces[5].area, 0.0135439998f);

      EXPECT_FLOAT_EQ(drag_faces[4].drag_factor, 0.162499994f);
      EXPECT_FLOAT_EQ(drag_faces[5].drag_factor, 0.162499994f);
    }
  }
}

TEST(FastPhysicsBody, ReadsWindAtTheRobot) {
  // General description:
  // Verifies the body feels the wind at the robot's height plus its gusts.
  using projectairsim::Environment;
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& scene = simulator.GetScene();
  auto& robot =
      dynamic_cast<projectairsim::Robot&>(scene.GetActors().at(0).get());
  projectairsim::TestFastPhysicsBody body(robot);
  const projectairsim::Vector3 wind(5, 0, 0);

  Environment::wind_velocity = wind;
  robot.UpdateEnvironment(3000000);
  body.ReadRobotData();
  EXPECT_EQ(body.GetEnvWindVelocity(), wind);

  // The robot is 4 m high.
  Environment::wind_settings.height_exponent = 0.5f;
  Environment::wind_settings.reference_height = 16.0f;
  body.ReadRobotData();
  EXPECT_LT((body.GetEnvWindVelocity() - wind / 2).norm(), 1e-5f);

  Environment::wind_settings.turbulence_wind_speed = 10.0f;
  robot.UpdateEnvironment(3000000);
  body.ReadRobotData();
  const projectairsim::Vector3 gust = body.GetEnvWindVelocity() - wind / 2;
  EXPECT_GT(gust.norm(), 0.01f);

  // Updates without a time step, such as from a changed pose, keep the gusts.
  robot.UpdateEnvironment();
  body.ReadRobotData();
  EXPECT_LT((body.GetEnvWindVelocity() - wind / 2 - gust).norm(), 1e-5f);

  Environment::wind_velocity = projectairsim::Vector3::Zero();
  Environment::wind_settings = projectairsim::WindSettings();
}

TEST(FastPhysicsBody, ReadWriteRobotData) {
  // General description:
  // Verifies read write robot data for FastPhysicsBody.
  // Arrange: prepare context for `projectairsim::Simulator simulator;`.
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& scene = simulator.GetScene();
  // Act: run `auto actors = scene.GetActors();`.
  auto actors = scene.GetActors();
  // Assert: check result from `EXPECT_EQ(actors.size(), 1);`.
  EXPECT_EQ(actors.size(), 1);

  for (auto actor_ref : actors) {
    if (actor_ref.get().GetType() == projectairsim::ActorType::kRobot) {
      auto& sim_robot = dynamic_cast<projectairsim::Robot&>(actor_ref.get());
      auto fp_body =
          std::make_shared<projectairsim::TestFastPhysicsBody>(sim_robot);

      EXPECT_FLOAT_EQ(fp_body->GetMass(), 1.22f);

      projectairsim::Kinematics kin;
      fp_body->ReadRobotData();
      kin = fp_body->GetKinematics();

      EXPECT_FLOAT_EQ(kin.pose.position.x(), 0);
      EXPECT_FLOAT_EQ(kin.pose.position.y(), 0);
      EXPECT_FLOAT_EQ(kin.pose.position.z(), -4);

      EXPECT_FLOAT_EQ(fp_body->GetEnvGravity().z(),
                      projectairsim::EarthUtils::kGravity);

      kin.pose.position = {1., 2., 3.};
      fp_body->WriteRobotData(kin);

      auto kin_robot = sim_robot.GetKinematics();

      EXPECT_EQ(kin_robot.pose.position, kin.pose.position);
    }
  }
}

// Without a better description, a vehicle is a box with propellers
TEST(FastPhysicsBody, KnowsItsSize) {
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& robot = dynamic_cast<projectairsim::Robot&>(
      simulator.GetScene().GetActors()[0].get());
  Eigen::AlignedBox3d body, propellers;
  for (const auto& corner : projectairsim::GetBodyCorners(robot))
    body.extend(corner);
  for (const auto& corner : projectairsim::GetPropellerCorners(robot))
    propellers.extend(corner);
  const Eigen::Vector3d half_box(0.09, 0.055, 0.02);
  EXPECT_LT((body.max() - half_box).norm(), 1e-5);
  EXPECT_LT((body.min() + half_box).norm(), 1e-5);

  // Without a box for the drag, its inertia tells the size
  auto config = nlohmann::json::parse(physics_test_config);
  config["actors"][0]["robot-config"]["links"][0]["inertial"].erase(
      "aerodynamics");
  projectairsim::Simulator other_simulator;
  other_simulator.LoadSceneWithJSON(config.dump());
  Eigen::AlignedBox3d other_body;
  for (const auto& corner :
       projectairsim::GetBodyCorners(dynamic_cast<projectairsim::Robot&>(
           other_simulator.GetScene().GetActors()[0].get())))
    other_body.extend(corner);
  EXPECT_LT((other_body.max() - half_box).norm(), 1e-5);
  EXPECT_LT((other_body.min() + half_box).norm(), 1e-5);

  const double reach = 0.253 + 0.5 * 0.2286;  // to the tip of a propeller
  const Eigen::Vector3d farthest(reach, reach, -0.01);
  EXPECT_LT((propellers.max() - farthest).norm(), 1e-5);
  EXPECT_LT((propellers.min() - Eigen::Vector3d(-reach, -reach, -0.01)).norm(),
            1e-5);
}

TEST(FastPhysicsBody, IsStillGrounded) {
  // General description:
  // Verifies is still grounded for FastPhysicsBody.
  // Arrange: prepare context for `projectairsim::TestFastPhysicsBody body;`.
  projectairsim::TestFastPhysicsBody body;
  body.SetMass(2.0);
  body.SetExternalWrench(projectairsim::Wrench({0., 0., 0.}, {0., 0., 0.}));
  body.SetEnvGravity({0, 0, projectairsim::EarthUtils::kGravity});
  // Act: run `body.SetIsGrounded(false);`.
  body.SetIsGrounded(false);

  // Not grounded stays not grounded
  // Assert: check result from `EXPECT_FALSE(body.IsStillGrounded());`.
  EXPECT_FALSE(body.IsStillGrounded());

  // Grounded with zero force is still grounded
  body.SetIsGrounded(true);
  EXPECT_TRUE(body.IsStillGrounded());

  // Force a bit less than weight is still grounded
  body.SetExternalWrench(projectairsim::Wrench({0., 0., -18.0}, {0., 0., 0.}));
  EXPECT_TRUE(body.IsStillGrounded());

  // Force a bit more than weight is not still grounded
  body.SetExternalWrench(projectairsim::Wrench({0., 0., -20.0}, {0., 0., 0.}));
  EXPECT_FALSE(body.IsStillGrounded());
}

TEST(FastPhysicsBody, IsLandingCollision) {
  // General description:
  // Verifies is landing collision for FastPhysicsBody.
  // Arrange: prepare context for `projectairsim::TestFastPhysicsBody body;`.
  projectairsim::TestFastPhysicsBody body;
  projectairsim::CollisionInfo col_info(false, {0., 0., 0.}, {0., 0., 0.},
                                        {0., 0., 0.}, 0., 0, "obj", 0);
  projectairsim::Kinematics kin;

  body.SetMass(2.0);
  body.SetExternalWrench(projectairsim::Wrench({0., 0., 0.}, {0., 0., 0.}));
  body.SetEnvGravity({0, 0, projectairsim::EarthUtils::kGravity});
  body.SetIsGrounded(false);
  body.SetCollisionInfo(col_info);
  // Act: run `body.SetKinematics(kin);`.
  body.SetKinematics(kin);

  // No collision case
  // Assert: check result from `EXPECT_FALSE(body.IsLandingCollision());`.
  EXPECT_FALSE(body.IsLandingCollision());

  // Collision moving down in correct orientation
  col_info.has_collided = true;
  col_info.normal = {0., 0., -1.};
  body.SetCollisionInfo(col_info);
  kin.pose.orientation =
      projectairsim::TransformUtils::ToQuaternion(0., 0., 0.);
  kin.twist.linear = {0., 0., 0.1};
  body.SetKinematics(kin);
  EXPECT_TRUE(body.IsLandingCollision());
  EXPECT_TRUE(body.IsStillGrounded());

  // Collision moving down and sideways in correct orientation
  kin.twist.linear = {0., 1., 0.1};
  body.SetKinematics(kin);
  body.SetIsGrounded(false);
  EXPECT_FALSE(body.IsLandingCollision());
  EXPECT_FALSE(body.IsStillGrounded());

  // Collision moving down in off-axis orientation
  kin.twist.linear = {0., 0., 0.1};
  kin.pose.orientation =
      projectairsim::TransformUtils::ToQuaternion(M_PI / 4, 0., 0.);
  body.SetKinematics(kin);
  body.SetIsGrounded(false);
  EXPECT_FALSE(body.IsLandingCollision());
  EXPECT_FALSE(body.IsStillGrounded());

  // Collision moving down with off-axis collision normal
  kin.twist.linear = {0., 0., 0.1};
  kin.pose.orientation =
      projectairsim::TransformUtils::ToQuaternion(0., 0., 0.);
  body.SetKinematics(kin);
  col_info.normal = {0., 0.7071, -0.7071};
  body.SetCollisionInfo(col_info);
  body.SetIsGrounded(false);
  EXPECT_FALSE(body.IsLandingCollision());
  EXPECT_FALSE(body.IsStillGrounded());
}

TEST(FastPhysicsBody, NeedsCollisionResponse) {
  // General description:
  // Verifies needs collision response for FastPhysicsBody.
  // Arrange: prepare context for `projectairsim::TestFastPhysicsBody body;`.
  projectairsim::TestFastPhysicsBody body;
  projectairsim::CollisionInfo col_info(false, {0., 0., 0.}, {0., 0., 0.},
                                        {0., 0., 0.}, 0., 0, "obj", 0);
  projectairsim::Kinematics kin;
  // Act: run `kin.twist.linear = {0., 0., -1.0};`.
  kin.twist.linear = {0., 0., -1.0};

  // No collision case
  // Assert: check result from `EXPECT_FALSE(body.NeedsCollisionResponse(kin));`.
  EXPECT_FALSE(body.NeedsCollisionResponse(kin));

  // Not moving into collision case
  col_info.has_collided = true;
  col_info.normal = {0., 0., -1.};
  body.SetCollisionInfo(col_info);
  EXPECT_FALSE(body.NeedsCollisionResponse(kin));

  // Moving into collision case
  kin.twist.linear = {0., 0., 1.0};
  EXPECT_TRUE(body.NeedsCollisionResponse(kin));
}

// -----------------------------------------------------------------------------
// class FastPhysicsModel

TEST(FastPhysicsModel, Constructor) {
  // General description:
  // Verifies constructor for FastPhysicsModel.
  // Arrange: prepare context for `auto model = std::make_unique<projectairsim::FastPhysicsModel>();`.
  // Act: run `auto model = std::make_unique<projectairsim::FastPhysicsModel>();`.
  auto model = std::make_unique<projectairsim::FastPhysicsModel>();
  // Assert: check result from `EXPECT_NE(model, nullptr);`.
  EXPECT_NE(model, nullptr);
}

TEST(FastPhysicsModel, CalcDragWrench) {
  // General description:
  // Verifies calc drag wrench for FastPhysicsModel.
  // Arrange: prepare context for `projectairsim::FastPhysicsModel model;`.
  projectairsim::FastPhysicsModel model;
  std::vector<projectairsim::DragFace> drag_faces;

  projectairsim::Vector3 face1_pos = {0., 0., 0.};
  projectairsim::Vector3 face1_normal = {0., 0., 1.};
  drag_faces.emplace_back(face1_pos, face1_normal, 2.0f, 0.5f);

  projectairsim::Vector3 face2_pos = {0., 0., 0.};
  projectairsim::Vector3 face2_normal = {0., 0., -1.};
  drag_faces.emplace_back(face2_pos, face2_normal, 3.0f, 0.5f);

  float air_density = 1.0;
  projectairsim::Vector3 wind_velocity = projectairsim::Vector3::Zero();

  projectairsim::Vector3 ans_force, ans_torque, ave_vel_lin, ave_vel_ang;
  projectairsim::Quaternion orientation;
  projectairsim::Wrench wrench;

  // Zero velocity case
  ave_vel_lin = {0., 0., 0.};
  ave_vel_ang = {0., 0., 0.};
  orientation = projectairsim::TransformUtils::ToQuaternion(0., 0., 0.);

  wrench = model.CalcDragFaceWrench(ave_vel_lin, ave_vel_ang, drag_faces,
                                    orientation, air_density, wind_velocity);

  ans_force = {0., 0., 0.};
  // Act: run `ans_torque = {0., 0., 0.};`.
  ans_torque = {0., 0., 0.};
  // Assert: check result from `EXPECT_EQ(wrench.force, ans_force);`.
  EXPECT_EQ(wrench.force, ans_force);
  EXPECT_EQ(wrench.torque, ans_torque);

  // Velocity aligned with drag face
  ave_vel_lin = {0., 0., 2.};

  wrench = model.CalcDragFaceWrench(ave_vel_lin, ave_vel_ang, drag_faces,
                                    orientation, air_density, wind_velocity);

  ans_force = {0., 0., -4.};
  ans_torque = {0., 0., 0.};
  EXPECT_EQ(wrench.force, ans_force);
  EXPECT_EQ(wrench.torque, ans_torque);

  ave_vel_lin = {0., 0., -2.};

  wrench = model.CalcDragFaceWrench(ave_vel_lin, ave_vel_ang, drag_faces,
                                    orientation, air_density, wind_velocity);

  ans_force = {0., 0., 6.};
  ans_torque = {0., 0., 0.};
  EXPECT_EQ(wrench.force, ans_force);
  EXPECT_EQ(wrench.torque, ans_torque);

  // Velocity perpendicular to drag face
  ave_vel_lin = {1., 1., 0.};

  wrench = model.CalcDragFaceWrench(ave_vel_lin, ave_vel_ang, drag_faces,
                                    orientation, air_density, wind_velocity);

  ans_force = {0., 0., 0.};
  ans_torque = {0., 0., 0.};
  EXPECT_EQ(wrench.force, ans_force);
  EXPECT_EQ(wrench.torque, ans_torque);

  // Orientation perpendicular to drag face
  ave_vel_lin = {0., 0., 1.};
  orientation = projectairsim::TransformUtils::ToQuaternion(0., M_PI / 2, 0.);

  wrench = model.CalcDragFaceWrench(ave_vel_lin, ave_vel_ang, drag_faces,
                                    orientation, air_density, wind_velocity);

  ans_force = {0., 0., 0.};
  ans_torque = {0., 0., 0.};
  EXPECT_EQ(wrench.force, ans_force);
  EXPECT_EQ(wrench.torque, ans_torque);

  // Make sure wind_velocity affects drag face
  orientation = projectairsim::TransformUtils::ToQuaternion(0., 0., 0.);
  wind_velocity = projectairsim::Vector3(5.0, 0.0, 0.0);

  auto wrench_nonzero_wind =
      model.CalcDragFaceWrench(ave_vel_lin, ave_vel_ang, drag_faces,
                               orientation, air_density, wind_velocity);

  wind_velocity = projectairsim::Vector3::Zero();
  auto wrench_zero_wind =
      model.CalcDragFaceWrench(ave_vel_lin, ave_vel_ang, drag_faces,
                               orientation, air_density, wind_velocity);

  EXPECT_NE(wrench_zero_wind.force, wrench_nonzero_wind.force);

  // Torque from drag face position offset
  projectairsim::Vector3 face3_pos = {1., 0., 0.};
  projectairsim::Vector3 face3_normal = {0., 0., 1.};
  drag_faces.emplace_back(face3_pos, face3_normal, 2.0f, 0.5f);

  ave_vel_lin = {0., 0., 2.};
  orientation = projectairsim::TransformUtils::ToQuaternion(0., 0., 0.);

  wrench = model.CalcDragFaceWrench(ave_vel_lin, ave_vel_ang, drag_faces,
                                    orientation, air_density, wind_velocity);

  ans_force = {0., 0., -8.};
  // Drag is only applied in the direction opposing the linear motion of the CG
  // so it does not apply rotational torque. For aerodynamic drag to cause
  // rotational torque, more complex modeling of the center of pressure would be
  // needed to apply the force away from the CG.
  ans_torque = {0., 0., 0.};
  EXPECT_EQ(wrench.force, ans_force);
  EXPECT_EQ(wrench.torque, ans_torque);
}

// The test quadrotor with airflow coefficients and its rotors at full speed, in
// sea level air. For each rotor rho n D^3 = 1.225 * 106.6111 * 0.2286^3.
class RotorAirflow : public ::testing::Test {
 protected:
  void SetUp() override {
    std::string config = physics_test_config;
    const std::string anchor = "\"coeff-of-torque\": 0.040164,";
    const std::string settings = anchor +
                                 "\"coeff-of-inplane-drag\": 0.03,"
                                 "\"coeff-of-axial-inflow\": 0.12,"
                                 "\"coeff-of-translational-lift\": 0.04,";
    for (size_t at = config.find(anchor); at != std::string::npos;
         at = config.find(anchor, at + settings.size())) {
      config.replace(at, anchor.size(), settings);
    }
    simulator_.LoadSceneWithJSON(config);
    auto& robot = dynamic_cast<projectairsim::Robot&>(
        simulator_.GetScene().GetActors().at(0).get());
    for (auto& actuator : robot.GetActuators()) {
      actuator.get().UpdateActuatorOutput({1.0f}, 1000000000);
    }
    body_ = std::make_shared<projectairsim::TestFastPhysicsBody>(robot);
    body_->SetEnvGravity(projectairsim::Vector3::Zero());
    body_->SetEnvAirDensity(1.225f);
    body_->SetEnvWindVelocity(projectairsim::Vector3::Zero());
    body_->SetExternalWrench(projectairsim::Wrench::Zero());
    SetAttitude(0.0f, 0.0f, 0.0f);
  }

  void SetAttitude(float roll, float pitch, float yaw) {
    projectairsim::Kinematics kin;
    kin.pose.orientation =
        projectairsim::TransformUtils::ToQuaternion(roll, pitch, yaw);
    body_->SetKinematics(kin);
  }

  projectairsim::Wrench CalcWrench(const projectairsim::Vector3& vel_lin,
                                   const projectairsim::Vector3& vel_ang) {
    auto fp_body =
        std::static_pointer_cast<projectairsim::FastPhysicsBody>(body_);
    return projectairsim::FastPhysicsModel().CalcRotorAirflowWrench(
        vel_lin, vel_ang, fp_body);
  }

  const float scale_ = 1.225f * 106.6111f * std::pow(0.2286f, 3.0f);
  const projectairsim::Vector3 zero_ = projectairsim::Vector3::Zero();
  projectairsim::Simulator simulator_;
  std::shared_ptr<projectairsim::TestFastPhysicsBody> body_;
};

TEST_F(RotorAirflow, WindAcrossDragsAndLifts) {
  // General description:
  // Verifies wind along the rotors' plane pushes the vehicle along and up, at
  // the height of the rotors.
  // Arrange: 5 m/s of wind towards the north on a level vehicle.
  body_->SetEnvWindVelocity(projectairsim::Vector3(5.0f, 0.0f, 0.0f));

  // Act: calculate the wrench on the vehicle standing still.
  auto wrench = CalcWrench(zero_, zero_);

  // Assert: all four rotors add up. Their hubs are 0.01 m above the center.
  const float drag = 4 * 0.03f * scale_ * 5.0f;
  EXPECT_NEAR(wrench.force.x(), drag, 1e-3f);
  EXPECT_NEAR(wrench.force.y(), 0.0f, 1e-4f);
  EXPECT_NEAR(wrench.force.z(),
              -4 * 0.04f * 1.225f * 0.2286f * 0.2286f * 25.0f, 1e-3f);
  EXPECT_NEAR(wrench.torque.x(), 0.0f, 1e-4f);
  EXPECT_NEAR(wrench.torque.y(), -0.01f * drag, 1e-4f);
  EXPECT_NEAR(wrench.torque.z(), 0.0f, 1e-4f);
}

TEST_F(RotorAirflow, FlyingFeelsLikeWind) {
  // General description:
  // Verifies only the difference between the vehicle and the wind counts.
  // Arrange: wind and a vehicle that drifts along with it.
  const projectairsim::Vector3 wind(3.0f, -2.0f, 1.0f);
  body_->SetEnvWindVelocity(wind);

  // Act: calculate the wrench when drifting along.
  auto drifting = CalcWrench(wind, zero_);

  // Assert: there is no force.
  EXPECT_NEAR(drifting.force.norm(), 0.0f, 1e-5f);

  // Act: calculate the wrench when flying against no wind, and in wind.
  auto in_wind = CalcWrench(zero_, zero_);
  body_->SetEnvWindVelocity(zero_);
  auto flying = CalcWrench(-wind, zero_);

  // Assert: they are the same.
  EXPECT_NEAR((in_wind.force - flying.force).norm(), 0.0f, 1e-4f);
}

TEST_F(RotorAirflow, WindThroughRotorsOfARolledVehicle) {
  // General description:
  // Verifies wind along the rotors' axis uses the axial coefficient only.
  // Arrange: a vehicle rolled by 90 degrees in 5 m/s of wind towards the east.
  SetAttitude(static_cast<float>(M_PI) / 2, 0.0f, 0.0f);
  body_->SetEnvWindVelocity(projectairsim::Vector3(0.0f, 5.0f, 0.0f));

  // Act: calculate the wrench on the vehicle standing still.
  auto wrench = CalcWrench(zero_, zero_);

  // Assert: the wind pushes it along, in the world frame.
  EXPECT_NEAR(wrench.force.x(), 0.0f, 1e-3f);
  EXPECT_NEAR(wrench.force.y(), 4 * 0.12f * scale_ * 5.0f, 1e-3f);
  EXPECT_NEAR(wrench.force.z(), 0.0f, 1e-3f);
}

TEST_F(RotorAirflow, TurningIsDamped) {
  // General description:
  // Verifies each rotor feels the air of its own motion when the vehicle turns,
  // which slows the turn down.
  // Arrange: rotors at x and y of 0.253 m, in still air.
  const float arm = 0.253f;

  // Act: roll right and yaw right at 2 rad/s.
  auto rolling = CalcWrench(zero_, projectairsim::Vector3(2.0f, 0.0f, 0.0f));
  auto yawing = CalcWrench(zero_, projectairsim::Vector3(0.0f, 0.0f, 2.0f));

  // Assert: rolling moves air through the rotors, and along them by their 0.01 m
  // of height.
  EXPECT_NEAR(rolling.torque.x(),
              -4 * scale_ * (0.12f * arm * arm + 0.03f * 0.01f * 0.01f) * 2.0f,
              1e-3f);
  // Assert: yawing moves air along the rotors, which are arm * sqrt(2) away.
  EXPECT_NEAR(yawing.torque.z(), -4 * scale_ * 0.03f * 2 * arm * arm * 2.0f,
              1e-3f);
  EXPECT_NEAR(yawing.force.x(), 0.0f, 1e-4f);
  EXPECT_NEAR(yawing.force.y(), 0.0f, 1e-4f);
}

TEST_F(RotorAirflow, MovesTheVehicle) {
  // General description:
  // Verifies the airflow wrench is part of the vehicle's motion, next to the
  // drag of its body.
  // Arrange: 5 m/s of wind and no gravity or thrust.
  const projectairsim::Vector3 wind(5.0f, 0.0f, 0.0f);
  body_->SetEnvWindVelocity(wind);
  auto fp_body =
      std::static_pointer_cast<projectairsim::FastPhysicsBody>(body_);
  projectairsim::FastPhysicsModel model;
  auto body_drag = model.CalcDragFaceWrench(
      zero_, zero_, body_->GetDragFaces(),
      projectairsim::TransformUtils::ToQuaternion(0., 0., 0.), 1.225f, wind);
  auto airflow = CalcWrench(zero_, zero_);

  // Act: advance one step from rest.
  auto next_kin = model.CalcNextKinematicsNoCollision(0.003, fp_body);

  // Assert: both forces accelerate it.
  auto expected = (body_drag.force + airflow.force) * body_->GetMassInv();
  EXPECT_NEAR((next_kin.accels.linear - expected).norm(), 0.0f, 1e-4f);
}

TEST(FastPhysicsModel, CalcNextKinematicsGrounded) {
  // General description:
  // Verifies calc next kinematics grounded for FastPhysicsModel.
  // Arrange: prepare context for `projectairsim::FastPhysicsModel model;`.
  projectairsim::FastPhysicsModel model;
  projectairsim::Vector3 position;
  projectairsim::Quaternion orientation;
  projectairsim::Kinematics kin;

  // Pass-through position, zero velocities/accels
  position = {1.0, 2.0, 3.0};
  orientation =
      projectairsim::TransformUtils::ToQuaternion(M_PI / 4, M_PI / 4, M_PI / 4);
  // Act: run `kin = model.CalcNextKinematicsGrounded(position, orientation);`.
  kin = model.CalcNextKinematicsGrounded(position, orientation);

  // Assert: check result from `EXPECT_FLOAT_EQ(kin.pose.position.x(), 1.0);`.
  EXPECT_FLOAT_EQ(kin.pose.position.x(), 1.0);
  EXPECT_FLOAT_EQ(kin.pose.position.y(), 2.0);
  EXPECT_FLOAT_EQ(kin.pose.position.z(), 3.0);

  auto ans_orientation =
      projectairsim::TransformUtils::ToQuaternion(0., 0., M_PI / 4);
  EXPECT_FLOAT_EQ(kin.pose.orientation.w(), ans_orientation.w());
  EXPECT_FLOAT_EQ(kin.pose.orientation.x(), ans_orientation.x());
  EXPECT_FLOAT_EQ(kin.pose.orientation.y(), ans_orientation.y());
  EXPECT_FLOAT_EQ(kin.pose.orientation.z(), ans_orientation.z());

  EXPECT_EQ(kin.twist.linear, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.twist.angular, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.accels.linear, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.accels.angular, projectairsim::Vector3::Zero());
}

TEST(FastPhysicsModel, CalcNextKinematicsNoCollision) {
  // General description:
  // Verifies calc next kinematics no collision for FastPhysicsModel.
  // Arrange: prepare context for `projectairsim::FastPhysicsModel model;`.
  projectairsim::FastPhysicsModel model;
  auto body = std::make_shared<projectairsim::TestFastPhysicsBody>();
  auto fp_body = std::static_pointer_cast<projectairsim::FastPhysicsBody>(body);
  float test_mass = 2.0;
  body->SetMass(test_mass);
  body->SetInertia(projectairsim::Matrix3x3::Identity());
  body->SetExternalWrench(projectairsim::Wrench({0., 0., 0.}, {0., 0., 0.}));
  body->SetEnvGravity({0, 0, projectairsim::EarthUtils::kGravity});
  body->SetIsGrounded(false);

  projectairsim::Kinematics init_kin, kin;

  // Fall by gravity from zero accel
  init_kin.pose.position = {0., 0., -10.0};
  init_kin.pose.orientation =
      projectairsim::TransformUtils::ToQuaternion(0., 0., 0.);
  init_kin.twist.linear = {0., 0., 0.};
  init_kin.twist.angular = {0., 0., 0.};
  init_kin.accels.linear = {0., 0., 0.};
  init_kin.accels.angular = {0., 0., 0.};
  body->SetKinematics(init_kin);

  // Act: run `kin = model.CalcNextKinematicsNoCollision(1.0f, fp_body);`.
  kin = model.CalcNextKinematicsNoCollision(1.0f, fp_body);

  // Note: Current algorithm calculates pose from prev velocities/accels
  // Assert: check result from `EXPECT_FLOAT_EQ(kin.pose.position.z(), -10.0);`.
  EXPECT_FLOAT_EQ(kin.pose.position.z(), -10.0);
  EXPECT_FLOAT_EQ(kin.twist.linear.z(), 4.9033251);
  EXPECT_FLOAT_EQ(kin.accels.linear.z(), projectairsim::EarthUtils::kGravity);

  // Step again to see pose update from prev velocities/accels
  body->SetKinematics(kin);
  kin = model.CalcNextKinematicsNoCollision(1.0f, fp_body);

  EXPECT_FLOAT_EQ(kin.pose.position.z(), -0.19334984);
  EXPECT_FLOAT_EQ(kin.twist.linear.z(), 14.709975);
  EXPECT_FLOAT_EQ(kin.accels.linear.z(), projectairsim::EarthUtils::kGravity);

  // Hover by balancing wrench with gravity
  body->SetKinematics(init_kin);
  auto balance_force = test_mass * projectairsim::EarthUtils::kGravity;
  body->SetExternalWrench(
      projectairsim::Wrench({0., 0., -balance_force}, {0., 0., 0.}));

  kin = model.CalcNextKinematicsNoCollision(1.0f, fp_body);

  EXPECT_FLOAT_EQ(kin.pose.position.z(), -10.0);
  EXPECT_FLOAT_EQ(kin.twist.linear.z(), 0.0);
  EXPECT_FLOAT_EQ(kin.accels.linear.z(), 0.0);

  // Hover and move sideways
  body->SetKinematics(init_kin);
  body->SetExternalWrench(
      projectairsim::Wrench({10., 0., -balance_force}, {0., 0., 0.}));

  kin = model.CalcNextKinematicsNoCollision(1.0f, fp_body);

  // Note: Current algorithm calculates pose from prev velocities/accels
  EXPECT_FLOAT_EQ(kin.pose.position.x(), 0.0);
  EXPECT_FLOAT_EQ(kin.pose.position.y(), 0.0);
  EXPECT_FLOAT_EQ(kin.pose.position.z(), -10.0);
  EXPECT_FLOAT_EQ(kin.twist.linear.x(), 2.5);
  EXPECT_FLOAT_EQ(kin.twist.linear.y(), 0.0);
  EXPECT_FLOAT_EQ(kin.twist.linear.z(), 0.0);
  EXPECT_FLOAT_EQ(kin.accels.linear.z(), 0.0);

  // Step again to see pose update from prev velocities/accels
  body->SetKinematics(kin);
  kin = model.CalcNextKinematicsNoCollision(1.0f, fp_body);

  EXPECT_FLOAT_EQ(kin.pose.position.x(), 5.0);
  EXPECT_FLOAT_EQ(kin.pose.position.y(), 0.0);
  EXPECT_FLOAT_EQ(kin.pose.position.z(), -10.0);
  EXPECT_FLOAT_EQ(kin.twist.linear.x(), 7.5);
  EXPECT_FLOAT_EQ(kin.twist.linear.y(), 0.0);
  EXPECT_FLOAT_EQ(kin.twist.linear.z(), 0.0);
  EXPECT_FLOAT_EQ(kin.accels.linear.z(), 0.0);

  // TODO Add more detailed tests for drag, angular components, etc.
}

// Without a torque, a body keeps its energy and its angular momentum
class FreeSpin : public ::testing::Test {
 protected:
  void SetUp() override {
    body_->SetMass(1.0f);
    body_->SetInertia(inertia_);
    body_->SetIsGrounded(false);
  }

  void Spin(float speed, float dt_sec, float seconds) {
    kinematics_ = projectairsim::Kinematics();
    kinematics_.twist.angular = start_.normalized() * speed;
    // It has been turning before
    kinematics_.accels.angular =
        -inertia_.inverse() *
        kinematics_.twist.angular.cross(inertia_ * kinematics_.twist.angular);
    start_energy_ = Energy();
    start_momentum_ = Momentum();
    for (int i = 0; i < seconds / dt_sec; ++i) {
      body_->SetKinematics(kinematics_);
      auto fp_body =
          std::static_pointer_cast<projectairsim::FastPhysicsBody>(body_);
      kinematics_ = model_.CalcNextKinematicsNoCollision(dt_sec, fp_body);
    }
  }

  float Energy() const {
    const auto& speed = kinematics_.twist.angular;
    return 0.5f * speed.dot(inertia_ * speed);
  }

  // In world axes
  projectairsim::Vector3 Momentum() const {
    return kinematics_.pose.orientation *
           projectairsim::Vector3(inertia_ * kinematics_.twist.angular);
  }

  // The size of a small quadrotor
  const projectairsim::Matrix3x3 inertia_ =
      projectairsim::Vector3(0.015f, 0.017f, 0.032f).asDiagonal();
  std::shared_ptr<projectairsim::TestFastPhysicsBody> body_ =
      std::make_shared<projectairsim::TestFastPhysicsBody>();
  projectairsim::FastPhysicsModel model_;
  projectairsim::Kinematics kinematics_;
  projectairsim::Vector3 start_ = {1, -2, 2};  // axis of the spin
  projectairsim::Vector3 start_momentum_;
  float start_energy_ = 0.0f;
};

TEST_F(FreeSpin, KeepsItsEnergyAndDirection) {
  for (float speed : {5.0f, 20.0f, 80.0f}) {
    SCOPED_TRACE(speed);
    Spin(speed, 0.003f, 10.0f);
    EXPECT_NEAR(Energy() / start_energy_, 1.0f, 0.01f);
    EXPECT_NEAR((Momentum() - start_momentum_).norm() / start_momentum_.norm(),
                0.0f, 0.02f);
  }
}

// A slight wobble goes round as fast as the mechanics of a free body tell
TEST_F(FreeSpin, WobblesAsFastAsItShould) {
  const projectairsim::Vector3 inertia = inertia_.diagonal();
  const float yaw = 3.0f, wobble = 0.001f, seconds = 10.0f;
  for (float dt_sec : {0.001f, 0.003f}) {
    SCOPED_TRACE(dt_sec);
    start_ = projectairsim::Vector3(wobble, 0, yaw);
    Spin(start_.norm(), dt_sec, seconds);
    const float rate = yaw * std::sqrt((inertia.z() - inertia.x()) *
                                       (inertia.z() - inertia.y()) /
                                       (inertia.x() * inertia.y()));
    EXPECT_NEAR(kinematics_.twist.angular.x(),
                wobble * std::cos(rate * seconds), 0.05f * wobble);
  }
}

// Something as thin as a rod, or a point, which has no inertia at all
TEST_F(FreeSpin, StaysFiniteWithoutInertiaAboutSomeAxes) {
  for (const auto& inertia : {projectairsim::Vector3(0.0f, 0.017f, 0.017f),
                              projectairsim::Vector3(0.0f, 0.0f, 0.0f)}) {
    body_->SetInertia(inertia.asDiagonal());
    Spin(0.0f, 0.003f, 1.0f);
    EXPECT_TRUE(kinematics_.twist.angular.isZero(0.0f));
    for (float speed : {5.0f, 80.0f}) {
      SCOPED_TRACE(speed);
      EXPECT_NO_THROW(Spin(speed, 0.003f, 1.0f));
      EXPECT_TRUE(kinematics_.twist.angular.allFinite());
      EXPECT_LT(kinematics_.twist.angular.norm(), 1.5f * speed);
    }
  }
}

// Such speeds make no sense, but they should not end the simulation either
TEST_F(FreeSpin, StaysFiniteAtAnySpeed) {
  for (float speed : {1e3f, 1e4f, 1e5f}) {
    SCOPED_TRACE(speed);
    EXPECT_NO_THROW(Spin(speed, 0.003f, 10.0f));
    EXPECT_TRUE(kinematics_.twist.angular.allFinite());
  }
}

TEST(FastPhysicsModel, CalcNextKinematicsWithCollision) {
  // General description:
  // Verifies calc next kinematics with collision for FastPhysicsModel.
  // Arrange: prepare context for `projectairsim::FastPhysicsModel model;`.
  projectairsim::FastPhysicsModel model;
  auto body = std::make_shared<projectairsim::TestFastPhysicsBody>();
  auto fp_body = std::static_pointer_cast<projectairsim::FastPhysicsBody>(body);
  float test_mass = 2.0;
  body->SetMass(test_mass);
  body->SetInertia(projectairsim::Matrix3x3::Identity());
  body->SetRestitution(0.5);
  body->SetFriction(0.5);

  projectairsim::Kinematics init_kin, kin;
  projectairsim::CollisionInfo col_info;

  // Vertical collision aligned, zero velocity -> set pos to col_info.pos
  init_kin.pose.position = {0., 0., -9.0};
  init_kin.pose.orientation =
      projectairsim::TransformUtils::ToQuaternion(0., 0., 0.);
  init_kin.twist.linear = {0., 0., 0.};
  init_kin.twist.angular = {0., 0., 0.};
  init_kin.accels.linear = {0., 0., 0.};
  init_kin.accels.angular = {0., 0., 0.};
  body->SetKinematics(init_kin);

  col_info.normal = {0., 0., -1.};
  col_info.position = {0., 0., -10.0};
  col_info.impact_point = {0., 0., -9.0};
  col_info.penetration_depth = 0.;
  body->SetCollisionInfo(col_info);

  // Act: run `kin = model.CalcNextKinematicsWithCollision(1.0f, fp_body);`.
  kin = model.CalcNextKinematicsWithCollision(1.0f, fp_body);

  // Assert: check result from `EXPECT_EQ(kin.accels.linear, projectairsim::Vector3::Zero());`.
  EXPECT_EQ(kin.accels.linear, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.accels.angular, projectairsim::Vector3::Zero());

  EXPECT_FLOAT_EQ(kin.twist.linear.x(), 0.);
  EXPECT_FLOAT_EQ(kin.twist.linear.y(), 0.);
  EXPECT_FLOAT_EQ(kin.twist.linear.z(), 0.);

  EXPECT_EQ(kin.twist.angular, projectairsim::Vector3::Zero());

  EXPECT_FLOAT_EQ(kin.pose.position.x(), 0.);
  EXPECT_FLOAT_EQ(kin.pose.position.y(), 0.);
  EXPECT_FLOAT_EQ(kin.pose.position.z(), -10.);

  // Vertical collision aligned, with velocity -> reflect restitution to vel
  init_kin.pose.position = {0., 0., -9.0};
  init_kin.pose.orientation =
      projectairsim::TransformUtils::ToQuaternion(0., 0., 0.);
  init_kin.twist.linear = {0., 0., 2.};
  init_kin.twist.angular = {0., 0., 0.};
  init_kin.accels.linear = {0., 0., 0.};
  init_kin.accels.angular = {0., 0., 0.};
  body->SetKinematics(init_kin);

  col_info.normal = {0., 0., -1.};
  col_info.position = {0., 0., -10.0};
  col_info.impact_point = {0., 0., -9.0};
  col_info.penetration_depth = 0.;
  body->SetCollisionInfo(col_info);

  kin = model.CalcNextKinematicsWithCollision(1.0f, fp_body);

  EXPECT_EQ(kin.accels.linear, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.accels.angular, projectairsim::Vector3::Zero());

  EXPECT_FLOAT_EQ(kin.twist.linear.x(), 0.);
  EXPECT_FLOAT_EQ(kin.twist.linear.y(), 0.);
  EXPECT_LT(kin.twist.linear.z(), 2.);  // should be reversing speed

  EXPECT_EQ(kin.twist.angular, projectairsim::Vector3::Zero());

  EXPECT_FLOAT_EQ(kin.pose.position.x(), 0.);
  EXPECT_FLOAT_EQ(kin.pose.position.y(), 0.);
  EXPECT_LT(kin.pose.position.z(), -10.);  // should bounce up

  // Tangential collision, with velocity -> reflect friction to vel
  init_kin.pose.position = {0., 0., -9.0};
  init_kin.pose.orientation =
      projectairsim::TransformUtils::ToQuaternion(0., 0., 0.);
  init_kin.twist.linear = {2., 0., 0.};
  init_kin.twist.angular = {0., 0., 0.};
  init_kin.accels.linear = {0., 0., 0.};
  init_kin.accels.angular = {0., 0., 0.};
  body->SetKinematics(init_kin);

  col_info.normal = {0., 0., -1.};
  col_info.position = {0., 0., -10.0};
  col_info.impact_point = {0., 0., -9.0};
  col_info.penetration_depth = 0.;
  body->SetCollisionInfo(col_info);

  kin = model.CalcNextKinematicsWithCollision(1.0f, fp_body);

  EXPECT_EQ(kin.accels.linear, projectairsim::Vector3::Zero());
  EXPECT_EQ(kin.accels.angular, projectairsim::Vector3::Zero());

  EXPECT_LT(kin.twist.linear.x(), 2.);  // friction causes slowdown
  EXPECT_FLOAT_EQ(kin.twist.linear.y(), 0.);
  EXPECT_FLOAT_EQ(kin.twist.linear.z(), 0.);

  EXPECT_FLOAT_EQ(kin.twist.angular.x(), 0.);
  EXPECT_LT(kin.twist.angular.y(), 0.);  // friction causes pitch
  EXPECT_FLOAT_EQ(kin.twist.angular.z(), 0.);

  EXPECT_GT(kin.pose.position.x(), 0.);  // horizontal motion continues
  EXPECT_FLOAT_EQ(kin.pose.position.y(), 0.);
  EXPECT_FLOAT_EQ(kin.pose.position.z(), -10.);  // collision sets z pos
}

TEST(FastPhysicsModel, StepPhysicsBody) {
  // General description:
  // Verifies step physics body for FastPhysicsModel.
  // Arrange: prepare context for `projectairsim::Simulator simulator;`.
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(physics_test_config);
  auto& scene = simulator.GetScene();
  // Act: run `auto actors = scene.GetActors();`.
  auto actors = scene.GetActors();
  // Assert: check result from `EXPECT_EQ(actors.size(), 1);`.
  EXPECT_EQ(actors.size(), 1);

  for (auto actor_ref : actors) {
    if (actor_ref.get().GetType() == projectairsim::ActorType::kRobot) {
      auto& sim_robot = dynamic_cast<projectairsim::Robot&>(actor_ref.get());
      auto fp_body =
          std::make_shared<projectairsim::FastPhysicsBody>(sim_robot);
      projectairsim::FastPhysicsModel model;
      projectairsim::Kinematics kin_body, kin_robot;
      float vel_linear_z_robot;

      model.StepPhysicsBody(1.0, fp_body);
      kin_body = fp_body->GetKinematics();
      kin_robot = sim_robot.GetKinematics();
      vel_linear_z_robot = kin_robot.twist.linear.z();

      // On first step, fp_body kinematics gets set to robot's initial kin
      EXPECT_FLOAT_EQ(kin_body.pose.position.x(), 0);
      EXPECT_FLOAT_EQ(kin_body.pose.position.y(), 0);
      EXPECT_FLOAT_EQ(kin_body.pose.position.z(), -4);
      EXPECT_FLOAT_EQ(kin_body.twist.linear.z(), 0.0);

      // On first step, robot kinematics gets a new linear z vel from gravity
      EXPECT_FLOAT_EQ(kin_robot.pose.position.x(), 0);
      EXPECT_FLOAT_EQ(kin_robot.pose.position.y(), 0);
      EXPECT_FLOAT_EQ(kin_robot.pose.position.z(), -4);
      EXPECT_NE(vel_linear_z_robot, 0.0);

      model.StepPhysicsBody(1.0, fp_body);
      kin_body = fp_body->GetKinematics();
      kin_robot = sim_robot.GetKinematics();

      // On second step, fp_body kinematics gets set to robot's prev linear z
      // vel, and robot gets another new linear z vel from gravity
      EXPECT_FLOAT_EQ(kin_body.twist.linear.z(), vel_linear_z_robot);
      EXPECT_NE(kin_robot.twist.linear.z(), vel_linear_z_robot);
    }
  }
}

// What an accelerometer feels must add up to the change of speed, also when the
// ground or a wall stops the vehicle. Otherwise a flight controller believes
// that it is still moving.
class FeltAcceleration : public ::testing::Test {
 protected:
  void SetUp() override {
    simulator_.LoadSceneWithJSON(physics_test_config);
    robot_ = dynamic_cast<projectairsim::Robot*>(
        &simulator_.GetScene().GetActors()[0].get());
    body_ = std::make_shared<projectairsim::TestFastPhysicsBody>(*robot_);
  }

  // One step with this push from the motors (a share of the weight). Something
  // with this normal is in the way behind the given place.
  void Step(float thrust, const projectairsim::Vector3& normal,
            const projectairsim::Vector3& place) {
    const auto& position = robot_->GetKinematics().pose.position;
    const float depth = normal.dot(place - position);
    robot_->UpdateCollisionInfo(projectairsim::CollisionInfo(
        depth > 0, normal, position, position, depth, 0, "obj", 0));
    body_->SetExternalWrench(projectairsim::Wrench(
        projectairsim::Vector3(0, 0, -thrust * body_->GetMass() * kGravity),
        projectairsim::Vector3::Zero()));
    model_.StepPhysicsBody(kStep, body_);

    const auto& kinematics = robot_->GetKinematics();
    felt_ += (kinematics.accels.linear + kinematics.contact_accels.linear) *
             kStepSec;
    hardest_ = std::max(hardest_, kinematics.contact_accels.linear.norm());
  }

  projectairsim::Vector3 Speed() const {
    return robot_->GetKinematics().twist.linear;
  }

  static constexpr TimeNano kStep = 3000000;
  static constexpr float kStepSec = 0.003f;
  static constexpr float kGravity = projectairsim::EarthUtils::kGravity;

  projectairsim::Simulator simulator_;
  projectairsim::Robot* robot_ = nullptr;
  std::shared_ptr<projectairsim::TestFastPhysicsBody> body_;
  projectairsim::FastPhysicsModel model_;
  projectairsim::Vector3 felt_ = projectairsim::Vector3::Zero();
  float hardest_ = 0.0f;  // the strongest acceleration from hitting something
};

TEST_F(FeltAcceleration, AddsUpWhenLanding) {
  const projectairsim::Vector3 up(0, 0, -1), ground(0, 0, -3.8f);

  Step(0.5f, up, ground);
  for (int i = 0; i < 1000 && Speed().z() > 0.0f; ++i) {
    ASSERT_NEAR(felt_.z(), Speed().z(), 0.01f) << "Should feel the fall";
    Step(0.5f, up, ground);
  }
  EXPECT_FLOAT_EQ(Speed().z(), 0.0f);
  EXPECT_NEAR(felt_.z(), 0.0f, 1e-3f) << "Should feel the landing";

  // The motors nearly lift the vehicle, so it hops a little.
  for (int hop = 0; hop < 100; ++hop) {
    for (int i = 0; i < 5; ++i) Step(1.1f, up, ground);
    for (int i = 0; i < 20; ++i) Step(0.8f, up, ground);
    EXPECT_FLOAT_EQ(Speed().z(), 0.0f) << "Should be back on the ground";
  }
  EXPECT_NEAR(felt_.z(), 0.0f, 1e-2f) << "Should feel every hop";

  hardest_ = 0.0f;
  for (int i = 0; i < 10; ++i) Step(0.8f, up, ground);
  EXPECT_EQ(hardest_, 0.0f) << "Should feel only gravity when standing still";
}

TEST_F(FeltAcceleration, AddsUpWhenHittingAWall) {
  auto kinematics = robot_->GetKinematics();
  kinematics.twist.linear = projectairsim::Vector3(5, 0, 0);
  robot_->UpdateKinematics(kinematics);
  felt_ = kinematics.twist.linear;

  for (int i = 0; i < 300; ++i) {
    Step(1.0f, projectairsim::Vector3(-1, 0, 0),
         projectairsim::Vector3(1, 0, 0));
  }
  EXPECT_GT(hardest_, 0.0f) << "Should reach the wall";
  EXPECT_LT(Speed().x(), 0.5f);
  EXPECT_NEAR(felt_.x(), Speed().x(), 0.02f);
}

// A vehicle runs into something flat that does not move
class Obstacle : public ::testing::Test {
 protected:
  using Vector3 = projectairsim::Vector3;

  void SetUp() override {
    simulator_.LoadSceneWithJSON(physics_test_config);
    robot_ = dynamic_cast<projectairsim::Robot*>(
        &simulator_.GetScene().GetActors()[0].get());
    MakeVehicle();
  }

  void MakeVehicle() {
    body_ = std::make_shared<projectairsim::TestFastPhysicsBody>(*robot_);
    SetSize({0.49f, 0.49f, 0.15f});
  }

  // Half of the length, width and height of the vehicle
  void SetSize(const Vector3& half) {
    corners_.clear();
    std::vector<Eigen::Vector3d> points, obstacle;
    const auto turn =
        projectairsim::Quaternion::FromTwoVectors(Vector3::UnitZ(), normal_);
    for (float x : {-1.0f, 1.0f}) {
      for (float y : {-1.0f, 1.0f}) {
        for (float z : {-1.0f, 1.0f}) {
          corners_.push_back(half.cwiseProduct(Vector3(x, y, z)));
          points.push_back(corners_.back().cast<double>());
          const Vector3 place(100 * x, 100 * y, 5 * z - 5);
          obstacle.push_back((surface_ + turn * place).cast<double>());
        }
      }
    }
    obstacles_.Clear();
    obstacles_.Add("obstacle", obstacle, 0.0);
    body_->SetObstacles(&obstacles_, points);
  }

  void Start(const Vector3& position, const Vector3& speed, float roll,
             float pitch, float yaw) {
    projectairsim::Kinematics kinematics;
    kinematics.pose.position = position;
    kinematics.pose.orientation =
        projectairsim::TransformUtils::ToQuaternion(roll, pitch, yaw);
    kinematics.twist.linear = speed;
    kinematics.twist.angular = Vector3::Zero();
    kinematics.accels.linear = Vector3::Zero();
    kinematics.accels.angular = Vector3::Zero();
    robot_->UpdateKinematics(kinematics);
  }

  // Flies with this push from the motors, in the directions of the world.
  void Fly(float seconds, const Vector3& push) {
    for (int i = 0; i < std::lround(seconds / kStepSec); ++i) {
      body_->SetExternalWrench(projectairsim::Wrench(push, Vector3::Zero()));
      model_.StepPhysicsBody(kStep, body_);
      deepest_ = std::max(deepest_, -Nearest().first);
      most_energy_ = std::max(most_energy_, Energy());
    }
  }

  // The corner that is nearest to the obstacle or deepest inside of it
  std::pair<float, Vector3> Nearest() const {
    std::pair<float, Vector3> nearest(1e9f, Vector3::Zero());
    const auto& pose = robot_->GetKinematics().pose;
    for (const auto& corner : corners_) {
      const Vector3 place = pose.position + pose.orientation * corner;
      const float gap = normal_.dot(place - surface_);
      if (gap < nearest.first) nearest = {gap, place};
    }
    return nearest;
  }

  // From moving, turning and height
  double Energy() const {
    const auto& twist = robot_->GetKinematics().twist;
    return 0.5 * body_->GetMass() * twist.linear.squaredNorm() +
           0.5 * twist.angular.dot(body_->GetInertia() * twist.angular) -
           Weight() * Place().z();
  }

  // Comes to rest on one of its sides, not on a corner or an edge
  void ExpectLying() const {
    EXPECT_EQ(Speed(), 0.0f) << "Should come to rest";
    EXPECT_EQ(Turning(), 0.0f) << "Should come to rest";
    const auto& kinematics = robot_->GetKinematics();
    EXPECT_EQ(kinematics.accels.linear, Vector3::Zero());
    EXPECT_EQ(kinematics.accels.angular, Vector3::Zero());
    EXPECT_EQ(kinematics.contact_accels.linear, Vector3::Zero());
    EXPECT_NEAR(Nearest().first, 0.0f, 0.01f) << "Should lie on the ground";
    const Vector3 down = robot_->GetKinematics().pose.orientation.conjugate() *
                         Vector3(0, 0, 1);
    EXPECT_GT(down.cwiseAbs().maxCoeff(), 0.9999f) << "Should lie on a side";
  }

  Vector3 Place() const { return robot_->GetKinematics().pose.position; }
  float Speed() const { return robot_->GetKinematics().twist.linear.norm(); }
  float Turning() const { return robot_->GetKinematics().twist.angular.norm(); }
  float Weight() const {
    return body_->GetMass() * projectairsim::EarthUtils::kGravity;
  }

  static constexpr TimeNano kStep = 3000000;
  static constexpr float kStepSec = 0.003f;

  projectairsim::Simulator simulator_;
  projectairsim::Robot* robot_ = nullptr;
  std::shared_ptr<projectairsim::TestFastPhysicsBody> body_;
  projectairsim::FastPhysicsModel model_;
  Vector3 normal_ = Vector3(0, 0, -1);  // the ground, at a height of 0
  Vector3 surface_ = Vector3::Zero();
  std::vector<Vector3> corners_;
  projectairsim::Obstacles obstacles_;
  float deepest_ = 0.0f;  // the deepest that a corner was in the obstacle
  double most_energy_ = -1e9;
};

TEST_F(Obstacle, LetsGoOfTheVehicle) {
  normal_ = Vector3(-1, 0, 0);
  surface_ = Vector3(2, 0, 0);
  for (float speed : {1.0f, 3.0f, 10.0f}) {
    SCOPED_TRACE(speed);
    MakeVehicle();
    Start({0, 0, -4}, {speed, 0.2f * speed, 0}, 0.0f, -0.1f, -0.785f);
    Fly(3.0f, {0, 0, -Weight()});
    const Vector3 before = Place();
    Fly(1.0f, {-0.5f * Weight(), 0, -Weight()});
    EXPECT_LT(Place().x(), before.x() - 1.0f)
        << "Should fly away when the motors push it away";
  }
}

TEST_F(Obstacle, StopsATiltedFall) {
  for (float roll : {0.0f, 0.1f, 0.5f, 1.2f, 3.1f}) {
    SCOPED_TRACE(roll);
    MakeVehicle();
    Start({0, 0, -1}, {0.3f, 0, 1}, roll, 0.05f, 0.4f);
    const double energy = Energy();
    most_energy_ = energy;
    Fly(5.0f, Vector3::Zero());
    EXPECT_LE(most_energy_, energy * 1.01) << "Should not gain energy";
    EXPECT_EQ(deepest_, 0.0f) << "Should stay out of the ground";
    ExpectLying();
  }
}

TEST_F(Obstacle, LetsAMovedVehicleFall) {
  for (bool starts_landed : {false, true}) {
    SCOPED_TRACE(starts_landed);
    Start({0, 0, -1}, Vector3::Zero(), 0.0f, 0.0f, 0.0f);
    MakeVehicle();
    body_->SetIsGrounded(starts_landed);
    Fly(5.0f, Vector3::Zero());
    if (starts_landed) {
      EXPECT_EQ(Place(), Vector3(0, 0, -1)) << "Should wait where it starts";
    } else {
      ExpectLying();
    }

    Start({0, 0, -9}, Vector3::Zero(), 0.0f, 0.0f, 0.0f);
    Fly(0.5f, Vector3::Zero());
    EXPECT_NEAR(Place().z(), -9.0f + 0.5f * 9.81f * 0.25f, 0.05f)
        << "Should fall after somebody put it into the air";
  }
}

TEST_F(Obstacle, GoesOnFromWhereAScriptPutsItDuringAStep) {
  for (bool knows_obstacles : {true, false}) {
    SCOPED_TRACE(knows_obstacles);
    Start({0, 0, -5}, Vector3::Zero(), 0.0f, 0.0f, 0.0f);
    if (knows_obstacles) MakeVehicle();
    Fly(0.03f, Vector3::Zero());

    body_->ReadRobotData();
    const auto next_kinematics = robot_->GetKinematics();
    Start({3, 0, -9}, {1, 0, 0}, 0.0f, 0.0f, 0.0f);
    EXPECT_FALSE(body_->WriteRobotData(next_kinematics));
    EXPECT_EQ(Place(), Vector3(3, 0, -9));
    Fly(0.03f, Vector3::Zero());
    EXPECT_LT((Place() - Vector3(3.03f, 0, -8.996f)).norm(), 0.002f);
  }
}

// The motors can push it over the ground and lift it off
TEST_F(Obstacle, StandsUntilTheMotorsMoveIt) {
  body_->SetFriction(0.5f);
  Start({0, 0, -0.2f}, Vector3::Zero(), 0.0f, 0.0f, 0.0f);
  Fly(1.0f, Vector3::Zero());
  ExpectLying();
  const Vector3 start = Place();
  Fly(1.0f, {0.4f * Weight(), 0, 0});
  EXPECT_EQ(Place(), start) << "Friction should hold it";
  Fly(1.0f, {0.6f * Weight(), 0, 0});
  EXPECT_NEAR(Place().x(), 0.5f * 0.1f * 9.81f, 0.01f) << "Should slide";
  EXPECT_NEAR(Nearest().first, 0.0f, 0.002f);
  Fly(1.0f, {0, 0, -1.2f * Weight()});
  EXPECT_NEAR(Place().z(), start.z() - 0.5f * 0.2f * 9.81f, 0.03f)
      << "Should take off";
}

TEST_F(Obstacle, StopsABigVehicle) {
  body_->SetMass(1200.0f);
  body_->SetInertia(Vector3(9000, 5000, 13000).asDiagonal());
  SetSize({3.0f, 5.0f, 0.8f});
  Start({0, 0, -4}, {0, 0, 2}, 0.2f, 0.1f, 0.0f);
  const double energy = Energy();
  Fly(5.0f, Vector3::Zero());
  EXPECT_LE(most_energy_, energy * 1.01) << "Should not gain energy";
  EXPECT_EQ(deepest_, 0.0f) << "Should stay out of the ground";
  ExpectLying();
}

// Where a rover with these of the four wheels gets that goes ahead and to the
// right
projectairsim::Kinematics DriveRover(const std::vector<int>& wheels) {
  auto config = nlohmann::json::parse(rover_test_config);
  auto& actuators = config["actors"][0]["robot-config"]["actuators"];
  const auto all = actuators;
  actuators.clear();
  for (int wheel : wheels) {
    actuators.push_back(all[wheel]);
    // Its first wheel tells how fast it is
    actuators.back()["wheel-settings"]["coeff-of-friction"] = 1.0;
  }
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(config.dump());
  auto& rover = dynamic_cast<projectairsim::Robot&>(
      simulator.GetScene().GetActors()[0].get());
  std::shared_ptr<projectairsim::FastPhysicsBody> body =
      std::make_shared<projectairsim::TestFastPhysicsBody>(rover);
  body->SetKinematics({});
  projectairsim::FastPhysicsModel model;
  for (int i = 0; i < 100; ++i) {
    for (auto* wheel : rover.GetWheels())
      wheel->UpdateActuatorOutput({1.0f, 0.3f, 0.0f}, 10000000);
    body->SetKinematics(model.CalcNextKinematicsWithWheels(0.01f, body, {}));
  }
  return body->GetKinematics();
}

TEST(FastPhysicsModel, SteersTheSameWhateverWheelComesFirst) {
  const auto usual = DriveRover({0, 1, 2, 3});
  EXPECT_GT(usual.pose.position.y(), 0.0f);
  for (const auto& wheels : {std::vector<int>{2, 3, 0, 1}, {0, 2}, {2, 0}}) {
    const auto other = DriveRover(wheels);
    EXPECT_TRUE(other.pose.position.isApprox(usual.pose.position, 1e-3f))
        << other.pose.position.transpose();
    EXPECT_LT(other.pose.orientation.angularDistance(usual.pose.orientation),
              1e-3f);
  }
}

TEST(FastPhysicsModel, DrivesStraightOnWithoutASecondAxle) {
  for (const auto& wheels : {std::vector<int>{0}, {0, 1}}) {
    const auto kinematics = DriveRover(wheels);
    EXPECT_GT(kinematics.pose.position.x(), 0.1f);
    EXPECT_NEAR(kinematics.pose.position.y(), 0.0f, 1e-6f);
  }
}

TEST(FastPhysicsModel, CalcNextKinematicsWithWheelsPublishesPlanarMotion) {
  // General description:
  // Verifies that the wheeled ground model reports the planar velocity and
  // acceleration it integrates, so GPS and IMU sensors and autopilots such as
  // PX4 observe the rover's motion, including reverse.
  // Arrange: load a four-wheel Ackermann rover facing east.
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(rover_test_config);
  auto& scene = simulator.GetScene();
  auto actors = scene.GetActors();
  ASSERT_EQ(actors.size(), 1);
  auto& sim_robot = dynamic_cast<projectairsim::Robot&>(actors[0].get());
  auto wheels = sim_robot.GetWheels();
  ASSERT_EQ(wheels.size(), 4);

  auto test_body = std::make_shared<projectairsim::TestFastPhysicsBody>(sim_robot);
  projectairsim::Kinematics start_kin;
  start_kin.pose.position = {1.0, 2.0, -0.5};
  start_kin.pose.orientation =
      projectairsim::TransformUtils::ToQuaternion(0., 0., M_PI / 2);
  test_body->SetKinematics(start_kin);
  std::shared_ptr<projectairsim::FastPhysicsBody> fp_body = test_body;
  projectairsim::FastPhysicsModel model;

  constexpr float kDtSec = 0.01f;
  constexpr TimeNano kDtNanos = 10000000;
  auto drive = [&](float engine, float steering) {
    for (auto* wheel : wheels) {
      wheel->UpdateActuatorOutput({engine, steering, 0.0f}, kDtNanos);
    }
    auto kin = model.CalcNextKinematicsWithWheels(
        kDtSec, fp_body, test_body->GetKinematics().pose.position);
    test_body->SetKinematics(kin);
    return kin;
  };

  // Act: accelerate straight ahead.
  projectairsim::Kinematics kin = drive(1.0f, 0.0f);
  for (int i = 0; i < 49; ++i) kin = drive(1.0f, 0.0f);
  const float speed = wheels[0]->GetRadius() * wheels[0]->GetRotatingSpeed();

  // Assert: heading east (+y in NED) the velocity is along +y only.
  ASSERT_GT(speed, 0.1f);
  EXPECT_NEAR(kin.twist.linear.x(), 0.0f, 1e-4f);
  EXPECT_NEAR(kin.twist.linear.y(), speed, 1e-4f);
  EXPECT_FLOAT_EQ(kin.twist.linear.z(), 0.0f);
  EXPECT_GT(kin.accels.linear.y(), 0.0f);
  EXPECT_FLOAT_EQ(kin.accels.linear.z(), 0.0f);
  EXPECT_GT(kin.pose.position.y(), 2.0f);
  EXPECT_FLOAT_EQ(kin.pose.position.z(), -0.5f);

  // Act: steer right while moving forward.
  kin = drive(1.0f, 0.5f);

  // Assert: positive steering turns right (positive NED yaw rate).
  EXPECT_GT(kin.twist.angular.z(), 0.0f);
  EXPECT_FLOAT_EQ(kin.twist.angular.x(), 0.0f);
  EXPECT_FLOAT_EQ(kin.twist.angular.y(), 0.0f);

  // Act: reverse throttle until the rover backs up.
  for (int i = 0; i < 200; ++i) kin = drive(-1.0f, 0.0f);
  const auto rpy = projectairsim::TransformUtils::ToRPY(kin.pose.orientation);
  const projectairsim::Vector3 heading(std::cos(rpy[2]), std::sin(rpy[2]), 0.f);

  // Assert: the velocity points against the heading.
  EXPECT_LT(kin.twist.linear.dot(heading), -0.1f);
}

TEST(FastPhysicsModel, RoverFeelsItsLandingOnlyOnce) {
  projectairsim::Simulator simulator;
  simulator.LoadSceneWithJSON(rover_test_config);
  auto actors = simulator.GetScene().GetActors();
  auto& robot = dynamic_cast<projectairsim::Robot&>(actors[0].get());
  robot.SetStartLanded(false);
  projectairsim::Kinematics falling;
  falling.twist.linear = {0.0f, 0.0f, 2.0f};
  robot.UpdateKinematics(falling);
  auto body = std::make_shared<projectairsim::FastPhysicsBody>(robot);
  projectairsim::FastPhysicsModel model;
  constexpr TimeNano kStep = 3000000;

  robot.UpdateCollisionInfo(projectairsim::CollisionInfo(
      true, {0, 0, -1}, {0, 0, 0}, {0, 0, 0}, 0.0f, 0, "Ground", 0));
  model.StepPhysicsBody(kStep, body);
  EXPECT_LT(robot.GetKinematics().GetTotalAccels().linear.z(), -100.0f);
  EXPECT_EQ(robot.GetKinematics().twist.linear.z(), 0.0f);

  robot.UpdateCollisionInfo(projectairsim::CollisionInfo());
  model.StepPhysicsBody(kStep, body);
  EXPECT_TRUE(robot.GetKinematics().GetTotalAccels().linear.isZero());
}

// TODO TEST(FastPhysicsModel, SetWrenchesOnPhysicsBody) {}
