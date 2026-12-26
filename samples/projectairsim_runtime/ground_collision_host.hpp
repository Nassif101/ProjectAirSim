// Copyright (C) Microsoft Corporation.
// Copyright (C) 2025-2026 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef SAMPLES_PROJECTAIRSIM_RUNTIME_GROUND_COLLISION_HOST_HPP_
#define SAMPLES_PROJECTAIRSIM_RUNTIME_GROUND_COLLISION_HOST_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "core_sim/actor/robot.hpp"
#include "core_sim/scene.hpp"
#include "physics_world.hpp"

namespace microsoft {
namespace projectairsim {

// Lightweight host-side collision integration for Project AirSim Runtime. It
// mirrors the Unreal host's kinematics callback -> collision sweep ->
// CollisionInfo flow, but only against a flat ground plane. Robots that look
// for obstacles themselves only get to know the ground.
class GroundCollisionHost {
 public:
  struct Settings {
    // Ground plane altitude in local NED coordinates (positive Z is down).
    float ground_height_m = 0.0f;

    // Optional distance from the robot origin to an additional landing-gear
    // contact point along the robot's local +Z axis.
    float ground_clearance_m = 0.0f;
  };

  explicit GroundCollisionHost(const Settings& settings);
  ~GroundCollisionHost();

  void LoadScene(Scene& scene, PhysicsWorld* physics_world = nullptr);
  void UnloadScene();

  // Finds out which robots touch the ground where they are now. It has to run
  // in the thread of the simulation, before and after each physics step, so
  // that the same flight always touches the ground in the same step.
  void UpdateCollisions();

 private:
  struct ContactProbe {
    std::string name;
    Vector3 local_center = Vector3::Zero();
    Quaternion local_orientation = Quaternion::Identity();
    Vector3 half_extents = Vector3::Zero();
    float radius_m = 0.0f;
  };

  struct RobotCollisionModel {
    Robot* robot = nullptr;
    std::vector<ContactProbe> probes;
  };

  struct Surface {
    float z = 0.0f;
    Vector3 normal = Vector3(0.0f, 0.0f, -1.0f);
  };

  struct PendingKinematics {
    Kinematics kinematics;
    TimeNano time_stamp = 0;
  };

  // The ground at or below this place, or a bit above it
  Surface FindSurface(const Vector3& place) const;
  std::vector<Eigen::Vector3d> BuildRobotBody(const Robot& robot) const;
  std::unique_ptr<RobotCollisionModel> BuildRobotModel(
      Robot& robot, TransformTree& transform_tree) const;
  void QueueKinematics(RobotCollisionModel& model, const Kinematics& kinematics,
                       TimeNano time_stamp);
  void UpdateCollision(RobotCollisionModel& model, const Kinematics& kinematics,
                       TimeNano time_stamp) const;

  Settings settings_;
  // Those of a world that the simulator has made. Others have a flat ground.
  const Obstacles* obstacles_ = nullptr;
  std::vector<std::unique_ptr<RobotCollisionModel>> robot_models_;
  std::mutex pending_mutex_;
  std::unordered_map<RobotCollisionModel*, PendingKinematics> pending_updates_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // SAMPLES_PROJECTAIRSIM_RUNTIME_GROUND_COLLISION_HOST_HPP_
